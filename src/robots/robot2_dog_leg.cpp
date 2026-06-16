#include "robot2_dog_leg.h"
#include <graphics/mygl.h>

const double MOTOR0_MAX_VELOCITY =  50;// 20;
const double MOTOR1_MAX_VELOCITY = 120;// 80;
const double MOTOR2_MAX_VELOCITY = 150;// 80;

const double MOTOR0_MAX_TORQUE = 20;
const double MOTOR1_MAX_TORQUE = 10;
const double MOTOR2_MAX_TORQUE = 10;

const double MIN_POS0 =  -45;
const double MAX_POS0 =   45;

const double MIN_POS1 =  -70;//-50;
const double MAX_POS1 =  100;

const double MIN_POS2 = -130;// -90;
const double MAX_POS2 =  130;//100;


Robot2Dog_Leg::Robot2Dog_Leg( ComplexObject3D & co )
  : motor0 ( nullptr )
  , motor1 ( nullptr )
  , motor2 ( nullptr )

  , lim0 ( MIN_POS0, MAX_POS0 )
  , lim1 ( MIN_POS1, MAX_POS1 )
  , lim2 ( MIN_POS2, MAX_POS2 )

  , leg_kinematics ( Vector3( 0, 0, -60 ), 159, 151, lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
{

  RigidObject3D & obj0 = co.createRigidObject( 0x007f00 );
  RigidObject3D & obj1 = co.createRigidObject( 0x0000ff );
  RigidObject3D & obj2 = co.createRigidObject( 0x00ffff );
  RigidObject3D & obj3 = co.createRigidObject( 0xffff00 );


  // obj0
  obj0.addBoxByDiagonal( 1e9, Vector3( 150, -100, -100 ), Vector3( 127, 100, 100 ) );
  obj0.addCylinderBySegment( 1000, Vector3( 127, 0, 0 ), Vector3( 50, 0, 0 ), 110 );

  // obj1
  obj1.addBoxByDiagonal( 50, Vector3( -40, -50, -11 ), Vector3( 40,  50,  -20 ) );
  //obj1.addBoxByDiagonal( 50, Vector3( -40, -50, -20 ), Vector3( 40, -48, -100 ) );

  obj1.addBoxByDiagonal( 50, Vector3( -40, -19, -20 ), Vector3( 40, -22, -100 ) );
  obj1.addBoxByDiagonal( 50, Vector3( -40,  19, -20 ), Vector3( 40,  22, -100 ) );

  obj1.addCylinderBySegment( 400, Vector3( 0, -50, -60 ), Vector3( 0, -22, -60 ), 80 );
  obj1.addCylinderBySegment( 400, Vector3( 0,  50, -60 ), Vector3( 0,  22, -60 ), 80 );

  obj1.addCylinderBySegment( 50, Vector3( 48, 0, 0 ), Vector3( 41, 0, 0 ), 100 );

  // obj2
  Vector3 p1 = leg_kinematics.hipOffset();
  Vector3 p2 = p1;  p2.z -= leg_kinematics.thighLen();
  Vector3 p3 = p2;  p3.z -= leg_kinematics.shinLen() / 2;
  Vector3 p4 = p2;  p4.z -= leg_kinematics.shinLen();

  p1 *= MILLIMETERS_IN_METER;
  p2 *= MILLIMETERS_IN_METER;
  p3 *= MILLIMETERS_IN_METER;
  p4 *= MILLIMETERS_IN_METER;

  obj2.addCapsuleBySegment( 80, p1, p2, 44 );

  // obj3
  obj3.addCapsuleBySegment( 40, p2, p3, 32 );
  obj3.addCapsuleBySegment( 40, p3, p4, 20 );
  obj3.addSphere( 40, p4, 28 );

  //
  obj0.rebuildPhysicalParameters();
  obj1.rebuildPhysicalParameters();
  obj2.rebuildPhysicalParameters();
  obj3.rebuildPhysicalParameters();

  // joints
  MyJoint3D& joint0 = co.createJoint( &obj0, &obj1, Vector3( -50, 0,    0 ), Vector3( 1.0, 0.0, 0.0 ) );
  MyJoint3D& joint1 = co.createJoint( &obj1, &obj2,                      p1, Vector3( 0.0, 1.0, 0.0 ) );
  MyJoint3D& joint2 = co.createJoint( &obj2, &obj3,                      p2, Vector3( 0.0, 1.0, 0.0 ) );

  joint0.enableAngleLimit( lim0 );
  joint1.enableAngleLimit( lim1 );
  joint2.enableAngleLimit( lim2 );

  //joint2.setMotorTorque( 0.001 );

  motor0 = new MotorJointController( joint0, lim0, MOTOR0_MAX_VELOCITY, MOTOR0_MAX_TORQUE ); // abduction
  motor1 = new MotorJointController( joint1, lim1, MOTOR1_MAX_VELOCITY, MOTOR1_MAX_TORQUE ); // hip
  motor2 = new MotorJointController( joint2, lim2, MOTOR2_MAX_VELOCITY, MOTOR2_MAX_TORQUE ); // knee

  //motor0.setDestPosDeg( 0.0 );
  //motor1.setDestPosDeg( MIN_POS1 );
  //motor2.setDestPosDeg( 0 );

  start_point = leg_kinematics.forward( JointAngles( 0, 0, 0 ) );

  initGoalPoints();
}


void Robot2Dog_Leg::update( double dt )
{
  motor0->update( dt );
  motor1->update( dt );
  motor2->update( dt );
}

void Robot2Dog_Leg::draw() const
{
  Vector3 p0 = leg_kinematics.hipOffset();
  double q0 = motor0->curPosRad();
  
  double sin0 = sin( q0 );
  double cos0 = cos( q0 );

  Vector3 p1;
  p1.x = p0.x;
  p1.y = cos0 * p0.y - sin0 * p0.z;
  p1.z = sin0 * p0.y + cos0 * p0.z;

  for ( GoalPoint const& gp : goal_points )
  {
    Vector3 const& p = gp.p;
    MyGL::drawLine3( p1, p, 0xffffff );
    MyGL::drawSphere( p, 0.005, 0xff0000 );
  }
}

