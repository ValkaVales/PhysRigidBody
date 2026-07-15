#include "robot_dog_leg.h"
#include <zygo/physics/world/physics_world.h>
#include <zygogl/zygogl.h>


const double MOTOR0_MAX_VELOCITY =  50;
const double MOTOR1_MAX_VELOCITY = 120;
const double MOTOR2_MAX_VELOCITY = 150;

const double MOTOR0_MAX_TORQUE = 20;
const double MOTOR1_MAX_TORQUE = 10;
const double MOTOR2_MAX_TORQUE = 10;

const float MIN_POS0 =  -108.0f;
const float MAX_POS0 =   105.0f;

const float MIN_POS1 =  -90.0f;//-50;
const float MAX_POS1 =   90.0f;//100;

const float MIN_POS2 = -130.0f;//-130;// -90;
const float MAX_POS2 =  130.0f;//130;//100;


Robot2Dog_Leg::Robot2Dog_Leg( phys::ArticulatedBody * co, phys::RigidBody& dog_body, Vector3 const& leg_origin_world_mm, bool inverted_x )
  : co                  ( co )
  , dog_body            ( dog_body )
  , leg_origin_world_mm ( leg_origin_world_mm )
  , inverted_x          ( inverted_x )

  , motor0 ( nullptr )
  , motor1 ( nullptr )
  , motor2 ( nullptr )

  , lim0 ( MIN_POS0, MAX_POS0 )
  , lim1 ( MIN_POS1, MAX_POS1 )
  , lim2 ( MIN_POS2, MAX_POS2 )

  , leg_kinematics ( Vector3( 0, 0, -60 ), 159, 151, lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
{
}

void Robot2Dog_Leg::createAllObjects()
{
  Vector3 const& p0 = leg_origin_world_mm;

  //obj0 = &co->createRigidObject( 0x007f00 );
  obj1 = &co->createRigidBody( 0x0000ff );
  obj2 = &co->createRigidBody( 0x00ffff );
  obj3 = &co->createRigidBody( 0xffff00 );

  // obj1
  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40, -50, -11 ), p0 + Vector3( 40,  50,  -20 ) );
//obj1->addBoxByDiagonal( 50, p0 + Vector3( -40, -50, -20 ), p0 + Vector3( 40, -48, -100 ) );

  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40, -19, -20 ), p0 + Vector3( 40, -22, -100 ) );
  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40,  19, -20 ), p0 + Vector3( 40,  22, -100 ) );

  obj1->addCylinderBySegment( 400, p0 + Vector3( 0, -50, -60 ), p0 + Vector3( 0, -22, -60 ), 80 );
  obj1->addCylinderBySegment( 400, p0 + Vector3( 0,  50, -60 ), p0 + Vector3( 0,  22, -60 ), 80 );

  if ( inverted_x )
    obj1->addCylinderBySegment( 50, p0 + Vector3( -48, 0, 0 ), p0 + Vector3( -41, 0, 0 ), 100 );
  else
    obj1->addCylinderBySegment( 50, p0 + Vector3( 48, 0, 0 ), p0 + Vector3( 41, 0, 0 ), 100 );

  // obj2
  Vector3 p1 = p0 + leg_kinematics.hipOffsetMm();
  Vector3 p2 = p1;  p2.z -= leg_kinematics.thighLenMm();
  Vector3 p3 = p2;  p3.z -= leg_kinematics.shinLenMm() / 2;
  Vector3 p4 = p2;  p4.z -= leg_kinematics.shinLenMm();

  obj2->addCapsuleBySegment( 80, p1, p2, 44 );

  // obj3
  obj3->addCapsuleBySegment( 40, p2, p3, 32 );
  obj3->addCapsuleBySegment( 40, p3, p4, 20 );
  obj3->addSphere( 40, p4, 28 );

  //
  //obj0->rebuildPhysicalParameters();
  //obj1->rebuildPhysicalParameters();
  //obj2->rebuildPhysicalParameters();
  //obj3->rebuildPhysicalParameters();
}

void Robot2Dog_Leg::createAllJoints_and_finishInitializing( phys::RigidBody& body )
{
  Vector3 const& p0 = leg_origin_world_mm;

  Vector3 p1 = p0 + leg_kinematics.hipOffsetMm();
  Vector3 p2 = p1;  p2.z -= leg_kinematics.thighLenMm();
  Vector3 p3 = p2;  p3.z -= leg_kinematics.shinLenMm() / 2;
  Vector3 p4 = p2;  p4.z -= leg_kinematics.shinLenMm();

  co->physWorld()->addContactSphere( *obj3, p4, 30 );

  // joints
  phys::HingeJoint& joint0 = co->createJoint( &body, obj1, p0 + Vector3( -50, 0,    0 ), Vector3( 1.0, 0.0, 0.0 ) );
  phys::HingeJoint& joint1 = co->createJoint( obj1 , obj2, p1                          , Vector3( 0.0, 1.0, 0.0 ) );
  phys::HingeJoint& joint2 = co->createJoint( obj2 , obj3, p2                          , Vector3( 0.0, 1.0, 0.0 ) );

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

  start_point = leg_kinematics.forward( phys::JointAngles( 0, 0, 0 ) );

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
  //return;

  Vector3 p0 = (leg_origin_world_mm / phys::MILLIMETERS_IN_METER) + leg_kinematics.hipOffset();
  //Vector3 p0 = leg_kinematics.hipOffset();
  Vector3 p0_world = dog_body.localPointToWorld( p0 );
/*
  double q0 = motor0->curPosRad();
  
  double sin0 = sin( q0 );
  double cos0 = cos( q0 );

  Vector3 p1;
  p1.x = p0.x;
  p1.y = cos0 * p0.y - sin0 * p0.z;
  p1.z = sin0 * p0.y + cos0 * p0.z;
*/
  for ( GoalPoint const& gp : goal_points )
  {
    Vector3 const& p = dog_body.localPointToWorld( p0 + gp.pos_local_m );
    gl::drawLine3( p0_world, p, 0xffffff );
    gl::drawSphere( p, 0.005, 0xff0000 );
  }
}

