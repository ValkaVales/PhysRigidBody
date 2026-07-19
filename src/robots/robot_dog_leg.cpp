#include "robot_dog_leg.h"
#include <zygo/physics/world/physics_world.h>
#include <zygogl/zygogl.h>


LegKinematicsConfig RobotDog_Leg::makeKinematicsConfig( RobotDogConfig const& config, KneeBend knee_bend )
{
  LegKinematicsConfig c = config.leg_kinematics;
  c.preferred_knee = knee_bend;
  return c;
}

RobotDog_Leg::RobotDog_Leg( phys::ArticulatedBody * co, phys::RigidBody& dog_body, RobotDogConfig const& config, Vector3 const& leg_origin_world_mm, bool inverted_x, KneeBend knee_bend )
  : co                  ( co )
  , dog_body            ( dog_body )
  , leg_origin_world_mm ( leg_origin_world_mm )
  , inverted_x          ( inverted_x )

  , motor0_config ( config.abduction )
  , motor1_config ( config.hip )
  , motor2_config ( config.knee )

  , motor0 ( nullptr )
  , motor1 ( nullptr )
  , motor2 ( nullptr )

  , lim0 ( config.abduction.min_angle_deg, config.abduction.max_angle_deg )
  , lim1 ( config.hip      .min_angle_deg, config.hip      .max_angle_deg )
  , lim2 ( config.knee     .min_angle_deg, config.knee     .max_angle_deg )

  , leg_kinematics( makeKinematicsConfig( config, knee_bend ), lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
  , was_moved_to_first_goal_point ( false )
{
}

void RobotDog_Leg::createAllObjects()
{
  Vector3 const& p0 = leg_origin_world_mm;

  obj1 = &co->createRigidBody( 0x0000ff );
  obj2 = &co->createRigidBody( 0x00ffff );
  obj3 = &co->createRigidBody( 0xffff00 );

  // obj1
  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40, -50, -11 ), p0 + Vector3( 40,  50,  -20 ) );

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
}

void RobotDog_Leg::createAllJoints_and_finishInitializing( phys::RigidBody& body )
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

  motor0 = new MotorJointController( joint0, lim0, motor0_config.max_velocity_deg_s, motor0_config.max_torque_nm ); // abduction
  motor1 = new MotorJointController( joint1, lim1, motor1_config.max_velocity_deg_s, motor1_config.max_torque_nm ); // hip
  motor2 = new MotorJointController( joint2, lim2, motor2_config.max_velocity_deg_s, motor2_config.max_torque_nm ); // knee

  initGoalPoints();
}


void RobotDog_Leg::update( Real dt )
{
  motor0->update( dt );
  motor1->update( dt );
  motor2->update( dt );
}

void RobotDog_Leg::draw() const
{
  Vector3 p0 = (leg_origin_world_mm / MILLIMETERS_IN_METER) + leg_kinematics.hipOffset();
  Vector3 p0_world = dog_body.localPointToWorld( p0 );
  
  for ( GoalPoint const& gp : goal_points )
  {
    Vector3 const& p = dog_body.localPointToWorld( p0 + gp.pos_local_m );
    gl::drawLine3( p0_world, p, 0xffffff );
    gl::drawSphere( p, 0.005, 0xff0000 );
  }
}

