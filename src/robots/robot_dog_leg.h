#pragma once

#include <zygo/physics/body/articulated_body.h>
#include "motor_joint_controller.h"
#include "leg_kinematics.h"
#include "robot_dog_config.h"
#include <vector>

using namespace zygo;


class RobotDog_Leg
{
private:
  struct GoalPoint
  {
    Vector3 pos_local_m;
    Real duration_s; // TODO: use it
    Real max_duration_s; // TODO: terminate movement to this point if exceeded
    Real switch_dist_m;

    GoalPoint( Vector3 const& pos_local_m, Real duration_s, Real switch_dist_mm )
      : pos_local_m   ( pos_local_m )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( Real x_local_mm, Real y_local_mm, Real z_local_mm, Real duration_s, Real switch_dist_mm )
      : pos_local_m   ( x_local_mm / MILLIMETERS_IN_METER, y_local_mm / MILLIMETERS_IN_METER, z_local_mm / MILLIMETERS_IN_METER )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}
  };

private:
  phys::ArticulatedBody* co;
  phys::RigidBody& dog_body;

  Vector3 leg_origin_world_mm;
  bool inverted_x;

  // per-leg copies of the actuator configs (the leg stays self-contained)
  MotorConfig motor0_config; // abduction
  MotorConfig motor1_config; // hip
  MotorConfig motor2_config; // knee

  MotorJointController* motor0; // abduction
  MotorJointController* motor1; // hip
  MotorJointController* motor2; // knee

  phys::JointLimits lim0; // for motor0
  phys::JointLimits lim1;
  phys::JointLimits lim2;

  // Rigid objects. Not owning, just pointers
  phys::RigidBody * obj1 = nullptr;
  phys::RigidBody * obj2 = nullptr;
  phys::RigidBody * obj3 = nullptr;

  //
  LegKinematics leg_kinematics;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  bool was_moved_to_first_goal_point;

public:
  RobotDog_Leg(
  	  phys::ArticulatedBody * co
  	, phys::RigidBody& dog_body
  	, RobotDogConfig const& config
  	, Vector3 const& leg_origin_world_mm
  	, bool inverted_x
  	, KneeBend knee_bend
  	);

  void createAllObjects();
  void createAllJoints_and_finishInitializing( phys::RigidBody& body );

  MotorJointController& abduction () { return *motor0; }
  MotorJointController& hip       () { return *motor1; }
  MotorJointController& knee      () { return *motor2; }

  MotorJointController const& abduction () const { return *motor0; }
  MotorJointController const& hip       () const { return *motor1; }
  MotorJointController const& knee      () const { return *motor2; }

  Vector3 const& legOriginWorldMm() const { return leg_origin_world_mm; }

  LegKinematics const& kinematics() const { return leg_kinematics; }

  bool moveFootTo( Vector3 const& target_local_pos_m ); // returns false, if can NOT move

  //
  void update( Real dt );
  void processGoalPoints();

  // overrided
  virtual void draw() const;

private:
  static LegKinematicsConfig makeKinematicsConfig( RobotDogConfig const& config, KneeBend knee_bend );

  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};

