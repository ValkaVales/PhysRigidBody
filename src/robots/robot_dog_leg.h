#pragma once

#include "../physics_engine/complex_object.h"
#include "motor_joint_controller.h"
#include "leg_kinematics.h"
#include <vector>


class Robot2Dog_Leg
{
private:
  struct GoalPoint
  {
    Vector3 pos_local_m; // Local coordinate
    double duration_s; // TODO: use it!
    double switch_dist_m;

    GoalPoint( Vector3 const& pos_local_m, double duration_s, double switch_dist_mm ) // TODO: make local, not global coordinates!
      : pos_local_m   ( pos_local_m )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( double x_local_mm, double y_local_mm, double z_local_mm, double duration_s, double switch_dist_mm )
      : pos_local_m   ( x_local_mm / MILLIMETERS_IN_METER, y_local_mm / MILLIMETERS_IN_METER, z_local_mm / MILLIMETERS_IN_METER )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}
  };

private:
  ComplexObject3D* co;
  RigidObject3D& dog_body;

  Vector3 leg_origin_world_mm;
  bool inverted_x;

  MotorJointController* motor0; // abduction
  MotorJointController* motor1; // hip
  MotorJointController* motor2; // knee

  JointLimits lim0; // for motor0
  JointLimits lim1;
  JointLimits lim2;

  // Rigid objects. Not owning, just pointers
  //RigidObject3D * obj0 = nullptr;
  RigidObject3D * obj1 = nullptr;
  RigidObject3D * obj2 = nullptr;
  RigidObject3D * obj3 = nullptr;

  //
  LegKinematics leg_kinematics;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  Vector3 start_point;

public:
  Robot2Dog_Leg( ComplexObject3D * co, RigidObject3D& dog_body, Vector3 const& leg_origin_world_mm, bool inverted_x = false );

  void createAllObjects();
  void createAllJoints_and_finishInitializing( RigidObject3D& body );

  MotorJointController& abduction () { return *motor0; }
  MotorJointController& hip       () { return *motor1; }
  MotorJointController& knee      () { return *motor2; }

  MotorJointController const& abduction () const { return *motor0; }
  MotorJointController const& hip       () const { return *motor1; }
  MotorJointController const& knee      () const { return *motor2; }

  Vector3 const& legOriginWorldMm() const { return leg_origin_world_mm; }

  //void setJointTargets( double q0, double q1, double q2 );
  //void setJointTorques( double t0, double t1, double t2 );

  bool moveFootTo( Vector3 const& target_pos ); // returns false, if can NOT move

  //
  void update( double dt );
  void processGoalPoints();

  // overrided
  virtual void draw() const;

private:
  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};

