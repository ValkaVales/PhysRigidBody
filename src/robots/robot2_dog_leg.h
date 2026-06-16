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
    Vector3 p;
    double duration; // TODO: use it!
    double switch_dist;

    GoalPoint( Vector3 const& p, double duration, double switch_dist_mm )
      : p ( p )
      , duration ( duration )
      , switch_dist ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( double x_mm, double y_mm, double z_mm, double duration, double switch_dist_mm )
      : p ( x_mm / MILLIMETERS_IN_METER, y_mm / MILLIMETERS_IN_METER, z_mm / MILLIMETERS_IN_METER )
      , duration ( duration )
      , switch_dist ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}
  };

private:
  MotorJointController* motor0; // abduction
  MotorJointController* motor1; // hip
  MotorJointController* motor2; // knee

  JointLimits lim0; // for motor0
  JointLimits lim1;
  JointLimits lim2;

  LegKinematics leg_kinematics;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  Vector3 start_point;

public:
  Robot2Dog_Leg( ComplexObject3D & co );

  MotorJointController& abduction () { return *motor0; }
  MotorJointController& hip       () { return *motor1; }
  MotorJointController& knee      () { return *motor2; }

  MotorJointController const& abduction () const { return *motor0; }
  MotorJointController const& hip       () const { return *motor1; }
  MotorJointController const& knee      () const { return *motor2; }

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

