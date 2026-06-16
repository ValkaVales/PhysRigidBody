#pragma once

#include "robot2_dog_leg.h"
#include "gait_generator.h"

enum class RobotMovingMode
{
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
};


class Robot2Dog : public ComplexObject3D
{
private:
  RobotMovingMode moving_mode;

  GaitGenerator gait;
  Robot2Dog_Leg leg_fl; // front-left
  //Robot2Dog_Leg leg_fr; // front-right
  //Robot2Dog_Leg leg_rl; // rear-left
  //Robot2Dog_Leg leg_rr; // rear-right

  double time_passed;

public:
  Robot2Dog();
  ~Robot2Dog();

  void setGaitType( DogGaitType type );

  //
  void update( double dt );

  // overrided
  virtual void draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const;

private:
  double globalTime() const { return time_passed / 10.0; }
};

