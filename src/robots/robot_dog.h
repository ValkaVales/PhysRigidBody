#pragma once

#include "robot_dog_leg.h"
#include "gait_generator.h"

enum class RobotMovingMode
{
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
};


class Robot2Dog : public ComplexObject3D
{
private:
  GaitGenerator gait;

  RobotMovingMode moving_mode;

  RigidObject3D& body;

  Robot2Dog_Leg leg_fl; // front-left
  Robot2Dog_Leg leg_fr; // front-right
  Robot2Dog_Leg leg_rl; // rear-left
  Robot2Dog_Leg leg_rr; // rear-right

public:
  Robot2Dog( PhysicsWorld* phys_world );
  ~Robot2Dog();

  void setGaitType( DogGaitType type );

  //
  void updateController( double dt );

  // overrided
  virtual void draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const;

private:
  static double myGlobalTime();
};

