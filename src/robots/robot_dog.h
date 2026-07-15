#pragma once

#include "robot_dog_leg.h"
#include "gait_generator.h"
#include <zygo/physics/i_physics_drawer.h>

using namespace zygo;


enum class RobotMovingMode
{
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
};


class Robot2Dog : public phys::ArticulatedBody
{
private:
  GaitGenerator gait;

  RobotMovingMode moving_mode;

  phys::RigidBody& body;

  Robot2Dog_Leg leg_fl; // front-left
  Robot2Dog_Leg leg_fr; // front-right
  Robot2Dog_Leg leg_rl; // rear-left
  Robot2Dog_Leg leg_rr; // rear-right

public:
  Robot2Dog( phys::PhysicsWorld* phys_world );
  ~Robot2Dog();

  void setGaitType( DogGaitType type );

  //
  void updateController( double dt );

  // overrided
  virtual void draw( phys::IPhysicsDrawer const& drawer, double joints_axis_length ) const;

private:
  static double myGlobalTime();
};

