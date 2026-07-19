#pragma once

#include "robot_dog_config.h"
#include "robot_dog_leg.h"
#include "gait_generator.h"
#include "simple_jump.h"
#include <zygo/physics/i_physics_drawer.h>

using namespace zygo;


enum class RobotMovingMode
{
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
  SIMPLE_JUMPING,
};


class RobotDog : public phys::ArticulatedBody
{
private:
  RobotDogConfig config; // must stay before the legs: they are initialized from it

  GaitGenerator gait;

  RobotMovingMode moving_mode;

  phys::RigidBody& body;

  RobotDog_Leg leg_fl; // front-left
  RobotDog_Leg leg_fr; // front-right
  RobotDog_Leg leg_rl; // rear-left
  RobotDog_Leg leg_rr; // rear-right

  SimpleJumpController simple_jump_controller;

public:
  RobotDog( phys::PhysicsWorld* phys_world, RobotDogConfig const& config );
  ~RobotDog();

  void init();

  RobotDogConfig const& cfg() const { return config; }

  GaitGenerator      & gaitGenerator()       { return gait; }
  GaitGenerator const& gaitGenerator() const { return gait; }

  void setGaitType( DogGaitType type );
  void setGaitParams( GaitParams const& params ); // smooth transition to arbitrary params

  void updateController( Real dt );

  // overrided
  virtual void draw( phys::IPhysicsDrawer const& drawer, Real joints_axis_length ) const;

private:
  void initSimpleJump();

  static double myGlobalTime(); // in seconds
};

