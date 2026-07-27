#pragma once

#include "../robot_dog.h"
#include "leg_actuators_sim.h"
#include <zygo/physics/body/articulated_body.h>
#include <zygo/physics/i_physics_drawer.h>

using namespace zygo;


// Builds the simulated plant of one leg: rigid bodies, hinge joints and joint motor controllers.
// The bodies and joints live in the ArticulatedBody;
// the motor controllers are created and owned here.
class LegSimPlant
{
private:
  phys::ArticulatedBody* ab;
  RobotDogConfig const* config;

  Vector3 leg_origin_body_mm;
  bool inverted_x;

  // Rigid objects. Not owning, just pointers
  phys::RigidBody * obj1 = nullptr;
  phys::RigidBody * obj2 = nullptr;
  phys::RigidBody * obj3 = nullptr;

  MotorJointController* motor0 = nullptr; // abduction
  MotorJointController* motor1 = nullptr; // hip
  MotorJointController* motor2 = nullptr; // knee

public:
  LegSimPlant( phys::ArticulatedBody* ab, RobotDogConfig const& config, Vector3 const& leg_origin_body_mm, bool inverted_x );
  ~LegSimPlant();

  LegSimPlant( LegSimPlant const& ) = delete;
  LegSimPlant& operator=( LegSimPlant const& ) = delete;

  void createBodies();
  void createJointsAndMotors( phys::RigidBody& trunk );

  LegActuatorsSim::Setup makeActuatorsSetup() const;

private:
  Vector3 hipOffsetMm() const { return config->leg_kinematics.hip_offset_mm; }
  Real    thighLenMm () const { return config->leg_kinematics.thigh_len_mm; }
  Real    shinLenMm  () const { return config->leg_kinematics.shin_len_mm; }
  Real    footRadiusMm () const { return config->foot_radius_mm; }

  // The shoulder always mates toward the middle of the body: -X for the front legs, +X for the rear ones.
  // Both the mating cylinder and the joint0 anchor use this sign.
  Real shoulderSignX() const { return inverted_x ? -1.0f : +1.0f; }
};


// The simulated robot: trunk + four leg plants + the shared RobotDog controller on top of them.
// The controller itself knows nothing about the physics world - it talks to the motors through LegActuatorsSim.
class RobotDogSim : public phys::ArticulatedBody
{
private:
  RobotDogConfig config;

  phys::RigidBody& body;

  // Trunk center of mass in the DESIGN frame the geometry was authored in.
  // Latched once at the end of the ctor; see the comment there and in drawLegGoalPoints().
  Vector3 body_design_com_m;

  LegSimPlant plant_fl; // front-left
  LegSimPlant plant_fr; // front-right
  LegSimPlant plant_rl; // rear-left
  LegSimPlant plant_rr; // rear-right

  RobotDog* dog = nullptr; // created at the end of the ctor, after the plant is fully built

public:
  RobotDogSim( phys::PhysicsWorld* phys_world, RobotDogConfig const& config, RobotMovingMode moving_mode );
  ~RobotDogSim();

  RobotDogSim( RobotDogSim const& ) = delete;
  RobotDogSim& operator=( RobotDogSim const& ) = delete;

  RobotDog      & controller()       { return *dog; }
  RobotDog const& controller() const { return *dog; }

  void setGaitType( DogGaitType type ) { dog->setGaitType( type ); }

  void init()                      { dog->init(); }
  void updateController( Real dt ) { dog->updateController( dt ); }

  // overrided
  virtual void draw( phys::IPhysicsDrawer const& drawer, Real joints_axis_length ) const;

private:
  void drawLegGoalPoints( RobotDog_Leg const& leg ) const;
};

