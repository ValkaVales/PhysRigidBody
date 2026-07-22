#pragma once

#include <vector>
#include <zygo/physics/world/physics_world.h>
#include <zygo/physics/terrain/terrain.h>
#include <zygogl/input/keyboard.h>
#include <zygogl/debug/time_diagram.h>
#include <zygogl/debug/phys_drawer.h>
#include "simple_robots_for_test/robot1_simple.h"
#include "robots/robot_dog.h"
#include "robots/platform/robot_dog_sim.h"

const int X1 = -500;
const int X2 =  500;
const int Y0 =  0;

// for gauss random testing
const int RND_COUNT = 1000000;
const int RND_VECTOR_CAPACITY = 20;
const double RND_MEAN = 10.0;
const double RND_SIGMA = 3.0;

using namespace zygo;


class World : public gl::KeyCallback
{
private:
  struct MinMaxCur
  {
    double min;
    double max;
    double cur;

    MinMaxCur();

    void upd( double val );
    inline double diff() const { return max - min; }
  };

private:
  phys::FlatGround terrain;
  //phys::HeightField terrain;
  phys::PhysicsWorld phys_world;

  RobotMovingMode moving_mode;

  RobotDogConfig robot_dog_config;
  //RobotDogSetup robot_dog_setup;
  //RobotDog robot1;
  RobotDogSim robot_sim;

  MinMaxCur minmax_kinetic_energy;
  MinMaxCur minmax_linear_momentum;
  MinMaxCur minmax_angular_momentum;

  gl::TimeDiagram::Params params_energy_diagram;
  gl::TimeDiagram::Params params_linear_momentum_diagram;
  gl::TimeDiagram::Params params_angular_momentum_diagram;

  gl::TimeDiagram energy_diagram;
  gl::TimeDiagram linear_momentum_diagram;
  gl::TimeDiagram angular_momentum_diagram;

  gl::PhysDrawer phys_drawer;

  //TimeDiagramMulti dbg_pA_diagram;
  //TimeDiagramMulti dbg_speed1_diagram;
  //TimeDiagramMulti dbg_rhs_diagram;
  //TimeDiagramMulti dbg_J_diagram;
  //TimeDiagramMulti dbg_angular_speed2_diagram;

  Vector3 angular_momentum;

public:
  World( double common_dt );
  ~World();

  void draw() const;
  void processTick( double dt );

  //
  phys::SolverStatistics const& velocitySolverStatistics() const { return phys_world.velocitySolverStatistics(); }
  phys::SolverStatistics const& positionSolverStatistics() const { return phys_world.positionSolverStatistics(); }

  inline long long totalCalcTime() const { return phys_world.totalCalcTime(); }

  inline double maxEnergy () const { return minmax_kinetic_energy.max; }
  inline double minEnergy () const { return minmax_kinetic_energy.min; }
  inline double curEnergy () const { return minmax_kinetic_energy.cur; }
  inline double diffEnergy() const { return minmax_kinetic_energy.diff(); }

  inline double maxLinearMomentum () const { return minmax_linear_momentum.max; }
  inline double minLinearMomentum () const { return minmax_linear_momentum.min; }
  inline double curLinearMomentum () const { return minmax_linear_momentum.cur; }
  inline double diffLinearMomentum() const { return minmax_linear_momentum.diff(); }

  inline double maxAngularMomentum () const { return minmax_angular_momentum.max; }
  inline double minAngularMomentum () const { return minmax_angular_momentum.min; }
  inline double curAngularMomentum () const { return minmax_angular_momentum.cur; }
  inline double diffAngularMomentum() const { return minmax_angular_momentum.diff(); }

  // KeyCallback
  virtual void onKey( uchar ch );

private:
  //static RobotDog* makeRobotDog();
};

