#pragma once

#include <vector>
#include "input/keyboard.h"
#include "graphics/debug_objects/time_diagram.h"
#include "graphics/debug_objects/time_diagram_multi.h"
#include "simple_robots_for_test/robot1_simple.h"
#include "robots/robot2_dog.h"

const int X1 = -500;
const int X2 =  500;
const int Y0 =  0;

// for gauss random testing
const int RND_COUNT = 1000000;
const int RND_VECTOR_CAPACITY = 20;
const double RND_MEAN = 10.0;
const double RND_SIGMA = 3.0;


class World : public KeyCallback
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
  //Robot1 robot1;
  Robot2Dog robot1;

  MinMaxCur minmax_kinetic_energy;
  MinMaxCur minmax_linear_momentum;
  MinMaxCur minmax_angular_momentum;

  TimeDiagram energy_diagram;
  TimeDiagramMulti linear_momentum_diagram;
  TimeDiagramMulti angular_momentum_diagram;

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
  ComplexObject3D::SolverIterationStatistics const& velocitySolverStatistics() const { return robot1.velocitySolverStatistics(); }
  ComplexObject3D::SolverIterationStatistics const& positionSolverStatistics() const { return robot1.positionSolverStatistics(); }

  inline long long totalCalcTime() const { return robot1.totalCalcTime(); }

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
};

