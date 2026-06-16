#pragma once

#include "rigid_object3d.h"
#include "my_joint3d.h"
#include <vector>
#include <memory>


class ComplexObject3D
{
public:
  struct SolverIterationStatistics
  {
    int iterations_count = 0;
    int max_iterations_count = 0;
    int global_iteration_when_max_iterations_count = 0;
    long long total_iterations_count = 0LL;

    void update();
    double averageIterationsCount() const;
  };

private:
  bool initialized = false;

  std::vector<std::unique_ptr<RigidObject3D>> objects;
  std::vector<std::unique_ptr<MyJoint3D>>     joints;

  Vector3 initial_total_center_of_mass;
  Vector3 cur_total_center_of_mass;

  SolverIterationStatistics velocity_solver_statistics;
  SolverIterationStatistics position_solver_statistics;

  long long total_calc_time = 0L;

public:
  ComplexObject3D();

  RigidObject3D& createRigidObject( uint color );
  MyJoint3D& createJoint(
    RigidObject3D* a,
    RigidObject3D* b,
    Vector3 anchor,
    Vector3 axis_world
  );

  ComplexObject3D( ComplexObject3D const & ) = delete;
  ComplexObject3D& operator=( ComplexObject3D const & ) = delete;

  virtual void draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const;

  Vector3 const& initialTotalCenterOfMass() const { return initial_total_center_of_mass; }
  Vector3 const& curTotalCenterOfMass    () const { return cur_total_center_of_mass; }

  SolverIterationStatistics const& velocitySolverStatistics() const { return velocity_solver_statistics; }
  SolverIterationStatistics const& positionSolverStatistics() const { return position_solver_statistics; }

  inline long long totalCalcTime() const { return total_calc_time; }

  void calcMainPhysicalParameters( Vector3 const& total_center_of_mass_pos, Vector3& momentum, Vector3& angular_momentum, double& kinetic_energy ) const;

protected:
  void finishInitializing();

  void updateInertia();
  void processTick( double dt );

private:
  void updateTotalCenterOfMass();
};
