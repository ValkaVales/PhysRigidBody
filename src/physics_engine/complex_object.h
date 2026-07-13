#pragma once

#include "rigid_object3d.h"
#include "my_joint3d.h"
#include <vector>
#include <memory>


class PhysicsWorld;


struct SolverIterationStatistics
{
  int iterations_count = 0;
  int max_iterations_count = 0;
  int count_of_max_iterations_count = 0;
  long long global_iteration_when_max_iterations_count = 0;
  long long total_iterations_count = 0LL;

  void update();
  double averageIterationsCount() const;
};

class ComplexObject3D
{
private:
  bool initialized = false;
  PhysicsWorld* phys_world;

  std::vector<std::unique_ptr<RigidObject3D>> objects;
  std::vector<std::unique_ptr<MyJoint3D>>     joints;

  Vector3 initial_total_center_of_mass;
  Vector3 cur_total_center_of_mass;

  SolverIterationStatistics velocity_solver_statistics;
  SolverIterationStatistics position_solver_statistics;

  long long total_calc_time = 0L;

public:
  ComplexObject3D( PhysicsWorld* phys_world );

  PhysicsWorld* physWorld() { return phys_world; }

  RigidObject3D& createRigidObject( uint color );
  MyJoint3D& createJoint(
    RigidObject3D* a,
    RigidObject3D* b,
    Vector3 anchor,
    Vector3 axis_world
  );

  void rebuildPhysicalParameters_afterAllObjectsCreating();


  ComplexObject3D( ComplexObject3D const & ) = delete;
  ComplexObject3D& operator=( ComplexObject3D const & ) = delete;

  // Гранулярные фазы шага — чтобы PhysicsWorld мог чередовать проходы по суставам и по контактам в одном solve-цикле.
  void applyGravity( Vector3 const& g, double dt );
  void prepareSolve();                    // updateInertia + prepareVelocitySolve по суставам
  void updateInertia();

  bool solveVelocitiesOnce( double dt );  // один Gauss-Seidel проход по суставам
  void integrateVelocities( double dt );  // интегрирование скоростей всех тел
  bool solvePositionsOnce();

  void finalizeStep();                    // нормализация кватернионов + world-инерция + ЦМ

  //
  virtual void draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const;

  Vector3 const& initialTotalCenterOfMass() const { return initial_total_center_of_mass; }
  Vector3 const& curTotalCenterOfMass    () const { return cur_total_center_of_mass; }

  SolverIterationStatistics const& velocitySolverStatistics() const { return velocity_solver_statistics; }
  SolverIterationStatistics const& positionSolverStatistics() const { return position_solver_statistics; }

  inline long long totalCalcTime() const { return total_calc_time; }

  void calcMainPhysicalParameters( Vector3 const& total_center_of_mass_pos, Vector3& momentum, Vector3& angular_momentum, double& kinetic_energy ) const;

protected:
  void finishInitializing();

  void processTick( double dt );

private:
  void updateTotalCenterOfMass();
};
