#include "complex_object.h"
#include <math/common/base.h>
#include <graphics/mygl.h>
#include <common/globals.h>
#include <common/common_funcs.h>
#include <chrono>

const int VELOCITY_MAX_ITERATIONS_COUNT = 1000; // This is the MAXIMUM ALLOWED value! Real values are 1 or 2. And 10 as real maximum (at the start).
const int POSITION_MAX_ITERATIONS_COUNT = 5;

using namespace std;


// ------------------------------------------------------------------------------------------- SolverIterationStatistics
void ComplexObject3D::SolverIterationStatistics::update()
{
  total_iterations_count += iterations_count;

  if ( iterations_count > max_iterations_count )
  {
    max_iterations_count = iterations_count;
    global_iteration_when_max_iterations_count = Globals::cur_iteration;
  }
}

double ComplexObject3D::SolverIterationStatistics::averageIterationsCount() const
{
  if ( !Globals::cur_iteration )
    return 0;

  return (double)total_iterations_count / (double)Globals::cur_iteration;
}


// ------------------------------------------------------------------------------------------- ComplexObject3D
ComplexObject3D::ComplexObject3D()
{
}

RigidObject3D& ComplexObject3D::createRigidObject( uint color )
{
  MyAssert( !initialized );
  objects.push_back( make_unique<RigidObject3D>( color ) );
  return *objects.back();
}

MyJoint3D& ComplexObject3D::createJoint(
  RigidObject3D* a,
  RigidObject3D* b,
  Vector3 anchor,
  Vector3 axis_world
)
{
  MyAssert( !initialized );
  joints.push_back( make_unique<MyJoint3D>( a, b, anchor, axis_world ) );
  return *joints.back();
}


void ComplexObject3D::updateInertia()
{
  MyAssert( initialized );
  for ( auto& obj : objects )
    obj->updateWorldInertia();
}

void ComplexObject3D::processTick( double dt )
{
  MyAssert( dt > 0.0 );
  MyAssert( initialized );

  auto start = chrono::high_resolution_clock::now();
  //updateInertia();

  for ( auto& joint : joints )
  {
    //joint->applyMotorTorque( dt );
    joint->prepareVelocitySolve();
  }

#ifdef USE_VELOCITY_SOLVER
  for ( int i = 0; i < VELOCITY_MAX_ITERATIONS_COUNT; ++i )
  {
    velocity_solver_statistics.iterations_count = i + 1;
    bool has_error = false;

    for ( auto& joint : joints )
    {
      if ( joint->solveVelocityConstraint( dt ) )
        has_error = true;
    }
    
    if ( !has_error )
      break;
  }

  velocity_solver_statistics.update();
#endif

  for ( auto& obj : objects )
    obj->integrateVelocities( dt );

#ifdef USE_POSITION_SOLVER
  updateInertia();

  for ( int i = 0; i < POSITION_MAX_ITERATIONS_COUNT; ++i )
  {
    position_solver_statistics.iterations_count = i + 1;
    bool has_error = false;

    for ( auto& joint : joints )
    {
      if ( joint->solvePositionConstraint() )
        has_error = true;
    }

    if ( !has_error )
      break;
  }

  position_solver_statistics.update();
#endif

  for ( auto& obj : objects )
  {
    obj->normalizeQuaternion();
    obj->updateWorldInertia();
  }

  updateTotalCenterOfMass();

  auto end = chrono::high_resolution_clock::now();

  auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
  total_calc_time += duration_us;
}

void ComplexObject3D::draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const
{
  MyAssert( initialized );

  for ( auto const& obj : objects )
    obj->draw( forces_length );

  for ( auto const& joint : joints )
    joint->draw( forces_length, joints_axis_length, joints_torque_visual_coef );
}

void ComplexObject3D::updateTotalCenterOfMass()
{
  MyAssert( initialized );

  cur_total_center_of_mass.reset();
  double total_mass = 0.0;

  for ( auto const& obj : objects )
  {
    cur_total_center_of_mass += obj->centerOfMassPos() * obj->getMass();
    total_mass += obj->getMass();
  }

  MyAssert( total_mass > BIG_EPSILON );
  cur_total_center_of_mass /= total_mass;
}

void ComplexObject3D::finishInitializing()
{
  MyAssert( !initialized );
  initialized = true;

  updateTotalCenterOfMass();
  initial_total_center_of_mass = cur_total_center_of_mass;
}


void ComplexObject3D::calcMainPhysicalParameters( Vector3 const& total_center_of_mass_pos, Vector3& momentum, Vector3& angular_momentum, double& kinetic_energy ) const
{
  MyAssert( initialized );

  momentum        .reset();
  angular_momentum.reset();
  kinetic_energy = 0.0;

  for ( auto const& obj : objects )
  {
    Vector3 obj_momentum;
    Vector3 obj_angular_momentum;
    double  obj_kinetic_energy;

    obj->calcThisObjectMainPhysicalParameters( total_center_of_mass_pos, obj_momentum, obj_angular_momentum, obj_kinetic_energy );

    momentum          += obj_momentum;
    angular_momentum  += obj_angular_momentum;
    kinetic_energy    += obj_kinetic_energy;
  }
}
