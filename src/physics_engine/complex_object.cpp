#include "complex_object.h"
#include "physics_world.h"
#include <zygo/math/common/scalar.h>
#include <zygo/app/sim_clock.h>
#include <zygo/core/assert.h>
#include <zygo/app/sim_clock.h>
#include <zygogl/zygogl.h>
#include <chrono>

const int VELOCITY_MAX_ITERATIONS_COUNT = 1000; // This is the MAXIMUM ALLOWED value! Real values are 1 or 2. And 10 as real maximum (at the start).
const int POSITION_MAX_ITERATIONS_COUNT = 5;

using namespace std;

extern SimClock g_sim;


// ------------------------------------------------------------------------------------------- SolverIterationStatistics
void SolverIterationStatistics::update()
{
  total_iterations_count += iterations_count;

  if ( iterations_count > max_iterations_count )
  {
    count_of_max_iterations_count = 1;
    max_iterations_count = iterations_count;
    global_iteration_when_max_iterations_count = g_sim.stepIndex();
  } else
  if ( iterations_count == max_iterations_count)
  {
    ++count_of_max_iterations_count;
  }
}

double SolverIterationStatistics::averageIterationsCount() const
{
  return (double)total_iterations_count / (double)g_sim.stepIndex();
}


// ------------------------------------------------------------------------------------------- ComplexObject3D
ComplexObject3D::ComplexObject3D( PhysicsWorld* phys_world )
  : phys_world ( phys_world )
{
}

RigidObject3D& ComplexObject3D::createRigidObject( uint color )
{
  ZgAssert( !initialized );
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
  ZgAssert( !initialized );
  joints.push_back( make_unique<MyJoint3D>( a, b, anchor, axis_world ) );
  return *joints.back();
}


void ComplexObject3D::updateInertia()
{
  ZgAssert( initialized );
  for ( auto& obj : objects )
    obj->updateWorldInertia();
}


void ComplexObject3D::applyGravity( Vector3 const& g, double dt )
{
  ZgAssert( initialized );

  for ( auto& obj : objects )
    obj->applyGravity( g, dt );
}

void ComplexObject3D::prepareSolve()
{
  ZgAssert( initialized );

  updateInertia(); // world-инерция актуальна перед solve

  for ( auto& joint : joints )
  {
    //joint->applyMotorTorque( dt );
    joint->prepareVelocitySolve();
  }
}

bool ComplexObject3D::solveVelocitiesOnce( double dt )
{
  bool has_error = false;

#ifdef USE_VELOCITY_SOLVER
  for ( auto& joint : joints )
    if ( joint->solveVelocityConstraint( dt ) )
      has_error = true;
#endif

  return has_error;
}

void ComplexObject3D::integrateVelocities( double dt )
{
  for ( auto& obj : objects )
    obj->integrateVelocities( dt );
}

bool ComplexObject3D::solvePositionsOnce()
{
  bool has_error = false;

#ifdef USE_POSITION_SOLVER
  for ( auto& joint : joints )
    if ( joint->solvePositionConstraint() )
      has_error = true;
#endif

  return has_error;
}

void ComplexObject3D::finalizeStep()
{
  for ( auto& obj : objects )
  {
    obj->normalizeQuaternion();
    obj->updateWorldInertia();
  }

  updateTotalCenterOfMass();
}

// Легаси-путь (без гравитации и контактов): теперь через гранулярные фазы.
void ComplexObject3D::processTick( double dt )
{
  ZgAssert( dt > 0.0 );
  ZgAssert( initialized );

  auto start = chrono::high_resolution_clock::now();

  prepareSolve();

#ifdef USE_VELOCITY_SOLVER
  for ( int i = 0; i < VELOCITY_MAX_ITERATIONS_COUNT; ++i )
  {
    velocity_solver_statistics.iterations_count = i + 1;
    if ( !solveVelocitiesOnce( dt ) )
      break;
  }
  velocity_solver_statistics.update();
#endif

  integrateVelocities( dt );
  finalizeStep();

  auto end = chrono::high_resolution_clock::now();
  total_calc_time += chrono::duration_cast<chrono::microseconds>( end - start ).count();
}


void ComplexObject3D::updateTotalCenterOfMass()
{
  ZgAssert( initialized );

  cur_total_center_of_mass.reset();
  double total_mass = 0.0;

  for ( auto const& obj : objects )
  {
    cur_total_center_of_mass += obj->centerOfMassPos() * obj->getMass();
    total_mass += obj->getMass();
  }

  ZgAssert( total_mass > BIG_EPSILON );
  cur_total_center_of_mass /= total_mass;
}

void ComplexObject3D::rebuildPhysicalParameters_afterAllObjectsCreating()
{
  ZgAssert( !initialized );
  for ( auto& obj : objects )
    obj->rebuildPhysicalParameters();
}

void ComplexObject3D::finishInitializing()
{
  ZgAssert( !initialized );
  initialized = true;

  updateTotalCenterOfMass();
  initial_total_center_of_mass = cur_total_center_of_mass;
}


void ComplexObject3D::draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const
{
  ZgAssert( initialized );

  for ( auto const& obj : objects )
    obj->draw( forces_length );

  for ( auto const& joint : joints )
    joint->draw( forces_length, joints_axis_length, joints_torque_visual_coef );
}

void ComplexObject3D::calcMainPhysicalParameters( Vector3 const& total_center_of_mass_pos, Vector3& momentum, Vector3& angular_momentum, double& kinetic_energy ) const
{
  ZgAssert( initialized );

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
