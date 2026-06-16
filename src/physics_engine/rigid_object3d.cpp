#include "rigid_object3d.h"
#include "math/common/base.h"
#include <common/common_funcs.h>
#include <graphics/mygl.h>
#include "helper_phys_funcs.h"


RigidObject3D::RigidObject3D( uint color )
  : initialized ( false )

  , total_mass  ( 0.0 )
  , inv_mass    ( 0.0 )
  , color       ( color )

  , inertia_tensor_local    ( 3, 3 )
  , inertia_tensor_local_inv( 3, 3 )
  , inertia_tensor_world    ( 3, 3 )
  , inertia_tensor_world_inv( 3, 3 )
{
  inertia_tensor_local    .makeAllZero();
  inertia_tensor_local_inv.makeAllZero();
  inertia_tensor_world    .makeAllZero();
  inertia_tensor_world_inv.makeAllZero();
}

void RigidObject3D::clearGeometry()
{
  shapes.clear();

  total_mass = 0.0;
  inv_mass = 0.0;

  inertia_tensor_local    .makeAllZero();
  inertia_tensor_local_inv.makeAllZero();
  inertia_tensor_world    .makeAllZero();
  inertia_tensor_world_inv.makeAllZero();

  center_of_mass_pos.reset();
  speed             .reset();
  angular_speed     .reset();
  //angular_momentum  .reset();

  rotation_quaternion = Quaternion();
}

void RigidObject3D::normalizeQuaternion()
{
  rotation_quaternion.normalize();
}

void RigidObject3D::updateWorldInertia()
{
  Matrix R = rotation_quaternion.toRotationMatrix();
  Matrix Rt = R.transpose();

  inertia_tensor_world     = R * inertia_tensor_local     * Rt;
  inertia_tensor_world_inv = R * inertia_tensor_local_inv * Rt;

  syncAngularMomentumFromAngularSpeed();
}

Vector3 RigidObject3D::localPointToWorld( const Vector3& pLocal ) const
{
  return center_of_mass_pos + rotation_quaternion.rotateVector3( pLocal );
}

Vector3 RigidObject3D::worldPointToLocal( const Vector3& p_world ) const
{
  return rotation_quaternion.rotateInverseVector3( p_world - center_of_mass_pos );
}

Vector3 RigidObject3D::localDirToWorld( const Vector3& dirLocal ) const
{
  return rotation_quaternion.rotateVector3( dirLocal );
}

Vector3 RigidObject3D::pointVelocityWorld( const Vector3& worldPoint ) const
{
  Vector3 r = worldPoint - center_of_mass_pos;
  return speed + angular_speed.crossProduct( r );
}

Vector3 RigidObject3D::worldVectorToLocal( Vector3 const& v ) const
{
  //return rotation_quaternion.rotateInverseVector3( v );
  return rotation_quaternion.getConjugate().rotateVector3( v );
}
Vector3 RigidObject3D::localVectorToWorld( Vector3 const& v ) const
{
  return rotation_quaternion.rotateVector3( v );
}


void RigidObject3D::applyImpulseAtWorldPoint( const Vector3& impulse, const Vector3& world_point )
{
  if ( isStatic() )
    return;

  speed += impulse * inv_mass;

  Vector3 r = world_point - center_of_mass_pos;
  Vector3 angular_impulse = r.crossProduct( impulse );

  applyAngularImpulse( angular_impulse );
}

void RigidObject3D::applyAngularImpulse( const Vector3& angular_impulse )
{
  if ( isStatic() )
    return;

#if 0
  angular_momentum += angular_impulse;
  angular_speed = inertia_tensor_world_inv.multiplyByVector3( angular_momentum ); // TODO!
#else
  Vector3 mul = inertia_tensor_world_inv.multiplyByVector3( angular_impulse );
  angular_speed += mul;

  // optional cache/debug sync
  syncAngularMomentumFromAngularSpeed();
#endif
}

void RigidObject3D::addAngularSpeed( Vector3 const& angular_speed_addon )
{
  MyAssert( initialized );

  angular_speed += angular_speed_addon;
  syncAngularMomentumFromAngularSpeed();
}

void RigidObject3D::syncAngularMomentumFromAngularSpeed()
{
  // angular_momentum is not used, so its calculation is commented.
  //angular_momentum = inertia_tensor_world.multiplyByVector3( angular_speed );
}


void RigidObject3D::calcMass_and_localCenterOfMass()
{
  total_mass = 0.0;
  center_of_mass_pos.reset();

  double mass_sum = 0.0;

  for ( auto const& shape : shapes )
  {
    if ( shape.get() == nullptr )
      continue;

    double m = shape->getMass();
    Vector3 shape_com = shape->calcLocalCenterOfMass();

    total_mass += m;
    center_of_mass_pos += shape_com * m;
    mass_sum += m;
  }

  MyAssert( mass_sum > BIG_EPSILON );

  center_of_mass_pos /= mass_sum;

  inv_mass = 1.0 / total_mass;
  if ( inv_mass < SMALL_EPSILON )
  {
    printf( "inv_mass %f   Object made static\r\n", inv_mass );
    inv_mass = 0.0; // static object
  }
}

void RigidObject3D::rebuildPhysicalParameters() // should be called only once!
{
  MyAssert( !initialized );
  initialized = true;

  total_mass  = 0.0;
  inv_mass    = 0.0;
    
  inertia_tensor_local    .makeAllZero();
  inertia_tensor_local_inv.makeAllZero();
  inertia_tensor_world    .makeAllZero();
  inertia_tensor_world_inv.makeAllZero();

  if ( shapes.empty() )
    return;

  // 1. Считаем массу и локальный центр масс
  calcMass_and_localCenterOfMass();

  // 2. Сдвигаем все shape-ы так, чтобы центр масс объекта стал в (0,0,0)
  Vector3 minus_center_of_mass_pos = -center_of_mass_pos;

  for ( auto& shape : shapes )
  {
    if ( shape.get() != nullptr )
      shape->addToLocalPos( minus_center_of_mass_pos );
  }

  // 3. Считаем общий тензор инерции
  for ( auto& shape : shapes )
  {
    if ( shape.get() == nullptr )
      continue;

    Matrix I_part_local = shape->calcLocalInertiaTensorForPart();

    // Поворот shape-а внутри объекта
    Matrix R = shape->localRot().toRotationMatrix();
    Matrix Rt = R.transpose();

    // Поворачиваем тензор в локальную систему объекта
    Matrix I_part_rotated = R * I_part_local * Rt;

    // Добавляем перенос по Штейнеру
    Vector3 d = shape->localPos(); // после сдвига это уже вектор от общего COM объекта
    Matrix I_shift = calcParallelAxisTerm( shape->getMass(), d );

    inertia_tensor_local += I_part_rotated;
    inertia_tensor_local += I_shift;
  }

  inertia_tensor_local_inv = inertia_tensor_local.inverse3x3();

  validateInertiaTensor3x3_withAsserts( inertia_tensor_local );
  validateInertiaTensor3x3_withAsserts( inertia_tensor_local_inv );

  // 4. Пересчитываем мировой тензор
  updateWorldInertia();
}

Vector3 RigidObject3D::calcOmegaBodyDerivative( Vector3 const& omega_body, Vector3 const& torque_body ) const
{
  Vector3 Iw = inertia_tensor_local.multiplyByVector3( omega_body );
  Vector3 gyro = omega_body.crossProduct( Iw );
  Vector3 rhs = torque_body - gyro;
  return inertia_tensor_local_inv.multiplyByVector3( rhs );
}


void RigidObject3D::calcThisObjectMainPhysicalParameters(
  Vector3 const& total_center_of_mass_pos,
  Vector3& momentum,
  Vector3& angular_momentum,
  double& kinetic_energy ) const
{
  // 1. Импульс
  momentum = speed * total_mass;

  // 2. Угловой момент относительно центра масс ВСЕЙ системы
  Vector3 r = center_of_mass_pos - total_center_of_mass_pos;

  Vector3 orbital_angular_momentum = r.crossProduct( momentum );
  Vector3 spin_angular_momentum = inertia_tensor_world.multiplyByVector3( angular_speed );

  angular_momentum = orbital_angular_momentum + spin_angular_momentum;

  // 3. Кинетическая энергия
  double translational_energy =
    NUMBER_HALF * total_mass * speed.lengthSqr();

  Vector3 Iw = inertia_tensor_world.multiplyByVector3( angular_speed );
  double rotational_energy = NUMBER_HALF * (angular_speed * Iw); // dot product

  kinetic_energy = translational_energy + rotational_energy;
}

void RigidObject3D::draw( double force_visual_length ) const
{
  Vector3 pos = center_of_mass_pos;

  for ( auto const& shape : shapes )
    shape->draw( pos, rotation_quaternion );

  //MyGL::drawSphere( pos, 0.15, 0x777777 );
  //MyGL::drawSphere( pos, 0.01, 0x777777 );
}
