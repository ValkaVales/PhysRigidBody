#include "rigid_object3d.h"
#include "math/common/base.h"
#include <common/common_funcs.h>

//#define USE_SIMPLE_INTEGRATION
#define USE_EULER_BODY_INTEGRATION


#ifdef USE_SIMPLE_INTEGRATION

void RigidObject3D::integrateVelocities( double dt )
{
  center_of_mass_pos += speed * dt;

  Quaternion dq = Quaternion::calcRotationQuaternion_fromAngularVelocity( angular_speed, dt );
  rotation_quaternion.rotateByRotationQuaternion( dq );
}

#else

#ifdef USE_EULER_BODY_INTEGRATION
void RigidObject3D::integrateVelocities( double dt )
{
  center_of_mass_pos += speed * dt;

  // 1. Текущее omega в локальной системе тела
  Vector3 omega_body_0 = worldVectorToLocal( angular_speed );

  // 2. Для свободного тела внешний torque = 0
  Vector3 torque_body( 0.0, 0.0, 0.0 );

  // 3. Полушаг по уравнениям Эйлера в body-frame
  Vector3 domega0 = calcOmegaBodyDerivative( omega_body_0, torque_body );
  Vector3 omega_body_mid = omega_body_0 + domega0 * (dt * 0.5);

  // 4. Поворачиваем тело через omega_mid, но уже в world-space
  Vector3 omega_world_mid = localVectorToWorld( omega_body_mid );

  Quaternion dq = Quaternion::calcRotationQuaternion_fromAngularVelocity( omega_world_mid, dt );
  rotation_quaternion.rotateByRotationQuaternion( dq );
  rotation_quaternion.normalize();

  // 5. Полный шаг по omega_body через midpoint RHS
  Vector3 domega_mid = calcOmegaBodyDerivative( omega_body_mid, torque_body );
  Vector3 omega_body_1 = omega_body_0 + domega_mid * dt;

  // 6. После обновления ориентации пересчитываем world inertia
  updateWorldInertia();

  // 7. Возвращаем angular_speed в мир
  angular_speed = localVectorToWorld( omega_body_1 );
  syncAngularMomentumFromAngularSpeed();
}
#else
void RigidObject3D::integrateVelocities( double dt )
{
  center_of_mass_pos += speed * dt;

  Vector3 L_spin = inertia_tensor_world.multiplyByVector3( angular_speed );

  Quaternion q_old = rotation_quaternion;
  Matrix I_old_inv = inertia_tensor_world_inv;

  // omega в начале шага
  Vector3 omega0 = I_old_inv.multiplyByVector3( L_spin );

  // пробный полушаг
  Quaternion dq_half = Quaternion::calcRotationQuaternion_fromAngularVelocity( omega0, dt * 0.5 );
  rotation_quaternion = q_old;
  rotation_quaternion.rotateByRotationQuaternion( dq_half );
  rotation_quaternion.normalize();

  updateWorldInertia();

  // omega в середине шага
  Vector3 omega_mid = inertia_tensor_world_inv.multiplyByVector3( L_spin );

  // полный шаг уже через midpoint omega
  rotation_quaternion = q_old;
  Quaternion dq_full = Quaternion::calcRotationQuaternion_fromAngularVelocity( omega_mid, dt );
  rotation_quaternion.rotateByRotationQuaternion( dq_full );
  rotation_quaternion.normalize();

  updateWorldInertia();

  // согласуем omega с новым тензором
  angular_speed = inertia_tensor_world_inv.multiplyByVector3( L_spin );
  syncAngularMomentumFromAngularSpeed();
}
#endif

#endif // USE_SIMPLE_INTEGRATION
