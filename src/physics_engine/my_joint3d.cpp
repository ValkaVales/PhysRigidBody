#include "my_joint3d.h"
#include "consts_phys.h"
#include "rigid_object3d.h"

#include <zygo/math/common/scalar.h>
#include <zygo/math/common/color.h>
#include <zygo/app/sim_clock.h>
#include <zygogl/zygogl.h>

extern SimClock g_sim;


MyJoint3D::MyJoint3D(
  RigidObject3D* a,
  RigidObject3D* b,
  Vector3 anchor,
  Vector3 axis_world
)
  : objA( a )
  , objB( b )
{
  anchor /= MILLIMETERS_IN_METER;

  Vector3 anchor_local_for_objA = objA->worldPointToLocal( anchor );
  Vector3 anchor_local_for_objB = objB->worldPointToLocal( anchor );

  local_anchor_A = anchor_local_for_objA;
  local_anchor_B = anchor_local_for_objB;

  // axis
  axis_world = Vector3::safeNormalized( axis_world );
  local_axis_A = Vector3::safeNormalized( objA->worldVectorToLocal( axis_world ) );
  local_axis_B = Vector3::safeNormalized( objB->worldVectorToLocal( axis_world ) );
  
  // hinge limit
  // строим любой мировой вектор, перпендикулярный оси
  Vector3 ref_world, tmp;
  axis_world.buildOrthonormalBasisFromAxis( ref_world, tmp );

  local_ref_A = Vector3::safeNormalized( objA->worldVectorToLocal( ref_world ) );
  local_ref_B = Vector3::safeNormalized( objB->worldVectorToLocal( ref_world ) );
}

Vector3 MyJoint3D::worldAnchorA() const { return objA->localPointToWorld( local_anchor_A ); }
Vector3 MyJoint3D::worldAnchorB() const { return objB->localPointToWorld( local_anchor_B ); }

Vector3 MyJoint3D::worldAxisA() const { return Vector3::safeNormalized( objA->localDirToWorld( local_axis_A ) ); }
Vector3 MyJoint3D::worldAxisB() const { return Vector3::safeNormalized( objB->localDirToWorld( local_axis_B ) ); }


#ifdef USE_VELOCITY_SOLVER
#ifdef DEBUG_CONSERVATION_CHECKS
Vector3 MyJoint3D::calcTotalL() const
{
  Vector3 system_com =
    (objA->center_of_mass_pos * objA->total_mass +
      objB->center_of_mass_pos * objB->total_mass)
    / (objA->total_mass + objB->total_mass);

  Vector3 PA = objA->speed * objA->total_mass;
  Vector3 PB = objB->speed * objB->total_mass;

  Vector3 LA_orb = (objA->center_of_mass_pos - system_com).crossProduct( PA );
  Vector3 LB_orb = (objB->center_of_mass_pos - system_com).crossProduct( PB );

  Vector3 L_spin =
    objA->inertia_tensor_world.multiplyByVector3( objA->angular_speed ) +
    objB->inertia_tensor_world.multiplyByVector3( objB->angular_speed );

  return LA_orb + LB_orb + L_spin;
}
#endif

bool MyJoint3D::solveVelocityConstraint( double dt ) // returns true, if still has error
{
  bool has_error = false;
  if ( solveMotorVelocityConstraint ( dt ) ) has_error = true;
  if ( solveAnchorVelocity          ( dt ) ) has_error = true;
  if ( solveAxisVelocity            ( dt ) ) has_error = true;
  if ( solveAngleLimitVelocity      ( dt ) ) has_error = true;
  return has_error;
}

bool MyJoint3D::solveAnchorVelocity( double dt ) // returns true, if still has error
{
  Vector3 pA = worldAnchorA();
  Vector3 pB = worldAnchorB();

  // Одна общая точка приложения для +J и -J:
  // нулевой суммарный импульс/момент => импульс системы сохраняется точно.
  Vector3 p = (pA + pB) * 0.5;
  Vector3 pos_error = pA - pB;

  pA = p;
  pB = p;

  Vector3 rA = pA - objA->center_of_mass_pos;
  Vector3 rB = pB - objB->center_of_mass_pos;

  Vector3 uA = objA->speed + objA->angular_speed.crossProduct( rA );
  Vector3 uB = objB->speed + objB->angular_speed.crossProduct( rB );

  Vector3 relV = uA - uB;

  // Небольшой positional bias, чтобы стягивать точки, если они уже разошлись
#if 1
  Vector3 bias;
  double err_len = pos_error.length();
  if ( err_len > POSITION_LINEAR_SLOP )
  {
    double effective_error = err_len - POSITION_LINEAR_SLOP;

    bias = pos_error * (POSITION_BETA * effective_error / (err_len * dt));
  }
#else
  Vector3 bias = pos_error * (POSITION_BETA / dt);
#endif

  bias.limitLength( MAX_BIAS_SPEED );

  Vector3 rhs = -(relV + bias);

  Matrix K = computeAnchorEffectiveMass4(
    objA->inv_mass,
    objB->inv_mass,
    rA,
    rB,
    objA->inertia_tensor_world_inv,
    objB->inertia_tensor_world_inv
  );

  Vector3 J = K.solve3x3( rhs );
  double J_len = J.limitLength( MAX_IMPULSE );

#ifdef DEBUG_CONSERVATION_CHECKS
  Vector3 L_before = calcTotalL();
#endif

  objA->applyImpulseAtWorldPoint(  J, pA );
  objB->applyImpulseAtWorldPoint( -J, pB );

#ifdef DEBUG_CONSERVATION_CHECKS
  Vector3 L_after = calcTotalL();

  Vector3 dL = L_after - L_before;
  double len = dL.length();
  ZgAssert( isZero( len, BIG_EPSILON ) );
  ZgAssert( dL.isZeroVector( BIG_EPSILON ) );
#endif

  return J_len > MIN_ERROR_FOR_J;
}

bool MyJoint3D::solveAxisVelocity( double dt ) // returns true, if still has error
{
  Vector3 aA = worldAxisA();
  Vector3 aB = worldAxisB();

  ZgAssert( aA.isNormalized() );
  ZgAssert( aB.isNormalized() );

  // Для шарнира +a и -a эквивалентны как ось.
  // Приводим в один "полушар".
  if ( (aA * aB) < 0.0 )
    aB = -aB;

  // Два мировых вектора, перпендикулярных оси A.
  Vector3 t1, t2;
  aA.buildOrthonormalBasisFromAxis( t1, t2 );

  Vector3 wRel = objA->angular_speed - objB->angular_speed;

  // Две строки углового constraint-а
  Vector3 g1 = t1.crossProduct( aB );
  Vector3 g2 = t2.crossProduct( aB );

  double g1_len_sqr = g1.lengthSqr();
  double g2_len_sqr = g2.lengthSqr();
  if ( g1_len_sqr < PHYS_EPSILON && g2_len_sqr < PHYS_EPSILON )
    return false;

  // Скоростная ошибка
  double Cdot1 = wRel * g1;
  double Cdot2 = wRel * g2;

  // Позиционная ошибка наклона оси: насколько aB вышла из плоскости (t1,t2).
  // = проекции aB на t1,t2 (в идеале обе нулевые, т.к. aB должна быть вдоль aA).
  double C1 = t1 * aB;
  double C2 = t2 * aB;

#if 1
  // Baumgarte с deadband: bias только если наклон реально превысил порог.
  // Без него C1,C2 на численном дрожании дают паразитный момент => уход из плоскости.
  double bias1 = 0.0;
  double bias2 = 0.0;
  
  double c_len = sqrt( C1*C1 + C2*C2 );
  if ( c_len > POSITION_ANGULAR_SLOP )
  {
    double scale = ANGULAR_BETA * (c_len - POSITION_ANGULAR_SLOP) / (c_len * dt);
    bias1 = C1 * scale;
    bias2 = C2 * scale;

    double bias_len = sqrt( sqr(bias1) + sqr(bias2) );

    if ( bias_len > MAX_AXIS_BIAS_SPEED )
    {
      double s = MAX_AXIS_BIAS_SPEED / bias_len;
      bias1 *= s;
      bias2 *= s;
    }
  }
#else
  // Baumgarte bias
  double bias1 = ANGULAR_BETA * C1 / dt;
  double bias2 = ANGULAR_BETA * C2 / dt;
#endif

  double rhs1 = -(Cdot1 + bias1);
  double rhs2 = -(Cdot2 + bias2);
  
  Vector3 Ig1A = objA->inertia_tensor_world_inv.multiplyByVector3( g1 );
  Vector3 Ig2A = objA->inertia_tensor_world_inv.multiplyByVector3( g2 );
  Vector3 Ig1B = objB->inertia_tensor_world_inv.multiplyByVector3( g1 );
  Vector3 Ig2B = objB->inertia_tensor_world_inv.multiplyByVector3( g2 );

  double K11 = g1 * (Ig1A + Ig1B) + SOFTNESS;
  double K12 = g1 * (Ig2A + Ig2B);
  double K21 = g2 * (Ig1A + Ig1B);
  double K22 = g2 * (Ig2A + Ig2B) + SOFTNESS;

  double det = K11 * K22 - K12 * K21;
  if ( fabs(det) < PHYS_EPSILON )
    return false;

  double inv_det = 1.0 / det;

  double lambda1 = inv_det * (  K22 * rhs1 - K12 * rhs2 );
  double lambda2 = inv_det * ( -K21 * rhs1 + K11 * rhs2 );

  Vector3 angular_impulse = g1 * lambda1 + g2 * lambda2;
  double angular_implulse_len = angular_impulse.limitLength( MAX_IMPULSE );

#ifdef DEBUG_CONSERVATION_CHECKS
  Vector3 L_before = calcTotalL();
#endif

  objA->applyAngularImpulse(  angular_impulse );
  objB->applyAngularImpulse( -angular_impulse );

#ifdef DEBUG_CONSERVATION_CHECKS
  Vector3 L_after = calcTotalL();

  Vector3 dL = L_after - L_before;
  double len = dL.length();
  ZgAssert( isZero( len, BIG_EPSILON ) );
  ZgAssert( dL.isZeroVector( BIG_EPSILON ) );
#endif

  return angular_implulse_len > MIN_ERROR_FOR_ANGULAR_IMPULSE;
}
#endif


#ifdef USE_POSITION_SOLVER
bool MyJoint3D::solvePositionConstraint()
{
  bool has_error = false;
  if ( solveAnchorPosition() ) has_error = true;
  //if ( solveAxisPosition  () ) has_error = true;
  return has_error;
}

bool MyJoint3D::solveAnchorPosition()
{
  Vector3 pA = worldAnchorA();
  Vector3 pB = worldAnchorB();

  Vector3 err = pA - pB;
  double err_len = err.length();
  if ( err_len < POSITION_ACTIVATION_ERROR )
    return false;

  double correction_len = err_len * POSITION_SOLVER_BETA;
  applyMax( correction_len, MAX_POSITION_LINEAR_CORRECTION );

  Vector3 correction = err * (correction_len / err_len);

  // Как и в velocity solver-е, используем общую точку, чтобы не вносить лишнюю странную пару сил.
  Vector3 p = (pA + pB) * 0.5;

  Vector3 rA = p - objA->center_of_mass_pos;
  Vector3 rB = p - objB->center_of_mass_pos;

  Matrix K = computeAnchorEffectiveMass4(
    objA->inv_mass,
    objB->inv_mass,
    rA,
    rB,
    objA->inertia_tensor_world_inv,
    objB->inertia_tensor_world_inv
  );

  // Нужно уменьшить error, поэтому RHS = -correction.
  Vector3 impulse = K.solve3x3( -correction );
  double impulse_len = impulse.limitLength( MAX_IMPULSE );

  applyPositionImpulseAtWorldPoint( *objA,  impulse, p );
  applyPositionImpulseAtWorldPoint( *objB, -impulse, p );

  return impulse_len > MIN_ERROR_FOR_IMPULSE;
}

bool MyJoint3D::solveAxisPosition()
{
  Vector3 aA = worldAxisA();
  Vector3 aB = worldAxisB();

  ZgAssert( aA.isNormalized() );
  ZgAssert( aB.isNormalized() );

  if ( aA * aB < 0.0 )
    aB = -aB;

  Vector3 err = aA.crossProduct( aB );
  double err_len = err.length();
  if ( err_len < POSITION_ANGULAR_SLOP )
    return false;

  Vector3 dir = err / err_len;

  //double correction_angle = (err_len - POSITION_ANGULAR_SLOP) * POSITION_SOLVER_BETA;
  double correction_angle = err_len * POSITION_SOLVER_BETA;
  applyMax( correction_angle, MAX_POSITION_ANGULAR_CORRECTION );

  Vector3 correction = dir * correction_angle;

  double wA = 0.0;
  double wB = 0.0;

  if ( !objA->isStatic() )
    wA = dir * objA->inertia_tensor_world_inv.multiplyByVector3( dir );

  if ( !objB->isStatic() )
    wB = dir * objB->inertia_tensor_world_inv.multiplyByVector3( dir );

  double sum_w = wA + wB;
  if ( sum_w < PHYS_EPSILON )
    return false;

  applyOrientationCorrection( *objA,  correction * (wA / sum_w) );
  applyOrientationCorrection( *objB, -correction * (wB / sum_w) );

  return true;
}

void MyJoint3D::applyPositionImpulseAtWorldPoint(  // TODO: use RigidObject3D::applyPositionImpulseAtWorldPoint()
  RigidObject3D& obj,
  const Vector3& impulse,
  const Vector3& world_point
)
{
  if ( obj.isStatic() )
    return;

  Vector3 r = world_point - obj.center_of_mass_pos;

  obj.center_of_mass_pos += impulse * obj.inv_mass;

  Vector3 angular_correction =
    obj.inertia_tensor_world_inv.multiplyByVector3(
      r.crossProduct( impulse )
    );

  double len = angular_correction.length();
  if ( len > MAX_POSITION_ANGULAR_CORRECTION )
    angular_correction *= MAX_POSITION_ANGULAR_CORRECTION / len;

  applyOrientationCorrection( obj, angular_correction );
}

void MyJoint3D::applyOrientationCorrection( RigidObject3D& obj, const Vector3& small_angle ) // TODO: use RigidObject3D::applyOrientationCorrection
{
  if ( obj.isStatic() )
    return;

  double angle = small_angle.length();
  if ( angle < PHYS_EPSILON )
    return;

  Vector3 axis = small_angle / angle;
  double half = 0.5 * angle;
  double s = sin( half );

  Quaternion dq{ cos( half ), axis.x * s, axis.y * s, axis.z * s };
  
  obj.rotation_quaternion = dq.crossProduct( obj.rotation_quaternion );
  obj.rotation_quaternion.normalize();

  obj.updateWorldInertia();
}
#endif


Matrix MyJoint3D::computeAnchorEffectiveMass4(
  double invMassA,
  double invMassB,
  const Vector3& rA,
  const Vector3& rB,
  const Matrix& invIA,
  const Matrix& invIB
  )
{
  Matrix I( 3, 3 );
  I.makeIdentity();

  Matrix rAx = Matrix::makeSkewMatrixFromVector( rA );
  Matrix rBx = Matrix::makeSkewMatrixFromVector( rB );

  double coef = invMassA + invMassB;
  Matrix K = I * coef;

  K += (rAx * invIA) * rAx.transpose();
  K += (rBx * invIB) * rBx.transpose();

  K.addAt( 0, SOFTNESS );
  K.addAt( 4, SOFTNESS );
  K.addAt( 8, SOFTNESS );

  return K;
}
/*
Matrix MyJoint3D::computeAnchorEffectiveMass( const Vector3& rA, const Vector3& rB ) const
{
  Matrix I( 3, 3 );
  I.makeIdentity();

  Matrix rAx = Matrix::makeSkewMatrixFromVector( rA );
  Matrix rBx = Matrix::makeSkewMatrixFromVector( rB );

  Matrix partA = rAx * objA->inertia_tensor_world_inv * rAx.transpose();
  Matrix partB = rBx * objB->inertia_tensor_world_inv * rBx.transpose();

  double coef = objA->inv_mass + objB->inv_mass;
  Matrix K = I * coef;

  K += partA;
  K += partB;

  // Небольшая softness для устойчивости.
  K.addAt( 0, SOFTNESS );
  K.addAt( 4, SOFTNESS );
  K.addAt( 8, SOFTNESS );

  return K;
}
*/

// -------------------------------------------------------------------------------------------------
void MyJoint3D::draw( double forces_length, double axis_length, double torque_visual_coef ) const
{
  return;

  Vector3 p1 = objA->localPointToWorld( local_anchor_A );
  Vector3 p2 = objB->localPointToWorld( local_anchor_B );

  Vector3 p = (p1 + p2) / 2;

  Vector3 axis1 = objA->localDirToWorld( local_axis_A );
  Vector3 axis2 = objB->localDirToWorld( local_axis_B );

  Vector3 normal_to_both_axis = axis1.crossProduct( axis2 );

  gl::drawLine3( p1, p1 + axis1 * 2, makeColorLighter( objA->getColor() ) );
  gl::drawLine3( p2, p2 + axis2 * 2, makeColorLighter( objB->getColor() ) );
  gl::drawLine3( p, p + normal_to_both_axis * 10000, 0x4444dd );
}

