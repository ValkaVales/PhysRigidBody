#include "my_joint3d.h"
#include "consts_phys.h"
#include "rigid_object3d.h"
#include <common/common_funcs.h>
#include <math/common/base.h>


const double ANGLE_LIMIT_BETA             = 0.1;
const double ANGLE_LIMIT_SLOP             = DEG2RAD( 0.5 );
//const double MAX_ANGLE_LIMIT_BIAS         = 0.5;     // rad/s
const double ANGLE_LIMIT_SOFTNESS         = 1e-8;
const double MAX_ANGLE_LIMIT_IMPULSE      = 20.0;
//const double ANGLE_LIMIT_WARMSTART_SCALE  = 0.1;


void MyJoint3D::enableAngleLimit( JointLimits limits )
{
  this->limits = limits;
  limit_enabled = true;
}

Vector3 MyJoint3D::worldRefA() const
{
  return Vector3::safeNormalized( objA->localDirToWorld( local_ref_A ) );
}

Vector3 MyJoint3D::worldRefB() const
{
  return Vector3::safeNormalized( objB->localDirToWorld( local_ref_B ) );
}

double MyJoint3D::calcSignedAngleAroundAxis(
  Vector3 const& a,
  Vector3 const& b,
  Vector3 const& axis_unit
)
{
  Vector3 aa = a - axis_unit * ( a * axis_unit );
  Vector3 bb = b - axis_unit * ( b * axis_unit );

  double la2 = aa.lengthSqr();
  double lb2 = bb.lengthSqr();
  if ( la2 < PHYS_EPSILON || lb2 < PHYS_EPSILON )
    return 0.0;

  aa = Vector3::safeNormalized( aa );
  bb = Vector3::safeNormalized( bb );

  double c = aa * bb;
  c = max2( -1.0, min2( 1.0, c ) );

  double angle = acos( c );
  double s = axis_unit * aa.crossProduct( bb );

  if ( s < 0.0 )
    angle = -angle;

  return angle;
}

double MyJoint3D::currentHingeAngle() const
{
  Vector3 axis = worldAxisA();

  Vector3 refA = worldRefA();
  Vector3 refB = worldRefB();

  return calcSignedAngleAroundAxis( refA, refB, axis );
}

double MyJoint3D::curAngleVelocity() const
{
  Vector3 axis = worldAxisA();
  Vector3 wRel = objB->angular_speed - objA->angular_speed;
  return wRel * axis;
}

bool MyJoint3D::solveAngleLimitVelocity( double dt )
{
  if ( !limit_enabled )
    return false;

  Vector3 axis = worldAxisA();
  axis = Vector3::safeNormalized( axis );

  double angle = currentHingeAngle();

  // Будем решать неравенство C >= 0
  // lower limit: angle >= min_angle  -> C = angle - min_angle
  // upper limit: angle <= max_angle  -> C = max_angle - angle
  double C = 0.0;

  // Jacobian по угловым скоростям:
  // Cdot = JwA·wA + JwB·wB
  Vector3 JwA, JwB;

  double* accumulated = nullptr;

  if ( angle < limits.min_angle_rad - ANGLE_LIMIT_SLOP  )
  {
    // lower: angle >= min
    // C = angle - min >= 0
    C = angle - limits.min_angle_rad;   // < 0 при нарушении

    // angleDot = -(wRel·axis) = -(wA-wB)·axis
    //  => Cdot = angleDot
    //  => JwA = -axis, JwB = +axis
    JwA = -axis;
    JwB =  axis;

    accumulated = &accumulated_lower_limit_impulse;

    // Верхний лимит сейчас точно не активен.
    accumulated_upper_limit_impulse = 0.0;
  } else
  if ( angle > limits.max_angle_rad + ANGLE_LIMIT_SLOP  )
  {
    // upper: angle <= max
    // C = max - angle >= 0
    C = limits.max_angle_rad - angle;   // < 0 при нарушении

    // C = max - angle
    // => Cdot = -angleDot = +(wA-wB)·axis
    // => JwA = +axis, JwB = -axis
    JwA =  axis;
    JwB = -axis;

    accumulated = &accumulated_upper_limit_impulse;

    // Нижний лимит сейчас точно не активен.
    accumulated_lower_limit_impulse = 0.0;
  } else
  {
    // Внутри разрешённого диапазона — оба one-sided constraint-а неактивны.
    accumulated_lower_limit_impulse = 0.0;
    accumulated_upper_limit_impulse = 0.0;

    return false;
  }

  Vector3 wA = objA->angular_speed;
  Vector3 wB = objB->angular_speed;

  double Cdot = JwA * wA + JwB * wB;

  // bias должен толкать к C -> 0
  double bias = ANGLE_LIMIT_BETA * C / dt;

  Vector3 IAJwA = objA->inertia_tensor_world_inv.multiplyByVector3( JwA );
  Vector3 IBJwB = objB->inertia_tensor_world_inv.multiplyByVector3( JwB );

  double K = JwA * IAJwA + JwB * IBJwB + ANGLE_LIMIT_SOFTNESS;
  if ( std::abs( K ) < PHYS_EPSILON )
    return false;

  double lambda = -(Cdot + bias) / K;

  double old_accumulated = *accumulated;
  double new_accumulated = old_accumulated + lambda;
  toRange( new_accumulated, 0.0, MAX_ANGLE_LIMIT_IMPULSE );
  *accumulated = new_accumulated;

  lambda = new_accumulated - old_accumulated;

  //if ( fabs( lambda ) < MIN_ERROR_FOR_ANGULAR_IMPULSE )
  //  return false;

  Vector3 impulseA = JwA * lambda;
  Vector3 impulseB = JwB * lambda;

  objA->applyAngularImpulse( impulseA );
  objB->applyAngularImpulse( impulseB );

  return lambda > MIN_ERROR_FOR_ANGULAR_IMPULSE;
}

