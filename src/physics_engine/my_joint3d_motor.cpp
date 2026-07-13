#include "my_joint3d.h"
#include "consts_phys.h"
#include "rigid_object3d.h"

#include <zygo/math/common/scalar.h>

// ERP-like coefficient for position motor.
// Fraction of angle error we try to remove per simulation step.
// Good values for DT=0.01: 0.03 .. 0.15
const double MOTOR_POSITION_ERP = 0.07;

const double MOTOR_SOFTNESS      = 0.0;


void MyJoint3D::setMotorVelocity( double target_velocity_rad, double max_torque )
{
  motor_mode = MOTOR_VELOCITY;

  motor_target_velocity = target_velocity_rad;
  motor_max_torque      = max_torque;
}

void MyJoint3D::setMotorPosition(
  double target_angle_rad,
  double max_torque,
  double max_velocity_rad
)
{
  motor_mode = MOTOR_POSITION;

  motor_target_angle  = target_angle_rad;
  motor_max_torque    = max_torque;
  motor_max_velocity  = fabs( max_velocity_rad );
}

void MyJoint3D::disableMotor()
{
  motor_mode = MOTOR_OFF;

  motor_target_velocity     = 0.0;
  motor_target_angle        = 0.0;
  motor_max_torque          = 0.0;
  motor_max_velocity        = 0.0;
  accumulated_motor_impulse = 0.0;
}

void MyJoint3D::prepareVelocitySolve()
{
  accumulated_motor_impulse       = 0.0;
  accumulated_lower_limit_impulse = 0.0;
  accumulated_upper_limit_impulse = 0.0;
}


bool MyJoint3D::solveMotorVelocityConstraint( double dt )
{
  if ( motor_mode == MOTOR_OFF )
    return false;

  Vector3 axis = worldAxisA();
  axis = Vector3::safeNormalized( axis );

  double Cdot = curAngleVelocity();

  double rhs = 0.0;

  if ( motor_mode == MOTOR_VELOCITY )
  {
    // Хотим: Cdot == motor_target_velocity
    rhs = motor_target_velocity - Cdot;
  } else
  if ( motor_mode == MOTOR_POSITION )
  {
    // Constraint:
    // C = currentAngle - targetAngle = 0
    double C = currentHingeAngle() - motor_target_angle;

    // Baumgarte/ERP: хотим убрать часть ошибки за один шаг.
    double bias = MOTOR_POSITION_ERP * C / dt;

    // bias имеет смысл target velocity, поэтому ограничиваем max velocity.
    toRange( bias, -motor_max_velocity, motor_max_velocity );

    // Хотим: Cdot + bias == 0
    rhs = -( Cdot + bias );
  }

  double K = hingeAngularMassInv() + MOTOR_SOFTNESS;
  if ( K < PHYS_EPSILON )
    return false;

  double lambda = rhs / K;

  // Ограничение по torque за один physics step:
  double max_impulse = motor_max_torque * dt;

  double old_impulse = accumulated_motor_impulse;
  double new_impulse = old_impulse + lambda;

  toRange( new_impulse, -max_impulse, max_impulse );

  accumulated_motor_impulse = new_impulse;
  lambda = new_impulse - old_impulse;

  Vector3 angular_impulse = axis * lambda;

  objA->applyAngularImpulse( -angular_impulse );
  objB->applyAngularImpulse(  angular_impulse );

  return false;//!! fabs( lambda ) > MIN_MOTOR_IMPULSE;
}

/*
void MyJoint3D::setMotorTorque( double torque )
{
  motor_enabled = true;
  motor_torque = torque;
}

void MyJoint3D::disableMotor()
{
  motor_enabled = false;
  motor_torque = 0.0;
}

void MyJoint3D::applyMotorTorque( double dt )
{
  if ( !motor_enabled )
    return;

  Vector3 axis = worldAxisA();
  axis = Vector3::safeNormalized( axis );

  Vector3 angImpulse = axis * ( motor_torque * dt );

  objA->applyAngularImpulse( -angImpulse );
  objB->applyAngularImpulse(  angImpulse );
}
*/

double MyJoint3D::hingeAngularMassInv() const
{
  Vector3 axis = worldAxisA();

  Vector3 IA = objA->inertia_tensor_world_inv.multiplyByVector3( axis );
  Vector3 IB = objB->inertia_tensor_world_inv.multiplyByVector3( axis );

  return axis * IA + axis * IB;
}
/*
double MyJoint3D::hingeEffectiveInertia() const
{
  double k = hingeAngularMassInv();
  if ( k < PHYS_EPSILON )
  return 0.0;
  return 1.0 / k;
}
*/