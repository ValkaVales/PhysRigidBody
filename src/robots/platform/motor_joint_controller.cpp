#include "motor_joint_controller.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>
#include <zygo/physics/phys_consts.h>
#include <cmath>


// gains
const Real POS_KP = 10.0;   // [1/s]

const Real VEL_RESPONSE = 0.9;  // 0..1 : how much of the velocity error we remove in one step

// How close to a hinge limit counts as "resting on it".
const Real LIMIT_EPSILON = 1e-4;


// Which way the servo is currently pushing.
// Decides whether the motor runs WITH the motion (torque droops) or AGAINST it (full torque).
Real MotorJointController::driveDirection( Real error )
{
  if ( error >  BIG_EPSILON ) return  REAL_ONE;
  if ( error < -BIG_EPSILON ) return -REAL_ONE;
  return REAL_ZERO;
}


MotorJointController::MotorJointController(
    phys::HingeJoint& joint
  , phys::JointLimits limits
  , Real max_velocity_deg_s
  , Real no_load_speed_deg_s
  , Real max_torque_nm
  , Real stall_torque_nm
)
  : joint   ( joint )
  , limits  ( limits )

  , command_max_velocity ( DEG2RAD( max_velocity_deg_s ) )
  , no_load_speed        ( DEG2RAD( no_load_speed_deg_s ) )

  , total_max_torque ( max_torque_nm )
  , stall_torque     ( stall_torque_nm )

  , dest_pos      ( 0.0 )
  , dest_velocity ( 0.0 )
  , dest_torque   ( 0.0 )

  , max_velocity  ( DEG2RAD( max_velocity_deg_s ) )
  , max_torque    ( max_torque_nm )

  , drive_speed     ( 0.0 )
  , has_drive_speed ( false )
{
  ZgAssert( this->command_max_velocity > BIG_EPSILON );

  // At the no-load speed the available torque is zero, so a command ceiling sitting on it
  // is a command the joint can never reach.
  ZgAssert( this->no_load_speed > this->command_max_velocity );

  ZgAssert( this->stall_torque >= this->total_max_torque );
}

Real MotorJointController::cornerSpeedRad() const
{
  if ( stall_torque <= BIG_EPSILON )
    return REAL_ZERO;

  return no_load_speed * (REAL_ONE - total_max_torque / stall_torque);
}

Real MotorJointController::curPosDeg() const
{
  return RAD2DEG( curPosRad() );
}
Real MotorJointController::curVelocityDeg() const
{
  return RAD2DEG( curVelocityRad() );
}


// ------------------------------------------------------------------------------------------------- torque-speed curve

Real MotorJointController::availableTorque( Real speed_along_drive ) const
{
  // Voltage-limited branch: back-EMF grows with speed and eats the headroom.
  Real torque = stall_torque;

  if ( no_load_speed > BIG_EPSILON )
    torque *= REAL_ONE - speed_along_drive / no_load_speed;

  // Current-limited branch: below the corner speed the line is above the driver limit, so the limit is what binds.
  // The same clamp covers a negative speed_along_drive - the motor being back-driven (braking, landing), where the line would promise more than stall.
  toRange( torque, REAL_ZERO, max_torque );

  return torque;
}

Real MotorJointController::driveSpeedRad() const
{
  if ( has_drive_speed )
    return drive_speed;

  // Direct drive fallback: the hinge IS the actuator, so project the hinge speed onto whatever this controller is currently driving toward.
  Real error = REAL_ZERO;

  if ( mode == MODE_POSITION )
    error = dest_pos - curPosRad();
  else
  if ( mode == MODE_VELOCITY )
    error = dest_velocity - curVelocityRad();

  return curVelocityRad() * driveDirection( error );
}

void MotorJointController::setDriveSpeedRad( Real speed_along_drive )
{
  drive_speed     = speed_along_drive;
  has_drive_speed = true;
}

void MotorJointController::clearDriveSpeed()
{
  drive_speed     = REAL_ZERO;
  has_drive_speed = false;
}


// ------------------------------------------------------------------------------------------------- commands

void MotorJointController::setIdle()
{
  mode = MODE_IDLE;
}

void MotorJointController::setDestPosDeg( Real pos )
{
  setDestPosRad( DEG2RAD( pos ) );
}

void MotorJointController::setDestPosRad( Real pos )
{
  mode = MODE_POSITION;
  dest_pos = pos;
  toRange( dest_pos, limits.min_angle_rad, limits.max_angle_rad );
}

void MotorJointController::setDestVelocityDeg( Real velocity )
{
  setDestVelocityRad( DEG2RAD( velocity ) );
}

void MotorJointController::setDestVelocityRad( Real velocity )
{
  mode = MODE_VELOCITY;
  dest_velocity = velocity;
  toRange( dest_velocity, -max_velocity, max_velocity );
}

void MotorJointController::setDestTorque( Real torque )
{
  mode = MODE_TORQUE;
  dest_torque = torque;
}

void MotorJointController::setMaxVelocityDeg( Real max_velocity )
{
  this->max_velocity = DEG2RAD( max_velocity );
  toRange( this->max_velocity, 0.0, command_max_velocity );

  if ( mode == MODE_VELOCITY )
    toRange( dest_velocity, -this->max_velocity, this->max_velocity );
}

void MotorJointController::setMaxTorque( Real max_torque )
{
  this->max_torque = max_torque;
  toRange( this->max_torque, 0.0, total_max_torque );
}


// ------------------------------------------------------------------------------------------------- update

void MotorJointController::update( Real dt )
{
  (void)dt;

  switch ( mode )
  {
  case MODE_IDLE:
    joint.disableMotor();
    break;

  case MODE_VELOCITY:
    joint.setMotorVelocity( dest_velocity, availableTorque( driveSpeedRad() ) );
    break;

  case MODE_POSITION:
    // The engine solves the servo as a velocity constraint and accumulates impulse over its Gauss-Seidel iterations up to max_torque*dt,
    // so it reaches the torque cap whatever the effective inertia is. availableTorque() is what turns that cap into the real motor curve.
    joint.setMotorPosition( dest_pos, availableTorque( driveSpeedRad() ), max_velocity );
    break;

  case MODE_TORQUE:
    {
      // Open loop, no max_velocity clamp: availableTorque() is not applied here either, because the caller owns the whole control law in this mode.
      Real const pos = curPosRad();

      Real torque = dest_torque;

      // Do not keep pushing into a hinge limit the joint is already resting on.
      if ( pos <= limits.min_angle_rad + LIMIT_EPSILON && torque < REAL_ZERO )
        torque = REAL_ZERO;

      if ( pos >= limits.max_angle_rad - LIMIT_EPSILON && torque > REAL_ZERO )
        torque = REAL_ZERO;

      if ( std::fabs( torque ) < BIG_EPSILON )
        joint.disableMotor();
      else
        joint.setMotorTorque( torque );
    }
    break;
  }
}

