#include "motor_joint_controller.h"
#include "../physics_engine/consts.h"
#include "../physics_engine/consts_phys.h"

#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>


// gains
const double POS_KP = 10.0;   // [1/s]
//const double VEL_KP = 0.1;   // [torque / (rad/s)]

const double VEL_RESPONSE = 0.9;  // 0..1 : какую долю ошибки скорости хотим убрать за этот шаг


MotorJointController::MotorJointController( MyJoint3D& joint, JointLimits limits, double total_max_velocity, double total_max_torque )
  : joint   ( joint )
  , limits  ( limits )

  , total_max_velocity  ( DEG2RAD( total_max_velocity ) )
  , total_max_torque    ( total_max_torque )

  , dest_pos      ( 0.0 )
  , dest_velocity ( 0.0 )

  , max_velocity  ( DEG2RAD( total_max_velocity ) )
  , max_torque    ( total_max_torque )

  //, cur_torque ( 0.0 )
{
  ZgAssert( this->total_max_velocity > BIG_EPSILON );
}

double MotorJointController::curPosDeg() const
{
  return RAD2DEG( curPosRad() );
}
double MotorJointController::curVelocityDeg() const
{
  return RAD2DEG( curVelocityRad() );
}

void MotorJointController::setIdle()
{
  mode = MODE_IDLE;
}

void MotorJointController::setDestPosDeg( double pos )
{
  setDestPosRad( DEG2RAD( pos ) );
}

void MotorJointController::setDestPosRad( double pos )
{
  mode = MODE_POSITION;
  dest_pos = pos;
  toRange( dest_pos, limits.min_angle_rad, limits.max_angle_rad );
}

void MotorJointController::setDestVelocityDeg( double velocity )
{
  setDestVelocityRad( DEG2RAD( velocity ) );
}

void MotorJointController::setDestVelocityRad( double velocity )
{
  mode = MODE_VELOCITY;
  dest_velocity = velocity;
  toRange( dest_velocity, -max_velocity, max_velocity );
}

void MotorJointController::setMaxVelocityDeg( double max_velocity )
{
  this->max_velocity = DEG2RAD( max_velocity );
  toRange( this->max_velocity, 0.0, total_max_velocity );

  if ( mode == MODE_VELOCITY )
    toRange( dest_velocity, -this->max_velocity, this->max_velocity );
}

void MotorJointController::setMaxTorque( double max_torque )
{
  this->max_torque = max_torque;
  toRange( this->max_torque, 0.0, total_max_torque );
}

void MotorJointController::update( double dt )
{
  //cur_torque = 0.0;
  switch ( mode )
  {
  case MODE_IDLE:
    joint.disableMotor();
    break;
  case MODE_VELOCITY:
    joint.setMotorVelocity( dest_velocity, max_torque );
    break;
  case MODE_POSITION:
    joint.setMotorPosition( dest_pos, max_torque, max_velocity );
    break;
  }

/*
  if ( mode == MODE_IDLE )
  {
    joint.disableMotor();
    cur_torque = 0.0;
    return;
  }

  double cur_pos = curPosRad();
  double cur_vel = curVelocityRad();

  cur_torque = 0.0;
  double target_vel = 0.0;

  if ( mode == MODE_VELOCITY )
  {
    target_vel = dest_velocity;
  } else
  if ( mode == MODE_POSITION )
  {
    double pos_error = dest_pos - cur_pos;

    target_vel = POS_KP * pos_error;
    toRange( target_vel, -max_velocity, max_velocity );
  }

  double vel_error = target_vel - cur_vel;
  
  double K = joint.hingeAngularMassInv();
  if ( K > PHYS_EPSILON )
  {
    // 0..1 : какую долю ошибки скорости хотим убрать за этот шаг
    double velGain = VEL_RESPONSE;

    double deltaW_desired = velGain * vel_error;
    double impulse = deltaW_desired / K;
    cur_torque = impulse / dt;
  }

  toRange( cur_torque, -max_torque, max_torque );

  // Можно добавить защиту, чтобы не толкать наружу, если уже упёрлись в предел.
  if ( cur_pos <= limits.min_angle_rad + 1e-4 && cur_torque < 0.0 )
    cur_torque = 0.0;

  if ( cur_pos >= limits.max_angle_rad - 1e-4 && cur_torque > 0.0 )
    cur_torque = 0.0;

  if ( fabs( cur_torque ) < BIG_EPSILON )
    joint.disableMotor();
  else
    joint.setMotorTorque( cur_torque );
*/
}

