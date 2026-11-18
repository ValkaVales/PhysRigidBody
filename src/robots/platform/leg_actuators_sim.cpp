#include "leg_actuators_sim.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>


LegActuatorsSim::LegActuatorsSim( Setup const& setup, RobotDogConfig const& config, LegJointConfigs const& joints )
  : motor0 ( setup.motor0 )
  , motor1 ( setup.motor1 )
  , motor2 ( setup.motor2 )
{
  // The simplified PC plant receives the joint limits and the drive parameters while it is built.
  (void)config;
  (void)joints;
  ZgAssert( motor0 && motor1 && motor2 );
}

bool LegActuatorsSim::legacyInit()
{
  // The simulated motors are ready right after the plant is built.
  // Latch the build pose so the belt layer has a drive direction before the first command.
  dest_q.q0 = motor0->curPosRad();
  dest_q.q1 = motor1->curPosRad();
  dest_q.q2 = motor2->curPosRad();

  has_dest_q = true;
  return true;
}

void LegActuatorsSim::setBeltCoupled( bool on )
{
  if ( belt_coupled == on )
    return;

  belt_coupled = on;

  // Hand the joints back to the plain position servos without a jump in the command.
  if ( !belt_coupled )
  {
    // Back to a direct drive: each controller reads the curve off its own hinge speed again.
    motor1->clearDriveSpeed();
    motor2->clearDriveSpeed();
  }
}

void LegActuatorsSim::update( Real dt )
{
  if ( belt_coupled && has_dest_q )
    applyBeltDriveSpeeds();

  motor0->update( dt );
  motor1->update( dt );
  motor2->update( dt );
}

bool LegActuatorsSim::readJointAnglesRad( phys::JointAngles& q )
{
  q.q0 = motor0->curPosRad();
  q.q1 = motor1->curPosRad();
  q.q2 = motor2->curPosRad();
  return true;
}

bool LegActuatorsSim::setJointAnglesRad( phys::JointAngles const& q )
{
  dest_q     = q;
  has_dest_q = true;

  motor0->setDestPosRad( q.q0 );
  motor1->setDestPosRad( q.q1 );
  motor2->setDestPosRad( q.q2 );

  return true;
}

bool LegActuatorsSim::moveToJointAnglesSlowly( phys::JointAngles const& target_q, Real velocity_deg_s )
{
  setJointAnglesRad( target_q );
  return true;
}

bool LegActuatorsSim::readDriveTorquesNm( LegActuatorTorques& tau, u32 max_age_ms ) const
{
  (void)max_age_ms;

  // The plant's hinges are the JOINTS (q0, q1, q2 relative to the thigh); the drives sit behind the belt - see the top of the header.
  tau = LegTransmission::jointToActuatorTorques( static_cast<Real>( motor0->hinge().motorTorque() ),
                                                 static_cast<Real>( motor1->hinge().motorTorque() ),
                                                 static_cast<Real>( motor2->hinge().motorTorque() ) );
  return true;
}


// ------------------------------------------------------------------------------------------------- actuator space

LegActuatorAngles LegActuatorsSim::actuatorAnglesRad() const
{
  phys::JointAngles q;
  q.q0 = motor0->curPosRad();
  q.q1 = motor1->curPosRad();
  q.q2 = motor2->curPosRad();

  return LegTransmission::jointToActuatorRad( q );
}

LegActuatorAngles LegActuatorsSim::actuatorVelocitiesRad() const
{
  // The transmission is linear, so the same mapping applies to the rates:
  //   a0dot = q0dot,  a1dot = q1dot,  a2dot = q1dot + q2dot
  phys::JointAngles w;
  w.q0 = motor0->curVelocityRad();
  w.q1 = motor1->curVelocityRad();
  w.q2 = motor2->curVelocityRad();

  return LegTransmission::jointToActuatorRad( w );
}


// ------------------------------------------------------------------------------------------------- belt drive

void LegActuatorsSim::applyBeltDriveSpeeds()
{
  LegActuatorAngles const a  = actuatorAnglesRad();
  LegActuatorAngles const wa = actuatorVelocitiesRad();
  LegActuatorAngles const dest_a = LegTransmission::jointToActuatorRad( dest_q );

  // Each actuator reads its torque-speed curve at ITS OWN speed, projected onto the direction it is being driven.
  // For the hip that is the same as the hinge speed; for the belt-driven knee it is a2dot = q1dot + q2dot, roughly half of q2dot in a push.
  motor1->setDriveSpeedRad( wa.a1 * MotorJointController::driveDirection( dest_a.a1 - a.a1 ) );
  motor2->setDriveSpeedRad( wa.a2 * MotorJointController::driveDirection( dest_a.a2 - a.a2 ) );
}
