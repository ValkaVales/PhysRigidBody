#include "leg_actuators_sim.h"
#include <zygo/core/assert.h>


LegActuatorsSim::LegActuatorsSim( Setup const& setup, RobotDogConfig const& config )
  : motor0 ( setup.motor0 )
  , motor1 ( setup.motor1 )
  , motor2 ( setup.motor2 )
{
  (void)config; // the simplified PC plant receives limits and drive parameters while it is built
  ZgAssert( motor0 && motor1 && motor2 );
}

void LegActuatorsSim::init()
{
  // The simulated motors are ready right after the plant is built.
}

void LegActuatorsSim::update( Real dt )
{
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

void LegActuatorsSim::setJointAnglesRad( phys::JointAngles const& q )
{
  motor0->setDestPosRad( q.q0 );
  motor1->setDestPosRad( q.q1 );
  motor2->setDestPosRad( q.q2 );
}
