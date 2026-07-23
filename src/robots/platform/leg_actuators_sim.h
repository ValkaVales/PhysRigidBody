#pragma once

#include "motor_joint_controller.h"
#include <zygo/physics/phys_consts.h>
#include "../robot_dog_config.h"

using namespace zygo;


// PC implementation of the leg actuator backend: three simulated joint motor controllers created by the plant builder (see robot_dog_sim.*).
// The interface mirrors LegActuatorsGim exactly - see dog_platform.h.
class LegActuatorsSim
{
public:
  struct Setup
  {
    MotorJointController* motor0 = nullptr; // abduction
    MotorJointController* motor1 = nullptr; // hip
    MotorJointController* motor2 = nullptr; // knee
  };

  using Motor = MotorJointController;

private:
  MotorJointController* motor0; // abduction
  MotorJointController* motor1; // hip
  MotorJointController* motor2; // knee

public:
  explicit LegActuatorsSim( Setup const& setup, RobotDogConfig const& config );

  bool isEnabled() const { return true; }

  void init();            // nothing to do in the sim
  void update( Real dt ); // steps the joint motor simulation

  // Current joint angles (model frame of LegKinematics).
  // In the sim the "encoders" are always fresh, so this never fails.
  bool readJointAnglesRad( phys::JointAngles& q );

  // Command all three joints at once.
  void setJointAnglesRad( phys::JointAngles const& q );

  // The sim motors converge on their own in update(); nothing to wait for.
  bool waitForTargetAngles() { return true; }

  Motor& abduction () { return *motor0; }
  Motor& hip       () { return *motor1; }
  Motor& knee      () { return *motor2; }
};
