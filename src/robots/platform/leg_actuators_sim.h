#pragma once

#include "motor_joint_controller.h"
#include <zygo/physics/phys_consts.h>
#include "../robot_dog_config.h"
#include "../leg_transmission.h"

using namespace zygo;


// PC implementation of the leg actuator backend: three simulated joint motor controllers created by the plant builder (see robot_dog_sim.*).
// The interface mirrors LegActuatorsGim exactly - see dog_platform.h.
//
// ----------------------------------------------------------------------------- belt drive
//
// The knee is BELT DRIVEN. Motor 2 sits on the body side next to motor 1 and turns the shin through a belt,
// so its output angle is the ABSOLUTE shin angle
//
//     a1 = q1        a2 = q1 + q2          (see LegTransmission)
//
// while the simulated plant has plain hinges: joint1 = q1 (hip) and joint2 = q2 (knee, RELATIVE to the thigh).
//
// Virtual work on a2 = q1 + q2 gives the torque mapping
//
//     tau_q1 = tau_a1 + tau_a2
//     tau_q2 = tau_a2
//
// The second line is the useful one: the knee actuator torque IS the knee joint torque, so
// limiting the joint at tau_stall already limits the actuator correctly, and the foot force
// the leg can produce comes out the same with or without the belt. The belt does not buy
// force. What it changes is SPEED:
//
//     a2dot = q1dot + q2dot
//
// and in a symmetric push q1dot and q2dot have opposite signs, so the actuator turns at about
// HALF the relative knee rate (1180 deg/s against 2292 in a 105 ms push). Half the speed means
// a very different point on the torque-speed curve - 6 N*m instead of 1.5 - and that is where
// the whole benefit of the belt lives.
//
// So the belt is modelled by feeding each MotorJointController the real ACTUATOR speed to
// evaluate its torque-speed curve on, and nothing else. The servo itself stays inside the
// physics engine, where it is a velocity constraint that iterates and is unconditionally
// stable - which an outer open-loop torque law is not, on links this light.
//
// Known approximation: tau_q1 is still capped at one actuator's torque, while the belt would
// let the hip hinge carry tau_a1 + tau_a2. That corner only matters when the hip joint torque
// is large, i.e. when the foot is far from under the hip axis; in a vertical push tau_q1 ~ 0.
// The velocity limit likewise still applies to q2dot rather than a2dot. Both err on the strict
// side, so the sim never promises more than the hardware.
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

  // Evaluate the torque-speed curve on the actuator speeds instead of the hinge speeds.
  // Turn it off to see the leg as a plain direct drive for an A/B run.
  // PC-only API: do not call it from code shared with the stm32 build.
  bool belt_coupled = true;

  // Last commanded joint angles - the belt layer needs them to know which way each
  // actuator is being driven.
  phys::JointAngles dest_q;
  bool has_dest_q = false;

  // Gravity feed-forward handed down by RobotDog_Leg - stored, not applied (see setTorqueFeedForwardNm()).
  LegActuatorTorques torque_ff;

public:
  // Same signature as LegActuatorsGim (see dog_platform.h). The joint limits are not needed here:
  // the plant builder has already put them on the hinges (LegSimPlant::createJointsAndMotors()).
  LegActuatorsSim( Setup const& setup, RobotDogConfig const& config, LegJointConfigs const& joints );

  bool isEnabled() const { return true; }
  void disarm() {}

  bool legacyInit();      // latches the pose the plant was built in
  void update( Real dt ); // steps the joint motor simulation

  // Current joint angles (model frame of LegKinematics).
  // In the sim the "encoders" are always fresh, so this never fails.
  bool readJointAnglesRad( phys::JointAngles& q );

  // Command all three joints at once.
  bool setJointAnglesRad( phys::JointAngles const& q );
  bool moveToJointAnglesSlowly( phys::JointAngles const& target_q, Real velocity_deg_s );

  // Same interface as LegActuatorsGim. Stored only: the sim servo is a velocity constraint inside the physics engine
  // with no position-loop stiffness to sag through, so there is nothing for the feed-forward to correct.
  // On the robot the feed-forward removes the sag; here there never was any - both end up at the commanded pose.
  void setTorqueFeedForwardNm( LegActuatorTorques const& tau ) { torque_ff = tau; }
  LegActuatorTorques const& torqueFeedForwardNm() const { return torque_ff; }

  // The pose last commanded; false until anything has been commanded.
  bool lastCommandedJointAnglesRad( phys::JointAngles& q ) const { q = dest_q; return has_dest_q; }

  // What the motors push with now, N*m at the output, in the actuator frame: the torques the engine's hinge motors applied
  // (HingeJoint::motorTorque()), mapped through the belt the same way the gravity feed-forward is (LegTransmission).
  // Same interface as LegActuatorsGim, where it is Iq * Kt; the leg calibration learns the sign of every drive itself.
  // Always fresh in the sim, so max_age_ms is not needed.
  bool readDriveTorquesNm( LegActuatorTorques& tau, u32 max_age_ms ) const;

  // The sim motors converge on their own in update(); nothing to wait for.
  bool waitForTargetAngles() { return true; }

  //
  Motor& abduction () { return *motor0; }
  Motor& hip       () { return *motor1; }
  Motor& knee      () { return *motor2; }

  Motor const& abduction () const { return *motor0; }
  Motor const& hip       () const { return *motor1; }
  Motor const& knee      () const { return *motor2; }

  void setBeltCoupled( bool on );
  bool isBeltCoupled() const { return belt_coupled; }

  // Current actuator-space state, handy for logging and for checking the simulated leg against the GIM6010 datasheet numbers.
  LegActuatorAngles actuatorAnglesRad    () const;
  LegActuatorAngles actuatorVelocitiesRad() const;

private:
  // Hands the hip and knee controllers the speed their torque-speed curve must be read at.
  void applyBeltDriveSpeeds();
};
