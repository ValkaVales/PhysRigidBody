#pragma once

#include <zygo/physics/joint/hinge_joint.h>

using namespace zygo;


class MotorJointController
{
public:
  enum Mode
  {
    MODE_IDLE,
    MODE_VELOCITY,
    MODE_POSITION,
    MODE_TORQUE
  };

private:
  phys::HingeJoint& joint;

  Mode mode = MODE_IDLE;

  phys::JointLimits limits;

  Real total_max_velocity;
  Real total_max_torque;

  Real dest_pos;
  Real dest_velocity;
  Real dest_torque;

  Real max_velocity;
  Real max_torque;

  // Speed the torque-speed curve is evaluated on, when a transmission layer supplies it.
  Real drive_speed;
  bool has_drive_speed;

public:
  MotorJointController( phys::HingeJoint& joint, phys::JointLimits limits, Real total_max_velocity, Real total_max_torque );

  Mode curMode() const { return mode; }

  void update( Real dt );

  inline Real curPosRad     () const { return joint.currentHingeAngle();  }
  inline Real curVelocityRad() const { return joint.curAngleVelocity();  }

  Real curPosDeg     () const;
  Real curVelocityDeg() const;
  
  Real destPosRad() const { return dest_pos; }
  Real destPosDeg() const { return RAD2DEG( dest_pos ); }

  Real destVelocityRad() const { return dest_velocity; }
  Real destVelocityDeg() const { return RAD2DEG( dest_velocity ); }

  Real destTorqueNm() const { return dest_torque; }

  Real maxVelocityRad() const { return max_velocity; }
  Real maxVelocityDeg() const { return RAD2DEG( max_velocity ); }

  Real maxTorqueNm() const { return max_torque; }

  Real totalMaxVelocityRad() const { return total_max_velocity; }
  Real totalMaxVelocityDeg() const { return RAD2DEG( total_max_velocity ); }
  Real totalMaxTorqueNm   () const { return total_max_torque; }

  phys::JointLimits const& jointLimits() const { return limits; }

  // Sign of the direction the servo is currently pushing.
  // Public because a transmission layer has to project the ACTUATOR speed onto the same direction - see setDriveSpeedRad().
  static Real driveDirection( Real error );

  // Torque the motor can actually produce at its current speed.
  //
  // Linear approximation of the datasheet torque-speed curve:
  //
  //     tau(w) = tau_stall * ( 1 - w / w_no_load )
  //
  // speed_along_drive is the speed PROJECTED ONTO THE DIRECTION THE MOTOR IS DRIVING.
  //   > 0  the motor runs together with the motion, back-EMF eats the torque;
  //   < 0  the motor is being back-driven (braking, landing) - there only the driver
  //        current limit applies, so the full stall torque stays available.
  //
  // The result is additionally clamped by the runtime max_torque.
  Real availableTorque( Real speed_along_drive ) const;

  // The speed availableTorque() is evaluated on for this hinge.
  Real driveSpeedRad() const;

  // A hinge is only its own actuator in a DIRECT drive.
  // When a transmission sits in between (the belt-driven knee, where the actuator turns at a2dot = q1dot + q2dot and not at q2dot),
  // the coupling layer supplies the real actuator speed here, already projected onto the drive direction. Sticky: set it every tick, or clear it.
  void setDriveSpeedRad( Real speed_along_drive );
  void clearDriveSpeed();

  // Inverse effective angular mass of this hinge.
  //
  // WARNING: this is the FREE-BODY value of the two adjacent links only - for the knee it is about 8800 1/(kg*m^2), i.e. an effective inertia of ~1e-4 kg*m^2.
  // The engine uses it as a Gauss-Seidel preconditioner and iterates ~100 times, accumulating impulse up to max_torque*dt, so the number never has to be right on its own.
  // Do NOT use it as a one-shot feed-forward gain: dW/K/dt then caps the achievable torque near 1 N*m, which is not even enough to hold the robot standing.
  Real angularMassInv() const { return joint.hingeAngularMassInv(); }

  void setIdle();
  void setDestPosDeg      ( Real pos );
  void setDestPosRad      ( Real pos );
  void setDestVelocityDeg ( Real velocity );
  void setDestVelocityRad ( Real velocity );

  // Raw JOINT torque, N*m, straight through to HingeJoint::setMotorTorque().
  // Open loop: nothing here clamps it and no servo runs, so the caller owns both the control law and the actuator limits.
  // Not used by the belt model - see the comment in leg_actuators_sim.h - but kept as the primitive an impedance controller would be built on.
  void setDestTorque      ( Real torque );

  void setMaxVelocityDeg ( Real max_velocity );
  void setMaxTorque      ( Real max_torque);
};

