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

  // Two DIFFERENT speeds, deliberately.
  //   command_max_velocity - the fastest this controller may be ASKED to run (the ceiling
  //                          for setMaxVelocityDeg and the value handed to the servo);
  //   no_load_speed        - where the torque-speed curve reaches zero torque.
  // They used to be one field, so a command at the ceiling arrived with exactly zero
  // torque available and the joint could never get there.
  Real command_max_velocity;
  Real no_load_speed;

  // Two DIFFERENT torques, likewise.
  //   total_max_torque - the driver current limit: the flat top of the curve;
  //   stall_torque     - the voltage-limited line extrapolated down to zero speed.
  Real total_max_torque;
  Real stall_torque;

  Real dest_pos;
  Real dest_velocity;
  Real dest_torque;

  Real max_velocity;
  Real max_torque;

  // Speed the torque-speed curve is evaluated on, when a transmission layer supplies it.
  Real drive_speed;
  bool has_drive_speed;

public:
  MotorJointController(
      phys::HingeJoint& joint
    , phys::JointLimits limits
    , Real max_velocity_deg_s   // command ceiling
    , Real no_load_speed_deg_s  // curve: zero torque here
    , Real max_torque_nm        // curve: current-limited flat top
    , Real stall_torque_nm      // curve: voltage-limited line extrapolated to zero speed
    );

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

  Real commandMaxVelocityRad() const { return command_max_velocity; }
  Real commandMaxVelocityDeg() const { return RAD2DEG( command_max_velocity ); }
  Real totalMaxTorqueNm     () const { return total_max_torque; }

  Real noLoadSpeedRad() const { return no_load_speed; }
  Real noLoadSpeedDeg() const { return RAD2DEG( no_load_speed ); }
  Real stallTorqueNm  () const { return stall_torque; }

  phys::JointLimits const& jointLimits() const { return limits; }

  // The hinge this controller drives. Exposed for HingeJoint::motorTorque(): a locomotion reward has to penalize torque,
  // and torque is the one quantity this class computes but never reports.
  phys::HingeJoint const& hinge() const { return joint; }

  // Sign of the direction the servo is currently pushing.
  // Public because a transmission layer has to project the ACTUATOR speed onto the same direction - see setDriveSpeedRad().
  static Real driveDirection( Real error );

  // Torque the motor can actually produce at its current speed.
  //
  // Two-branch approximation of the datasheet torque-speed curve:
  //
  //     tau(w) = min( tau_current_limit, tau_stall * ( 1 - w / w_no_load ) )
  //
  // The flat branch is the driver current limit, the sloped one is back-EMF eating the
  // voltage headroom. Set stall_torque == total_max_torque to get the old pure-linear model.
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

