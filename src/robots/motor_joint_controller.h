#pragma once

#include "../physics_engine/my_joint3d.h"


class MotorJointController
{
public:
  enum Mode
  {
    MODE_IDLE,
    MODE_VELOCITY,
    MODE_POSITION
  };

private:
  MyJoint3D& joint;

  Mode mode = MODE_IDLE;

  JointLimits limits;

  double total_max_velocity;
  double total_max_torque;

  double dest_pos;
  double dest_velocity;

  double max_velocity;
  double max_torque;

  //double cur_torque;

public:
  MotorJointController( MyJoint3D& joint, JointLimits limits, double total_max_velocity, double total_max_torque );

  Mode curMode() const { return mode; }

  void update( double dt );

  inline double curPosRad     () const { return joint.currentHingeAngle();  }
  inline double curVelocityRad() const { return joint.curAngleVelocity();  }

  double curPosDeg     () const;
  double curVelocityDeg() const;
  
  //double curTorqueRad  () const { return cur_torque; }

  double destPosDeg      () const { return dest_pos; }
  double destVelocityDeg () const { return dest_velocity; }

  double maxVelocityDeg  () const { return max_velocity; }
  double maxTorqueDeg    () const { return max_torque; }

  void setIdle();
  void setDestPosDeg      ( double pos );
  void setDestPosRad      ( double pos );
  void setDestVelocityDeg ( double velocity );
  void setDestVelocityRad ( double velocity );

  void setMaxVelocityDeg ( double max_velocity );
  void setMaxTorque      ( double max_torque);
};

