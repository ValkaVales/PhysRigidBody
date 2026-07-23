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
    MODE_POSITION
  };

private:
  phys::HingeJoint& joint;

  Mode mode = MODE_IDLE;

  phys::JointLimits limits;

  Real total_max_velocity;
  Real total_max_torque;

  Real dest_pos;
  Real dest_velocity;

  Real max_velocity;
  Real max_torque;

  //Real cur_torque;

public:
  MotorJointController( phys::HingeJoint& joint, phys::JointLimits limits, Real total_max_velocity, Real total_max_torque );

  Mode curMode() const { return mode; }

  void update( Real dt );

  inline Real curPosRad     () const { return joint.currentHingeAngle();  }
  inline Real curVelocityRad() const { return joint.curAngleVelocity();  }

  Real curPosDeg     () const;
  Real curVelocityDeg() const;
  
  //Real curTorqueRad  () const { return cur_torque; }

  Real destPosRad() const { return dest_pos; }
  Real destPosDeg() const { return RAD2DEG( dest_pos ); }

  Real destVelocityRad() const { return dest_velocity; }
  Real destVelocityDeg() const { return RAD2DEG( dest_velocity ); }

  Real maxVelocityRad() const { return max_velocity; }
  Real maxVelocityDeg() const { return RAD2DEG( max_velocity ); }

  Real maxTorqueNm() const { return max_torque; }

  void setIdle();
  void setDestPosDeg      ( Real pos );
  void setDestPosRad      ( Real pos );
  void setDestVelocityDeg ( Real velocity );
  void setDestVelocityRad ( Real velocity );

  void setMaxVelocityDeg ( Real max_velocity );
  void setMaxTorque      ( Real max_torque);
};

