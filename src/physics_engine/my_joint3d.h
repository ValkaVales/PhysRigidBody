#pragma once

#include <zygo/math/vector/vec3.h>
#include <zygo/math/matrix/matrix.h>
#include "structs.h"

using namespace zygo;


class RigidObject3D;

#define USE_VELOCITY_SOLVER
#define USE_POSITION_SOLVER
#define DEBUG_CONSERVATION_CHECKS // проверка сохранения L в anchor/axis (только debug)


class MyJoint3D
{
private:
  enum MotorMode
  {
    MOTOR_OFF,
    MOTOR_VELOCITY,
    MOTOR_POSITION
  };

private:
  RigidObject3D* objA = nullptr;
  RigidObject3D* objB = nullptr;

  // Точка шарнира в локальных координатах каждого тела
  Vector3 local_anchor_A;
  Vector3 local_anchor_B;

  // Ось шарнира в локальных координатах каждого тела
  Vector3 local_axis_A;
  Vector3 local_axis_B;

  // hinge angle limits
  bool limit_enabled = false;
  JointLimits limits;

  double accumulated_lower_limit_impulse = 0.0;
  double accumulated_upper_limit_impulse = 0.0;

  // reference vectors for angle measurement, in local coordinates
  Vector3 local_ref_A;
  Vector3 local_ref_B;

  // motor
  MotorMode motor_mode = MOTOR_OFF;

  double motor_target_velocity = 0.0; // rad/s
  double motor_target_angle    = 0.0; // rad

  double motor_max_torque      = 0.0; // N*m, условно
  double motor_max_velocity    = 0.0; // rad/s

  double accumulated_motor_impulse = 0.0;

public:
  MyJoint3D() = default;

  MyJoint3D(
    RigidObject3D* a,
    RigidObject3D* b,
    Vector3 anchor,
    Vector3 axis_world
  );

  void enableAngleLimit( JointLimits limits );

  double currentHingeAngle() const;
  double curAngleVelocity() const;
  //double lastConstraintTorque() const { return last_constraint_torque; }

  Vector3 worldAnchorA() const;
  Vector3 worldAnchorB() const;

  Vector3 worldAxisA() const;
  Vector3 worldAxisB() const;

  // motor
  //void setMotorTorque( double torque );
  //void disableMotor();
  //void applyMotorTorque( double dt );

  void setMotorVelocity( double target_velocity_rad, double max_torque );
  void setMotorPosition( double target_angle_rad, double max_torque, double max_velocity_rad );
  void disableMotor();

  void prepareVelocitySolve();

  double hingeAngularMassInv() const;
  //double hingeEffectiveInertia() const;

  //
#ifdef USE_VELOCITY_SOLVER
  bool solveVelocityConstraint( double dt ); // returns true, if still has error
#endif

#ifdef USE_POSITION_SOLVER
  bool solvePositionConstraint();
#endif

  void draw( double forces_length, double axis_length, double torque_visual_coef ) const;

private:
#ifdef USE_VELOCITY_SOLVER
#ifdef DEBUG_CONSERVATION_CHECKS
  Vector3 calcTotalL() const;
#endif

  bool solveAxisVelocity  ( double dt ); // returns true, if still has error
  bool solveAnchorVelocity( double dt ); // returns true, if still has error
#endif

#ifdef USE_POSITION_SOLVER
  bool solveAnchorPosition(); // returns true, if still has error
  bool solveAxisPosition  (); // returns true, if still has error

  static void applyPositionImpulseAtWorldPoint(
    RigidObject3D& obj,
    const Vector3& impulse,
    const Vector3& world_point
  );

  static void applyOrientationCorrection( RigidObject3D& obj, const Vector3& smallAngle );
#endif

  bool solveMotorVelocityConstraint( double dt );

  //Matrix computeAnchorEffectiveMass( const Vector3& rA, const Vector3& rB ) const;

  Matrix computeAnchorEffectiveMass4(
    double invMassA,
    double invMassB,
    const Vector3& rA,
    const Vector3& rB,
    const Matrix& invIA,
    const Matrix& invIB
  );

  // hinge angle limits
  Vector3 worldRefA() const;
  Vector3 worldRefB() const;

  bool solveAngleLimitVelocity( double dt );

  static double calcSignedAngleAroundAxis(
    Vector3 const& a,
    Vector3 const& b,
    Vector3 const& axis_unit
  );
};

