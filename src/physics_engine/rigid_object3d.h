#pragma once

#include "shapes/shape_base.h"
#include <zygo/math/matrix/matrix.h>
#include <zygo/math/quaternion/quaternion.h>
#include <memory>
#include <vector>

using namespace zygo;


class RigidObject3D
{
  friend class MyJoint3D;

private:
  bool initialized;

  Vector3 center_of_mass_pos;
  Quaternion rotation_quaternion;

  Vector3 speed;
  Vector3 angular_speed;    // world-space angular velocity
  //Vector3 angular_momentum; // world-space angular momentum

  //Vector3 force_accum;
  //Vector3 torque_accum;

  double total_mass;
  double inv_mass;

  std::vector<std::unique_ptr<ShapeBase>> shapes;

  uint color;

  // Тензоры
  Matrix inertia_tensor_local;
  Matrix inertia_tensor_local_inv;
  Matrix inertia_tensor_world;
  Matrix inertia_tensor_world_inv;

public:
  RigidObject3D( uint color );

  RigidObject3D( RigidObject3D const & ) = delete;
  RigidObject3D& operator=( RigidObject3D const & ) = delete;

  void clearGeometry();
  void rebuildPhysicalParameters(); // should be called only once, after all objects have been created

  void normalizeQuaternion();
  void updateWorldInertia();

  inline bool isStatic() const { return inv_mass == 0.0; }

  // Гравитация/внешние силы: добавляет ускорение к линейной скорости.
  void applyGravity( Vector3 const & gravity, double dt );

  // Обратная эффективная масса J·M⁻¹·Jᵀ вдоль направления dir (единичного) в мировой точке world_point. Для контактного solver-а.
  double invEffectiveMassAlong( Vector3 const& world_point, Vector3 const& dir ) const;

  //
  void addBoxBySegment(
    double mass_gramms,
    Vector3 p1_mm,
    Vector3 p2_mm,
    double width_mm,
    double height_mm
  );

  void addCapsuleBySegment(
    double mass_gramms,
    Vector3 p1_mm,
    Vector3 p2_mm,
    double diameter_mm
  );

  void addBoxByDiagonal(
    double mass_gramms,
    Vector3 p1_mm,
    Vector3 p2_mm
  );

  void addVerticalPlate(
    double mass_gramms,
    Vector3 p1_mm,
    Vector3 p2_mm,
    double width_mm
  );
    
  void addCylinderBySegment(
    double mass_gramms,
    Vector3 p1_mm,
    Vector3 p2_mm,
    double diameter_mm
  );

  void addSphere(
    double mass_gramms,
    Vector3 center_mm,
    double diameter_mm
  );

  //
  uint getColor() const { return color; }

  //
  void addAngularSpeed( Vector3 const& angular_speed_addon );

  Vector3 localPointToWorld ( Vector3 const& point_local ) const;
  Vector3 worldPointToLocal ( Vector3 const& point_world ) const;
  Vector3 localDirToWorld   ( Vector3 const& dir_local ) const;
  Vector3 pointVelocityWorld( Vector3 const& point_world ) const;

  Vector3 worldVectorToLocal( Vector3 const& v ) const;
  Vector3 localVectorToWorld( Vector3 const& v ) const;

  void applyPositionImpulseAtWorldPoint( Vector3 const& impulse, Vector3 const& world_point );
  void applyImpulseAtWorldPoint        ( Vector3 const& impulse, Vector3 const & world_point );
  void applyAngularImpulse( Vector3 const & angular_impulse );
  void integrateVelocities( double dt );

  inline double getMass() const { return total_mass; }
  inline Vector3 const& centerOfMassPos() const { return center_of_mass_pos; }

  void calcThisObjectMainPhysicalParameters( Vector3 const& total_center_of_mass_pos, Vector3& momentum, Vector3& angular_momentum, double& kinetic_energy ) const;

  void draw( double force_visual_length ) const;

private:
  void calcMass_and_localCenterOfMass();
  Vector3 calcOmegaBodyDerivative( Vector3 const& omega_body, Vector3 const& torque_body ) const;

  void addShape( ShapeBase* shape );

  void syncAngularMomentumFromAngularSpeed();

  void applyOrientationCorrection( Vector3 const& small_angle );
};

