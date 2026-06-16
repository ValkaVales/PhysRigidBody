#pragma once

#include "shapes/shape_base.h"
#include "math/matrix/matrix.h"
#include <memory>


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
  void rebuildPhysicalParameters(); // should be called only once!

  void normalizeQuaternion();
  void updateWorldInertia();

  inline bool isStatic() const { return inv_mass == 0.0; }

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

  void addAngularSpeed( Vector3 const& angular_speed_addon );

  uint getColor() const { return color; }

  Vector3 localPointToWorld ( const Vector3& pLocal ) const;
  Vector3 worldPointToLocal ( const Vector3& p_world ) const;
  Vector3 localDirToWorld   ( const Vector3& dirLocal ) const;
  Vector3 pointVelocityWorld( const Vector3& worldPoint ) const;

  Vector3 worldVectorToLocal( Vector3 const& v ) const;
  Vector3 localVectorToWorld( Vector3 const& v ) const;

  void applyImpulseAtWorldPoint( const Vector3& impulse, const Vector3& world_point );
  void applyAngularImpulse( const Vector3& angular_impulse );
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
};

