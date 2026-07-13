#pragma once

#include <zygo/math/quaternion/quaternion.h>
#include "../consts.h"

using namespace zygo;


enum class ShapeType
{
  BOX,
  CYLINDER,
  CAPSULE,
  SPHERE,
};


class ShapeBase
{
protected:
  ShapeType type;

  double mass;
  uint color;

  Vector3 local_pos;
  Vector3 size;
  Quaternion local_rot;

  // BOX:      size_x = length, size_y = width,  size_z = height
  // CYLINDER: size_x = height, size_y = radius, size_z не используется
  // SPHERE:   size_x = radius, остальные не используются

public:
  ShapeBase( ShapeType type, double mass, Vector3 const& local_pos, Vector3 const& size, Quaternion const& local_rot, uint color = DEFAULT_COLOR );
  virtual ~ShapeBase() = default;

  inline ShapeType  getType () const { return type; }
  inline double     getMass () const { return mass; }
  inline uint       getColor() const { return color; }

  inline Vector3    const& localPos() const { return local_pos; }
  inline Quaternion const& localRot() const { return local_rot; }

  inline void addToLocalPos( Vector3 const& v ) { local_pos += v; }

  virtual Matrix calcLocalInertiaTensorForPart() const = 0;

  //
  virtual Vector3 calcLocalCenterOfMass() const;
  Vector3 calcWorldCenterOfMass( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const;

  Quaternion calcWorldRotation( Quaternion const& obj_world_rot ) const;

  virtual void draw( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const = 0;
};

