#pragma once

#include "shape_base.h"


class ShapeCapsule : public ShapeBase
{
public:
  ShapeCapsule( double mass, Vector3 const& local_pos, double cylinder_len, double radius, Quaternion const& local_rot, uint color = DEFAULT_COLOR );

  virtual Matrix calcLocalInertiaTensorForPart() const;

  virtual void draw( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const;
};
