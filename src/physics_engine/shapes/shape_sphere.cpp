#include "shape_sphere.h"
#include <graphics/mygl.h>


ShapeSphere::ShapeSphere( double mass, Vector3 const& local_pos, Vector3 const& size, Quaternion const& local_rot, uint color )
  : ShapeBase( ShapeType::SPHERE, mass, local_pos, size, local_rot, color )
{
}

Matrix ShapeSphere::calcLocalInertiaTensorForPart() const
{
  Matrix I( 3, 3 );
  I.makeAllZero();

  double m = mass;

  double r = size.x;
  double Ival = 0.4 * m * r * r;

  I.setAt( 0, Ival );
  I.setAt( 4, Ival );
  I.setAt( 8, Ival );

  return I;
}

void ShapeSphere::draw( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const
{
  (void)obj_world_rot; // для сферы ориентация не важна

  Vector3 world_center = calcWorldCenterOfMass( obj_world_pos, obj_world_rot );
  MyGL::drawSphere( world_center, size.x, color, 20 );
}

