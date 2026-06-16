#include "shape_cylinder.h"
#include <math/common/base.h>
#include <graphics/mygl.h>


ShapeCylinder::ShapeCylinder( double mass, Vector3 const& local_pos, Vector3 const& size, Quaternion const& local_rot, uint color )
  : ShapeBase( ShapeType::CYLINDER, mass, local_pos, size, local_rot, color )
{
}


Matrix ShapeCylinder::calcLocalInertiaTensorForPart() const
{
  Matrix I( 3, 3 );
  I.makeAllZero();

  double m = mass;

  double L = size.x;
  double r = size.y;

  double r2 = sqr( r );

  double Ixx = 0.5 * m * r2;
  double Iyy = m * ( 3.0 * r2 + L * L ) / 12.0;
  double Izz = Iyy;

  I.setAt( 0, Ixx );
  I.setAt( 4, Iyy );
  I.setAt( 8, Izz );

  return I;
}

void ShapeCylinder::draw( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const
{
  Vector3 world_center = calcWorldCenterOfMass( obj_world_pos, obj_world_rot );
  Quaternion world_rot = calcWorldRotation( obj_world_rot );

  // size_x = height, size_y = radius
  MyGL::drawCylinder( world_center, world_rot, size.y, size.x, color, 20 );
}

