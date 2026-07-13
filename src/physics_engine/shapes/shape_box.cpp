#include "shape_box.h"
#include <zygo/math/common/scalar.h>
#include <zygogl/zygogl.h>


ShapeBox::ShapeBox( double mass, Vector3 const& local_pos, Vector3 const& size, Quaternion const& local_rot, uint color )
  : ShapeBase( ShapeType::BOX, mass, local_pos, size, local_rot, color )
{
}

Matrix ShapeBox::calcLocalInertiaTensorForPart() const
{
  Matrix I( 3, 3 );
  I.makeAllZero();

  double m = mass;

  double a = size.x;
  double b = size.y;
  double c = size.z;

  double a2 = sqr( a );
  double b2 = sqr( b );
  double c2 = sqr( c );

  double Ixx = m * ( b2 + c2 ) / 12.0;
  double Iyy = m * ( a2 + c2 ) / 12.0;
  double Izz = m * ( a2 + b2 ) / 12.0;

  I.setAt( 0, Ixx );
  I.setAt( 4, Iyy );
  I.setAt( 8, Izz );

  return I;
}

void ShapeBox::draw( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const
{
  Vector3 world_center = calcWorldCenterOfMass( obj_world_pos, obj_world_rot );
  Quaternion world_rot = calcWorldRotation( obj_world_rot );

  gl::drawBox( world_center, world_rot, size.x, size.y, size.z, color );
}

