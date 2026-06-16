#include "rigid_object3d.h"
#include "math/common/base.h"
#include <common/common_funcs.h>
#include "helper_phys_funcs.h"
#include "shapes/shape_box.h"
#include "shapes/shape_capsule.h"
#include "shapes/shape_cylinder.h"
#include "shapes/shape_sphere.h"
#include "consts.h"
#include <memory>


void RigidObject3D::addShape( ShapeBase* shape )
{
  shapes.push_back( std::unique_ptr<ShapeBase>( shape ) );
}


void RigidObject3D::addBoxBySegment(
  double mass,
  Vector3 p1,
  Vector3 p2,
  double width,
  double height
)
{
  mass /= GRAMM_IN_KG;
  p1 /= MILLIMETERS_IN_METER;
  p2 /= MILLIMETERS_IN_METER;
  width  /= MILLIMETERS_IN_METER;
  height /= MILLIMETERS_IN_METER;

  Vector3 center = (p1 + p2) * 0.5;
  double length = (p2 - p1).length();

  MyAssert( length > BIG_EPSILON );
  MyAssert( width  > BIG_EPSILON );
  MyAssert( height > BIG_EPSILON );

  Vector3 xAxis, yAxis, zAxis;
  buildSegmentBasis( p1, p2, xAxis, yAxis, zAxis );

  Vector3 size( length, width, height );

  Quaternion q = buildQuaternionFromAxes( xAxis, yAxis, zAxis );

  addShape( new ShapeBox( mass, center, size, q, color ) );
}

void RigidObject3D::addCapsuleBySegment(
  double mass,
  Vector3 p1,
  Vector3 p2,
  double diameter
)
{
  double radius = diameter * 0.5;

  mass   /= GRAMM_IN_KG;
  p1     /= MILLIMETERS_IN_METER;
  p2     /= MILLIMETERS_IN_METER;
  radius /= MILLIMETERS_IN_METER;

  Vector3 center = (p1 + p2) * 0.5;
  double full_len = (p2 - p1).length();
  double cylinder_len = full_len - 2.0 * radius;

  MyAssert( full_len > BIG_EPSILON );
  MyAssert( radius > BIG_EPSILON );
  MyAssert( cylinder_len > BIG_EPSILON );

  Vector3 xAxis, yAxis, zAxis;
  buildSegmentBasis( p1, p2, xAxis, yAxis, zAxis );

  Quaternion q = buildQuaternionFromAxes( xAxis, yAxis, zAxis );

  addShape( new ShapeCapsule( mass, center, cylinder_len, radius, q, color ) );
}

void RigidObject3D::addBoxByDiagonal(
  double mass,
  Vector3 p1,
  Vector3 p2
)
{
  mass /= GRAMM_IN_KG;
  p1 /= MILLIMETERS_IN_METER;
  p2 /= MILLIMETERS_IN_METER;

  Vector3 center = (p1 + p2) * 0.5;
  double length = fabs( p2.x - p1.x );
  double width  = fabs( p2.y - p1.y );
  double height = fabs( p2.z - p1.z );

  MyAssert( length > BIG_EPSILON );
  MyAssert( width  > BIG_EPSILON );
  MyAssert( height > BIG_EPSILON );

  Vector3 size( length, width, height );

  Quaternion q;

  addShape( new ShapeBox( mass, center, size, q, color ) );
}

void RigidObject3D::addVerticalPlate(
  double mass,
  Vector3 p1,
  Vector3 p2,
  double width
)
{
  mass /= GRAMM_IN_KG;
  p1 /= MILLIMETERS_IN_METER;
  p2 /= MILLIMETERS_IN_METER;
  width  /= MILLIMETERS_IN_METER;

  MyAssert( width > BIG_EPSILON );

  Vector3 a = p1;
  Vector3 b = p2;

  if ( a.z > b.z )
    std::swap( a, b );

  Vector3 d = b - a;

  double height = d.z;

  Vector3 horiz_v( d.x, d.y, 0.0 );
  double horiz_len = horiz_v.length();

  // Для вертикальной пластины диагональ лицевой стороны должна иметь
  // и вертикальную, и горизонтальную составляющую.
  MyAssert( height    > BIG_EPSILON );
  MyAssert( horiz_len > BIG_EPSILON );

  // Локальные оси бокса:
  // ex - вдоль горизонтальной стороны пластины
  // ey - вверх
  // ez - по толщине пластины
  Vector3 ex = horiz_v / horiz_len;
  Vector3 ez( 0.0, 0.0, 1.0 );
  Vector3 ey = ez.crossProduct( ex );

  ey = Vector3::safeNormalized( ey );

  // у прямоугольника диагональ = horiz_v component + vertical component,
  // значит размеры прямоугольника просто:
  Vector3 size( horiz_len, width, height );

  Vector3 center = (a + b) * 0.5;

  Matrix rot( 3, 3 );
  rot.setCol( 0, ex );
  rot.setCol( 1, ey );
  rot.setCol( 2, ez );

  Quaternion q = Quaternion::fromRotationMatrix( rot );

  addShape( new ShapeBox( mass, center, size, q, color ) );
}

#if 0
void RigidObject3D::addCylinderBySegment(
  double mass,
  Vector3 p1,
  Vector3 p2,
  double diameter
)
{
  mass /= GRAMM_IN_KG;
  p1 /= MILLIMETERS_IN_METER;
  p2 /= MILLIMETERS_IN_METER;
  diameter /= MILLIMETERS_IN_METER;

  Vector3 center = (p1 + p2) * 0.5;
  double height = (p2 - p1).length();

  MyAssert( height > BIG_EPSILON );
  MyAssert( diameter > BIG_EPSILON );

  Vector3 xAxis, yAxis, zAxis;
  buildSegmentBasis( p1, p2, xAxis, yAxis, zAxis );

  Quaternion q = buildQuaternionFromAxes( xAxis, yAxis, zAxis );

  Vector3 size( height, diameter * 0.5, 0.0 );
  addShape( new ShapeCylinder( mass, center, size, q, color ) );
}
#else
void RigidObject3D::addCylinderBySegment(
  double mass,
  Vector3 p1,
  Vector3 p2,
  double diameter
)
{
  mass /= GRAMM_IN_KG;
  p1 /= MILLIMETERS_IN_METER;
  p2 /= MILLIMETERS_IN_METER;
  diameter /= MILLIMETERS_IN_METER;

  Vector3 axis = p2 - p1;
  double height = axis.length();

  MyAssert( height > BIG_EPSILON );
  MyAssert( diameter > BIG_EPSILON );

  Vector3 ez = axis / height;   // локальная Z цилиндра в мире

  // Выбираем вектор, не параллельный ez
  Vector3 helper;
  if ( std::abs( ez.z ) < 0.9 )
    helper = Vector3( 0.0, 0.0, 1.0 );
  else
    helper = Vector3( 1.0, 0.0, 0.0 );

  Vector3 ex = helper.crossProduct( ez );
  ex = Vector3::safeNormalized( ex );

  Vector3 ey = ez.crossProduct( ex );
  ey = Vector3::safeNormalized( ey );

  Matrix rot( 3, 3 );
  rot.setCol( 0, ex );
  rot.setCol( 1, ey );
  rot.setCol( 2, ez );

  Quaternion q = Quaternion::fromRotationMatrix( rot );
  Vector3 center = ( p1 + p2 ) * 0.5;
  //center.y = p1.y;
  //center.x = p1.x;

  Vector3 size( height, diameter * 0.5, 0.0 );
  addShape( new ShapeCylinder( mass, center, size, q, color ) );
}
#endif

void RigidObject3D::addSphere(
  double mass,
  Vector3 center,
  double diameter
)
{
  mass /= GRAMM_IN_KG;
  center /= MILLIMETERS_IN_METER;
  diameter /= MILLIMETERS_IN_METER;

  Vector3 size( diameter * 0.5, 0.0, 0.0 );

  addShape( new ShapeSphere(
    mass,
    center,
    size,
    Quaternion(), // ориентация сфере не важна
    color
  ) );
}

