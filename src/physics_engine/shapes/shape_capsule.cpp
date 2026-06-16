#include "shape_capsule.h"
#include <math/common/base.h>
#include <graphics/mygl.h>
#include <common/common_funcs.h>


ShapeCapsule::ShapeCapsule( double mass, Vector3 const& local_pos, double cylinder_len, double radius, Quaternion const& local_rot, uint color )
  : ShapeBase( ShapeType::CAPSULE, mass, local_pos, Vector3( radius, radius, cylinder_len ), local_rot, color )
{
}

#if 0
Matrix ShapeCapsule::calcLocalInertiaTensorForPart() const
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
#else
Matrix ShapeCapsule::calcLocalInertiaTensorForPart() const
{
  Matrix I( 3, 3 );
  I.makeAllZero();

  const double m = mass;
  const double r = size.x;   // radius
  const double L = size.z;   // cylinder length

  MyAssert( m > BIG_EPSILON );
  MyAssert( r > BIG_EPSILON );
  MyAssert( L > BIG_EPSILON );

  // Объёмы частей
  const double Vc = PI * r * r * L;                 // цилиндр
  const double Vh = ( 2.0 / 3.0 ) * PI * r * r * r; // одна полусфера
  const double Vtotal = Vc + 2.0 * Vh;

  MyAssert( Vtotal > BIG_EPSILON );

  // Массы частей при одинаковой плотности
  const double mc = m * ( Vc / Vtotal );   // масса цилиндра
  const double mh = m * ( Vh / Vtotal );   // масса одной полусферы

  // ----- 1) Цилиндр -----
  // Ось цилиндра вдоль X
  const double Ixx_cyl = 0.5 * mc * r * r;
  const double Iyy_cyl = mc * ( 3.0 * r * r + L * L ) / 12.0;
  const double Izz_cyl = Iyy_cyl;

  // ----- 2) Полусферы -----
  // Центр масс полусферы расположен на расстоянии 3r/8 от плоского среза
  // вдоль оси симметрии.
  //
  // Расстояние от центра капсулы до центра масс каждой полусферы:
  const double d = L * 0.5 + 3.0 * r / 8.0;

  // Для полусферы:
  // момент относительно оси симметрии (X) через её центр масс:
  const double Ixx_hemi_centroid = ( 2.0 / 5.0 ) * mh * r * r;

  // момент относительно поперечной оси (Y или Z) через её центр масс:
  const double Iyy_hemi_centroid = ( 83.0 / 320.0 ) * mh * r * r;
  const double Izz_hemi_centroid = Iyy_hemi_centroid;

  // Перенос к центру всей капсулы.
  // Для Ixx добавки нет, потому что перенос вдоль той же оси X.
  const double Ixx_hemis = 2.0 * Ixx_hemi_centroid;
  const double Iyy_hemis = 2.0 * ( Iyy_hemi_centroid + mh * d * d );
  const double Izz_hemis = 2.0 * ( Izz_hemi_centroid + mh * d * d );

  const double Ixx = Ixx_cyl + Ixx_hemis;
  const double Iyy = Iyy_cyl + Iyy_hemis;
  const double Izz = Izz_cyl + Izz_hemis;

  I.setAt( 0, Ixx );
  I.setAt( 4, Iyy );
  I.setAt( 8, Izz );

  return I;
}
#endif

void ShapeCapsule::draw( Vector3 const& obj_world_pos, Quaternion const& obj_world_rot ) const
{
  Vector3 world_center = calcWorldCenterOfMass( obj_world_pos, obj_world_rot );
  Quaternion world_rot = calcWorldRotation( obj_world_rot );

  MyGL::drawCapsule( world_center, world_rot, size.x, size.z, color );
}

