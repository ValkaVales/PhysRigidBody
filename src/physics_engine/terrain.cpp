#include "terrain.h"
#include "consts.h"
#include "consts_phys.h"
#include <zygo/math/common/scalar.h>
#include <zygogl/zygogl.h>
#include <cmath>


// --------------------------------------------------------------------------- FlatGround
FlatGround::FlatGround( double ground_z_mm )
  : ground_z ( ground_z_mm / MILLIMETERS_IN_METER )
{
}

TerrainContact FlatGround::querySphere( Vector3 const& center, double radius ) const
{
  TerrainContact tc;

  double lowest       = center.z - radius; // нижняя точка сферы
  double penetration  = ground_z - lowest; // > 0 => проникновение

  //if ( penetration <= 0.0 )
  //  return tc;              

  if ( penetration < -CONTACT_MARGIN ) // не касается земли
    return tc;

  tc.hit          = true;
  tc.normal       = Vector3( 0.0, 0.0, 1.0 );
  tc.point        = Vector3( center.x, center.y, ground_z );
  tc.penetration  = std::max( 0.0, penetration );

  return tc;
}

void FlatGround::draw() const
{
  const double SIZE = 10.0;      // 3 метра в каждую сторону
  const double GRID = 0.25;     // шаг сетки 25 см

  gl::drawPlaneXY(
    ground_z,
    -SIZE,
    SIZE,
    -SIZE,
    SIZE,
    0x203020
  );

  gl::drawGridXY(
    ground_z,
    -SIZE,
    SIZE,
    -SIZE,
    SIZE,
    GRID,
    0x506050
  );
}


// --------------------------------------------------------------------------- HeightField
HeightField::HeightField( double origin_x, double origin_y, double cell, int nx, int ny, double init_h )
  : origin_x ( origin_x )
  , origin_y ( origin_y )
  , cell     ( cell )
  , nx       ( nx )
  , ny       ( ny )
{
  ZgAssert( cell > BIG_EPSILON );
  ZgAssert( nx >= 2 && ny >= 2 );

  heights.assign( (size_t)nx * (size_t)ny, init_h );
}

void HeightField::draw() const
{
  gl::drawHeightFieldXY(
    origin_x,
    origin_y,
    cell,
    nx,
    ny,
    heights,
    0x304030,
    true
  );

  gl::drawHeightFieldWireXY(
    origin_x,
    origin_y,
    cell,
    nx,
    ny,
    heights,
    0x607060,
    1e-4
  );
}

void HeightField::setHeight( int ix, int iy, double h )
{
  ZgAssert( ix >= 0 && ix < nx );
  ZgAssert( iy >= 0 && iy < ny );
  heights[ (size_t)iy * nx + ix ] = h;
}

double HeightField::sampleClamped( int ix, int iy ) const
{
  // Вне сетки — экстраполируем краевым значением (грунт продолжается ровно).
  if ( ix < 0 )       ix = 0;
  if ( ix > nx - 1 )  ix = nx - 1;
  if ( iy < 0 )       iy = 0;
  if ( iy > ny - 1 )  iy = ny - 1;

  return heights[ (size_t)iy * nx + ix ];
}

double HeightField::heightAt( double x, double y ) const
{
  double fx = ( x - origin_x ) / cell;
  double fy = ( y - origin_y ) / cell;

  int ix = (int)floor( fx );
  int iy = (int)floor( fy );

  double tx = fx - ix;
  double ty = fy - iy;

  double h00 = sampleClamped( ix,     iy     );
  double h10 = sampleClamped( ix + 1, iy     );
  double h01 = sampleClamped( ix,     iy + 1 );
  double h11 = sampleClamped( ix + 1, iy + 1 );

  double h0 = h00 * ( 1.0 - tx ) + h10 * tx;
  double h1 = h01 * ( 1.0 - tx ) + h11 * tx;

  return h0 * ( 1.0 - ty ) + h1 * ty;
}

Vector3 HeightField::normalAt( double x, double y ) const
{
  // Центральные разности по интерполированному полю.
  double hx1 = heightAt( x - cell, y );
  double hx2 = heightAt( x + cell, y );
  double hy1 = heightAt( x, y - cell );
  double hy2 = heightAt( x, y + cell );

  double dzdx = ( hx2 - hx1 ) / ( 2.0 * cell );
  double dzdy = ( hy2 - hy1 ) / ( 2.0 * cell );

  // Поверхность z = h(x,y); нормаль к ней: (-dz/dx, -dz/dy, 1).
  Vector3 n( -dzdx, -dzdy, 1.0 );
  return Vector3::safeNormalized( n );
}

TerrainContact HeightField::querySphere( Vector3 const& center, double radius ) const
{
  TerrainContact tc;

  // Аппроксимация: локально считаем грунт касательной плоскостью в колонке
  // под центром сферы. Для пологих холмов и стоп этого достаточно.
  double H = heightAt( center.x, center.y );
  Vector3 n = normalAt( center.x, center.y );

  // Точка поверхности прямо под центром (та же x,y).
  Vector3 surf( center.x, center.y, H );

  // Знаковое расстояние от центра сферы до касательной плоскости вдоль нормали.
  double dist = ( center - surf ) * n;        // dot
  double penetration  = radius - dist;                // > 0 => проникновение

  //if ( penetration <= 0.0 )
  //  return tc;

  if ( penetration < -CONTACT_MARGIN ) // не касается земли
    return tc;

  tc.hit         = true;
  tc.normal      = n;
  tc.point       = center - n * dist; // ближайшая точка на поверхности
  tc.penetration = std::max( 0.0, penetration );

  return tc;
}

