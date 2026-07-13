#include "helper_phys_funcs.h"

#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>
#include <cmath>


void buildSegmentBasis(
  Vector3 const& p1,
  Vector3 const& p2,
  Vector3& xAxis,
  Vector3& yAxis,
  Vector3& zAxis
)
{
  xAxis = Vector3::safeNormalized( p2 - p1 );

  Vector3 worldUp( 0.0, 0.0, 1.0 );
  Vector3 tmp = worldUp.crossProduct( xAxis );

  if ( tmp.lengthSqr() < 1e-12 )
  {
    Vector3 fallback( 1.0, 0.0, 0.0 );
    //Vector3 fallback( 0.0, 1.0, 0.0 );
    tmp = fallback.crossProduct( xAxis );
  }

  yAxis = Vector3::safeNormalized( tmp );
  zAxis = Vector3::safeNormalized( xAxis.crossProduct( yAxis ) );
}


Quaternion buildQuaternionFromAxes(
  Vector3 const& xAxis,
  Vector3 const& yAxis,
  Vector3 const& zAxis
)
{
  Matrix m( 3, 3 );

  // колонки = оси локального базиса в координатах объекта
  m.set9(
    xAxis.x, yAxis.x, zAxis.x,
    xAxis.y, yAxis.y, zAxis.y,
    xAxis.z, yAxis.z, zAxis.z
  );

  return Quaternion::fromRotationMatrix( m );
}


Matrix calcParallelAxisTerm( double mass, Vector3 const& d )
{
  Matrix res( 3, 3 );
  res.makeAllZero();

  double x = d.x;
  double y = d.y;
  double z = d.z;
  double d2 = d.lengthSqr();

  res.setAt( 0, mass * ( d2 - x*x ) );
  res.setAt( 1, mass * (    - x*y ) );
  res.setAt( 2, mass * (    - x*z ) );

  res.setAt( 3, mass * (    - x*y ) );
  res.setAt( 4, mass * ( d2 - y*y ) );
  res.setAt( 5, mass * (    - y*z ) );

  res.setAt( 6, mass * (    - x*z ) );
  res.setAt( 7, mass * (    - y*z ) );
  res.setAt( 8, mass * ( d2 - z*z ) );

  return res;
}


void validateInertiaTensor3x3_withAsserts( Matrix const& mat, double symmetry_eps, double det_eps, double det_eps_small )
{
  ZgAssert( mat.dimX() == 3 && mat.dimY() == 3 );

  auto M = [&]( int r, int c ) -> double
    {
      // Подгони под свой Matrix:
      // return mat(r, c);
      // return mat.get(r, c);
      return mat.get( r, c );
    };

  double a00 = M( 0, 0 );
  double a01 = M( 0, 1 );
  double a02 = M( 0, 2 );
  double a10 = M( 1, 0 );
  double a11 = M( 1, 1 );
  double a12 = M( 1, 2 );
  double a20 = M( 2, 0 );
  double a21 = M( 2, 1 );
  double a22 = M( 2, 2 );

  // 1) Все элементы конечные
  ZgAssert( std::isfinite( a00 ) );
  ZgAssert( std::isfinite( a01 ) );
  ZgAssert( std::isfinite( a02 ) );
  ZgAssert( std::isfinite( a10 ) );
  ZgAssert( std::isfinite( a11 ) );
  ZgAssert( std::isfinite( a12 ) );
  ZgAssert( std::isfinite( a20 ) );
  ZgAssert( std::isfinite( a21 ) );
  ZgAssert( std::isfinite( a22 ) );

  // 2) Симметричность
  ZgAssert( std::abs( a01 - a10 ) <= symmetry_eps );
  ZgAssert( std::abs( a02 - a20 ) <= symmetry_eps );
  ZgAssert( std::abs( a12 - a21 ) <= symmetry_eps );

  // 3) Диагонали положительные
  ZgAssert( a00 > 0.0 );
  ZgAssert( a11 > 0.0 );
  ZgAssert( a22 > 0.0 );

  // 4) Критерий Сильвестра для SPD-матрицы
  // Первый главный минор
  ZgAssert( a00 > det_eps );

  // Второй главный минор
  double det2x2 = a00 * a11 - a01 * a10;
  ZgAssert( det2x2 > det_eps );

  // Полный determinant
  double det3x3 =
    a00 * ( a11 * a22 - a12 * a21 )
    - a01 * ( a10 * a22 - a12 * a20 )
    + a02 * ( a10 * a21 - a11 * a20 );

  ZgAssert( det3x3 > det_eps_small );

  // 5) Очень грубая проверка, что матрица не почти вырождена
  double max_abs = std::max(
    std::max( std::abs( a00 ), std::abs( a01 ) ),
    std::max(
      std::max( std::abs( a02 ), std::abs( a10 ) ),
      std::max(
        std::max( std::abs( a11 ), std::abs( a12 ) ),
        std::max( std::abs( a20 ), 
          std::max( std::abs( a21 ), std::abs( a22 ) )
        )
      )
    )
  );

  double coeff = std::max( 1.0, max_abs * max_abs * max_abs );
  double scaled_det_eps = det_eps_small * coeff;
  ZgAssert( std::abs( det3x3 ) > scaled_det_eps );
}

