#include "leg_kinematics.h"
#include <zygo/math/common/scalar.h>
#include <zygo/math/common/angle.h>
#include <math.h>
#include <zygo/physics/phys_consts.h>

//const double MIN_ALLOWED_ERR = 500;//1e-4;


LegKinematics::LegKinematics( Vector3 const& hip_offset_mm, double thigh_len_mm, double shin_len_mm, phys::JointLimits lim0, phys::JointLimits lim1, phys::JointLimits lim2 )
  : hip_offset  ( hip_offset_mm / phys::MILLIMETERS_IN_METER )
  , thigh_len   ( thigh_len_mm  / phys::MILLIMETERS_IN_METER )
  , shin_len    ( shin_len_mm   / phys::MILLIMETERS_IN_METER )

  , lim0 ( lim0 )
  , lim1 ( lim1 )
  , lim2 ( lim2 )
{
}

Vector3 LegKinematics::forward( phys::JointAngles const& q ) const
{
  double q0 = -q.q0;
  double q1 = -q.q1;
  double q2 = -q.q2;

  double L2 = thigh_len;
  double L3 = shin_len;

  double x_plane = L2 * sin(q1) + L3 * sin(q1 + q2);
  double z_plane = L2 * cos(q1) + L3 * cos(q1 + q2);

  double px = hip_offset.x + x_plane;
  double py = hip_offset.y;
  double pz = hip_offset.z - z_plane;

  double sin0 = sin( q0 );
  double cos0 = cos( q0 );

  return Vector3(
    px,
    sin0 * pz + cos0 * py,
    cos0 * pz - sin0 * py
    );
};


static double angleDist2( phys::JointAngles const& a, phys::JointAngles const& b )
{
  double d0 = angleDistance( a.q0, b.q0 );
  double d1 = angleDistance( a.q1, b.q1 );
  double d2 = angleDistance( a.q2, b.q2 );

  return sqr( d0 ) + sqr( d1 ) + sqr( d2 );
}


bool LegKinematics::inverseSimple( Vector3 const& foot, phys::JointAngles& out_q ) const
{
  phys::JointAngles preferred;
  return inverse( foot, preferred, out_q );
}

bool LegKinematics::inverse(
  Vector3 const& foot,
  phys::JointAngles const& preferred_q,
  phys::JointAngles& out_q
) const
{
  const double eps = 1e-6;

  // 1. X-проекция в плоскости бедра
  double x_plane = foot.x - hip_offset.x;

  // 2. В плоскости YZ известны:
  //    y = cos(q0i)*hip_offset.y + sin(q0i)*pz
  //    z = -sin(q0i)*hip_offset.y + cos(q0i)*pz
  //
  //    => длина сохраняется:
  //    y^2 + z^2 = hip_offset.y^2 + pz^2
  double yz2 = sqr( foot.y ) + sqr( foot.z );
  double py  = hip_offset.y;

  double pz2 = yz2 - sqr( py );
  if ( pz2 < -eps )
    return false;

  if ( pz2 < 0.0 )
    pz2 = 0.0;

  double pz_abs = sqrt( pz2 );

  // Попробуем обе ветки pz: + и -
  double pz_candidates[2] = { +pz_abs, -pz_abs };

  bool found = false;
  double best_score = 1e100;
  phys::JointAngles best_q{};

  for ( int i = 0; i < 2; ++i )
  {
    double pz = pz_candidates[i];

    // 3. Найти внутренний q0i из:
    //    [y z]^T = R(-q0i) * [py pz]^T
    //
    //    angle([y z]) = angle([py pz]) - q0i
    //    => q0i = angle([py pz]) - angle([y z]) ??? check carefully
    //
    // Лучше через atan2:
    double ang_world = atan2( foot.y, foot.z );
    double ang_local = atan2( py, pz );
    double q0_internal = normalizeAnglePi( ang_local - ang_world );

    // 4. Из pz восстановить z_plane
    double z_plane = hip_offset.z - pz;

    // 5. Решить planar IK
    PlanarIKSolution sols[2];

    int sol_count = solvePlanarIK_BothBranches(
      x_plane,
      z_plane,
      thigh_len,
      shin_len,
      sols
    );

    for ( int k = 0; k < sol_count; ++k )
    {
      phys::JointAngles q;
      q.q0 = q0_internal;
      q.q1 = -sols[k].q1;
      q.q2 = -sols[k].q2;

      // for DEBUG only:
      double q0_deg = RAD2DEG( q.q0 );
      double q1_deg = RAD2DEG( q.q1 );
      double q2_deg = RAD2DEG( q.q2 );

      if ( !isInsideLimits( q ) )
        continue;

      double angles_error = calcAnglesError( q );

      Vector3 p2 = forward( q );
      double err = 
        sqrt(
          sqr( p2.x - foot.x ) +
          sqr( p2.y - foot.y ) +
          sqr( p2.z - foot.z )
        );

      //if ( err > MIN_ALLOWED_ERR )
      //  continue;

      double score = 
          angles_error * 10000.0 
        + err * 1000.0 
        + angleDist2( q, preferred_q );

      if ( score < best_score )
      {
        best_score = score;
        best_q = q;
        found = true;
      }
    }
  }

  if ( !found )
    return false;

  out_q = best_q;
  return true;
}

int LegKinematics::solvePlanarIK_BothBranches(
  double x,
  double z,
  double L2,
  double L3,
  PlanarIKSolution out_solutions[2]
) const
{
  const double eps = 1e-9;

  double d2 = sqr( x ) + sqr( z );
  double d = sqrt( d2 );

  if ( d > L2 + L3 + eps ) return 0;
  if ( d < fabs( L2 - L3 ) - eps ) return 0;

  double c2 = (d2 - sqr(L2) - sqr(L3)) / (2.0 * L2 * L3);
  toRange( c2, -1.0, 1.0 );

  double q2a =  acos( c2 );
  double q2b = -acos( c2 );

  int count = 0;

  auto addSolution = [&]( double q2 )
    {
      double alpha = atan2( x, z );
      double beta = atan2( L3 * sin( q2 ), L2 + L3 * cos( q2 ) );

      PlanarIKSolution s;
      s.q1 = alpha - beta;
      s.q2 = q2;

      out_solutions[count++] = s;
    };

  addSolution( q2a );
  //addSolution( q2b );

  // Если это почти та же самая ветка (например, почти полностью выпрямленная нога), вторую не дублируем
  if ( fabs( q2b - q2a ) > 1e-9 )
    addSolution( q2b );

  return count;
}

bool LegKinematics::isInsideLimits( phys::JointAngles const& q ) const
{
  return
    lim0.insideLimits( q.q0 ) &&
    lim1.insideLimits( q.q1 ) &&
    lim2.insideLimits( q.q2 );
}

double LegKinematics::calcAnglesError( phys::JointAngles const& q ) const
{
  return
    lim0.angleError( q.q0 ) +
    lim1.angleError( q.q1 ) +
    lim2.angleError( q.q2 );
}

void LegKinematics::clampToLimits( phys::JointAngles& q ) const
{
  toRange( q.q0, lim0.min_angle_rad, lim0.max_angle_rad );
  toRange( q.q1, lim1.min_angle_rad, lim1.max_angle_rad );
  toRange( q.q2, lim2.min_angle_rad, lim2.max_angle_rad );
}

