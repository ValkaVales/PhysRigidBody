#pragma once

#include <zygo/math/quaternion/quaternion.h>
#include <zygo/math/matrix/matrix.h>

using namespace zygo;


void buildSegmentBasis(
  Vector3 const& p1,
  Vector3 const& p2,
  Vector3& xAxis,
  Vector3& yAxis,
  Vector3& zAxis
);

Quaternion buildQuaternionFromAxes(
  Vector3 const& xAxis,
  Vector3 const& yAxis,
  Vector3 const& zAxis
);

Matrix calcParallelAxisTerm( double mass, Vector3 const& d );

void validateInertiaTensor3x3_withAsserts( Matrix const& mat, double symmetry_eps = SMALL_EPSILON, double det_eps = 1e-14, double det_eps_small = 1e-18 ); // det_eps - should NOT be very small

