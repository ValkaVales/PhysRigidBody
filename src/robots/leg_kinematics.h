#pragma once

#include "../physics_engine/structs.h"
#include "../physics_engine/consts.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


class LegKinematics
{
private:
  struct PlanarIKSolution
  {
    double q1;
    double q2;
  };

private:
  Vector3 hip_offset; // боковой вынос от оси q0 до плоскости бедра
  double thigh_len;   // L2
  double shin_len;    // L3

  JointLimits lim0;
  JointLimits lim1;
  JointLimits lim2;

public:
  LegKinematics( Vector3 const& hip_offset_mm, double thigh_len_mm, double shin_len_mm, JointLimits lim0, JointLimits lim1, JointLimits lim2 );

  Vector3 const& hipOffset() const { return hip_offset; }
  double thighLen() const { return thigh_len; }
  double shinLen () const { return shin_len; }

  Vector3 hipOffsetMm() const { return hip_offset * MILLIMETERS_IN_METER; }
  double thighLenMm() const { return thigh_len * MILLIMETERS_IN_METER; }
  double shinLenMm () const { return shin_len * MILLIMETERS_IN_METER; }

  Vector3 forward( JointAngles const& q ) const;

  bool inverse(
    Vector3 const& foot,
    JointAngles const& preferred_q,
    JointAngles& out_q
  ) const;

  bool inverseSimple( Vector3 const& foot, JointAngles& out_q ) const;

  bool isInsideLimits( JointAngles const& q ) const;
  void clampToLimits( JointAngles& q ) const;

private:
  double calcAnglesError( JointAngles const& q ) const;

  int solvePlanarIK_BothBranches(
    double x,
    double z,
    double L2,
    double L3,
    PlanarIKSolution out_solutions[2]
  ) const;
};

