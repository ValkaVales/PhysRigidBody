#pragma once

#include <zygo/physics/joint/joint_limits.h>
#include <zygo/physics/phys_consts.h>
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

  phys::JointLimits lim0;
  phys::JointLimits lim1;
  phys::JointLimits lim2;

public:
  LegKinematics( Vector3 const& hip_offset_mm, double thigh_len_mm, double shin_len_mm, phys::JointLimits lim0, phys::JointLimits lim1, phys::JointLimits lim2 );

  Vector3 const& hipOffset() const { return hip_offset; }
  double thighLen() const { return thigh_len; }
  double shinLen () const { return shin_len; }

  Vector3 hipOffsetMm () const { return hip_offset  * phys::MILLIMETERS_IN_METER; }
  double  thighLenMm  () const { return thigh_len   * phys::MILLIMETERS_IN_METER; }
  double  shinLenMm   () const { return shin_len    * phys::MILLIMETERS_IN_METER; }

  Vector3 forward( phys::JointAngles const& q ) const;

  bool inverse(
    Vector3 const& foot,
    phys::JointAngles const& preferred_q,
    phys::JointAngles& out_q
  ) const;

  bool inverseSimple( Vector3 const& foot, phys::JointAngles& out_q ) const;

  bool isInsideLimits( phys::JointAngles const& q ) const;
  void clampToLimits( phys::JointAngles& q ) const;

private:
  double calcAnglesError( phys::JointAngles const& q ) const;

  int solvePlanarIK_BothBranches(
    double x,
    double z,
    double L2,
    double L3,
    PlanarIKSolution out_solutions[2]
  ) const;
};

