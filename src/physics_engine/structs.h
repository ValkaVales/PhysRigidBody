#pragma once


struct JointLimits
{
  double min_angle_rad;
  double max_angle_rad;

  JointLimits();
  JointLimits( double min_angle_deg, double max_angle_deg );

  bool insideLimits( double angle ) const;
  double angleError( double angle ) const;
};


struct JointAngles
{
  double q0; // abduction
  double q1; // hip
  double q2; // knee

  JointAngles();
  JointAngles( double q0_deg, double q1_deg, double q2_deg );
};

