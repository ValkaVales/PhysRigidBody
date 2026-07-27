#include "robot_dog_config.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>


JointConfig::JointConfig( Real min_angle_deg, Real max_angle_deg )
  : min_angle_deg ( min_angle_deg )
  , max_angle_deg ( max_angle_deg )
{
}


ActuatorConfig::ActuatorConfig(
    Real max_velocity_deg_s
  , Real no_load_speed_deg_s
  , Real max_torque_nm
  , Real stall_torque_nm
  , Real cont_torque_nm
  , Real gear_ratio
  , bool inverted
)
  : max_velocity_deg_s ( max_velocity_deg_s )
  , no_load_speed_deg_s ( no_load_speed_deg_s )
  , max_torque_nm      ( max_torque_nm )
  , stall_torque_nm     ( stall_torque_nm )
  , cont_torque_nm      ( cont_torque_nm )
  , gear_ratio         ( gear_ratio )
  , inverted           ( inverted )
{
  // A command ceiling at or above the no-load speed means zero torque at the ceiling.
  ZgAssert( no_load_speed_deg_s > max_velocity_deg_s );

  // The current limit must sit under the voltage-limited line, otherwise there is no flat top.
  ZgAssert( stall_torque_nm >= max_torque_nm );
}

Real ActuatorConfig::cornerSpeedDegS() const
{
  if ( stall_torque_nm <= REAL_ZERO )
    return REAL_ZERO;

  return no_load_speed_deg_s * (REAL_ONE - max_torque_nm / stall_torque_nm);
}


LegJointConfigs::LegJointConfigs()
  : abduction ( -108.0f, 105.0f )
  , hip       (  -60.0f,  90.0f )
  , knee      ( -135.0f, 135.0f )
{
}


// GIM6010-8, driven from a 10S LiFePO4 pack. Design point: 32 V bus (the flat discharge
// plateau), NOT the 35 V it reaches right off the charger - the robot should behave the
// same at 80 % state of charge as at 100 %.
//
// Where the numbers come from (datasheet + the 6010-8 characteristic curve, which is a
// 24 V plot: its 285 rpm no-load / 12.3 rpm/V ~ 23 V):
//
//   no-load speed   285 rpm @ 24 V  ->  x 32/24  =  380 rpm  =  2280 deg/s
//   droop slope     (285 - 137) rpm / 9.7 N*m    =  15.3 rpm per N*m
//   extrapolated stall of that line              =  380 / 15.3  ~  25 N*m  @ 32 V
//   current-limited peak   25 A * 0.47 N*m/A     =  11 N*m  ->  9 N*m kept as margin
//   continuous             10.5 A * 0.47         =  5 N*m   (datasheet rated torque)
//
// With these, the flat top runs to 2280 * (1 - 9/25) = ~1460 deg/s (243 rpm), so the
// 1500 deg/s command ceiling now sits just past the corner with ~8.5 N*m still available
// instead of the exact 0 N*m the old single-number model gave it.
//
// The abduction runs a 9:1 stage instead of 8:1, so its torque is scaled by 9/8 and its
// speeds by 8/9.
LegActuatorConfigs::LegActuatorConfigs()
  //             v_cmd   v_no_load  tau_peak  tau_stall  tau_cont  gear   inverted
  : abduction (  800.0f,  2030.0f,    12.0f,     28.0f,     5.6f,   9.0f, false )
  , hip       ( 1500.0f,  2280.0f,     9.0f,     25.0f,     5.0f,   8.0f, true  ) // 120 rpm = 720 deg/s nominal,  250 rpm = 1500 deg/s,  300 rpm = 1800 deg/s,  420 rpm = 2520 deg/s max
  , knee      ( 1500.0f,  2280.0f,     9.0f,     25.0f,     5.0f,   8.0f, false )
{
}


RobotDogConfig::RobotDogConfig()
  : front_knee ( KneeBend::BACKWARD )
  , rear_knee  ( KneeBend::BACKWARD )

  , foot_radius_mm ( 28.0f )

  , leg_origin_fl_mm (  250.0f, -170.0f, 400.0f )
  , leg_origin_fr_mm (  250.0f,  170.0f, 400.0f )
  , leg_origin_rl_mm ( -250.0f, -170.0f, 400.0f )
  , leg_origin_rr_mm ( -250.0f,  170.0f, 400.0f )
{
  // leg_kinematics defaults already describe the current leg:
  // hip_offset (0, 0, -60) mm, thigh 159 mm, shin 151 mm,
  // joint axis signs (+1, -1, -1), knee backward.
}
