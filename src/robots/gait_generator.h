#pragma once

#include <zygo/math/vector/vec3.h>
#include <array>

using namespace zygo;


enum class DogGaitType
{
  CRAWL1,
  CRAWL2,
  CRAWL3,
  CRAWL4,
  WALK1,
  WALK2,
  WALK3,
  WALK4,
  TROT,
  GALLOP
};

enum class DogLegId
{
  FrontLeft   = 0,
  FrontRight  = 1,
  RearLeft    = 2,
  RearRight   = 3
};

struct GaitCommand
{
  double vx;       // м/с, вперёд
  double vy;       // м/с, вбок
  double yaw_rate; // рад/с
};

struct GaitPhaseInfo
{
  bool is_swing;
  double local_phase; // 0..1 внутри stance или swing
};

struct GaitParams
{
  DogGaitType gait_type;

  double period;        // полный период шага, сек
  double duty_factor;   // доля времени в stance, например 0.75 walk, 0.5 trot
  
  double swing_peak_pos; // 0.5 = середина шага, 0.65..0.75 = максимум смещён вперёд
  double swing_front_arrive_phase; // когда по времени стопа уже дошла до x_front

  double step_height;   // м
  double step_length_x; // м
  double step_length_y; // м

  double body_height;   // м, номинальная высота стопы относительно таза
  double lateral_offset;// м, базовое боковое смещение ноги

  double neutral_x;     // м, базовая точка ноги вперёд/назад
  double neutral_y;     // м, базовая точка ноги вбок
  
  double lateral_sway_amp;      // м, амплитуда бокового перевала корпуса
  double longitudinal_sway_amp; // м, амплитуда продольного перевала
};


class GaitGenerator
{
private:
  GaitParams params;

  std::array<double, 4> phase_addon_on_switch;

  GaitParams transition_from_params;

  std::array<Vector3, 4> stance_hold_pos;
  mutable std::array<bool, 4> stance_hold_active;

  double switch_start_time = 0.0;
  double switch_duration   = 0.35;
  bool   switch_active     = false;

public:
  GaitGenerator( DogGaitType type );

  void setGaitTypeHard  ( DogGaitType type );
  void setGaitTypeSmooth( DogGaitType type, double global_time );

  Vector3 getFootTarget(
    DogLegId leg_id,
    double global_time,
    GaitCommand const& cmd
  ) const;

private:
  static GaitParams makeGaitParams( DogGaitType type );
  static GaitParams blendGaitParams(
    GaitParams const& a,
    GaitParams const& b,
    double t
  );

  GaitParams getCurrentGeomParams( double global_time ) const;
  double getTransitionBlendK( double global_time ) const;

  static double getPhaseOffset(
    DogGaitType gait_type,
    DogLegId leg_id
  );

  static double calcPhase(
    GaitParams const& p,
    DogLegId leg_id,
    double global_time,
    double phase_addon
  );

  static GaitPhaseInfo decodePhase(
    GaitParams const& p,
    double phase
  );

  static double encodePhase(
    GaitParams const& p,
    GaitPhaseInfo const& info
  );

  double getCurrentPhaseAddon(
    DogLegId leg_id,
    double global_time
  ) const;


  static Vector3 getNeutralFootPos(
    GaitParams const& p,
    DogLegId leg_id
  );// const;

  static Vector3 evalStance(
    GaitParams const& p,
    DogLegId leg_id,
    double local_phase,
    GaitCommand const& cmd
  );// const;

  static Vector3 evalSwing(
    GaitParams const& p,
    DogLegId leg_id,
    double local_phase,
    GaitCommand const& cmd
  );// const;

  static Vector3 evalFootTarget(
    GaitParams const& p,
    DogLegId leg_id,
    double global_time,
    double phase_addon,
    GaitCommand const& cmd
  );// const;

  static Vector3 evalFootTargetByPhaseInfo(
    GaitParams const& geom_params,
    DogLegId leg_id,
    GaitPhaseInfo const& phase_info,
    GaitCommand const& cmd
  );

  Vector3 applyStanceHold(
    DogLegId leg_id,
    GaitPhaseInfo const& phase_info,
    Vector3 const& raw_target,
    GaitCommand const& cmd
  ) const;


  // static helper methods
  static double smooth01( double t );
  static double swingXProgress01( double t, double arrive_phase );

  static double parabola01( double t );
  static double skewedBump01( double t, double peak_pos );

private:
  Vector3 getBodyShift( double global_time, GaitCommand const& cmd ) const;
  static double swaySwingWeight( double local_phase );
};
