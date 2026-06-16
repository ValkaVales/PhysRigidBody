#include "gait_generator.h"
#include "math/common/base.h"
#include <math.h>


GaitGenerator::GaitGenerator( DogGaitType type )
{
  params = makeGaitParams( type );
  transition_from_params = params;

  phase_addon_on_switch.fill( 0.0 );
  stance_hold_active.fill( false );
}

GaitParams GaitGenerator::makeGaitParams( DogGaitType type )
{
  GaitParams p;

  p.gait_type = type;

  p.lateral_offset = 0.000;
  p.neutral_x      = 0.000;
  p.neutral_y      = 0.000;

  switch ( type )
  {
  case DogGaitType::CRAWL:
    p.period         = 1.00;
    p.duty_factor    = 0.55;

    p.swing_peak_pos           = 0.55;
    p.swing_front_arrive_phase = 0.95;

    p.step_height    = 0.07;
    p.step_length_x  = 0.350;
    p.step_length_y  = 0.000;

    p.body_height    = 0.250;

    p.neutral_x      = -0.050;
    break;
  case DogGaitType::WALK:
    p.period         = 1.20;
    p.duty_factor    = 0.65;

    p.swing_peak_pos           = 0.55;
    p.swing_front_arrive_phase = 0.92;

    p.step_height    = 0.130;
    p.step_length_x  = 0.200;
    p.step_length_y  = 0.000;

    p.body_height    = 0.320;
    break;
  case DogGaitType::TROT:
    p.period         = 0.5;
    p.duty_factor    = 0.5;

    p.swing_peak_pos           = 0.60;
    p.swing_front_arrive_phase = 0.88;

    p.step_height    = 0.100;
    p.step_length_x  = 0.300;
    p.step_length_y  = 0.000;

    p.body_height    = 0.310;
    break;
  case DogGaitType::GALLOP:
    p.period         = 0.35;
    p.duty_factor    = 0.5;

    p.swing_peak_pos           = 0.65; // максимум подъёма ближе к передней точке
    p.swing_front_arrive_phase = 0.9; // за первые 90% swing-фазы стопа переносится вперёд, а последние 10% в основном опускается вниз

    p.step_height    = 0.090;
    p.step_length_x  = 0.320;
    p.step_length_y  = 0.000;

    p.body_height    = 0.315;
    break;
  }

  return p;
}


static double lerpDouble( double a, double b, double t )
{
  return a * ( 1.0 - t ) + b * t;
}

GaitParams GaitGenerator::blendGaitParams(
  GaitParams const& a,
  GaitParams const& b,
  double t
)
{
  if ( t < 0.0 ) t = 0.0;
  if ( t > 1.0 ) t = 1.0;

  GaitParams r;

  // Discrete part: the active rhythm/phase pattern is already the new gait.
  r.gait_type = b.gait_type;

  r.period      = lerpDouble( a.period,      b.period,      t );
  r.duty_factor = lerpDouble( a.duty_factor, b.duty_factor, t );

  r.swing_peak_pos           = lerpDouble( a.swing_peak_pos,           b.swing_peak_pos,           t );
  r.swing_front_arrive_phase = lerpDouble( a.swing_front_arrive_phase, b.swing_front_arrive_phase, t );

  r.step_height   = lerpDouble( a.step_height,   b.step_height,   t );
  r.step_length_x = lerpDouble( a.step_length_x, b.step_length_x, t );
  r.step_length_y = lerpDouble( a.step_length_y, b.step_length_y, t );

  r.body_height    = lerpDouble( a.body_height,    b.body_height,    t );
  r.lateral_offset = lerpDouble( a.lateral_offset, b.lateral_offset, t );

  r.neutral_x = lerpDouble( a.neutral_x, b.neutral_x, t );
  r.neutral_y = lerpDouble( a.neutral_y, b.neutral_y, t );

  return r;
}


double GaitGenerator::getTransitionBlendK( double global_time ) const
{
  if ( !switch_active )
    return 1.0;

  double t = ( global_time - switch_start_time ) / switch_duration;

  if ( t <= 0.0 ) return 0.0;
  if ( t >= 1.0 ) return 1.0;

  return smooth01( t );
}

GaitParams GaitGenerator::getCurrentGeomParams( double global_time ) const
{
  if ( !switch_active )
    return params;

  double k = getTransitionBlendK( global_time );

  if ( k >= 1.0 )
    return params;

  return blendGaitParams( transition_from_params, params, k );
}

void GaitGenerator::setGaitTypeHard( DogGaitType type )
{
  params = makeGaitParams( type );
  transition_from_params = params;

  phase_addon_on_switch.fill( 0.0 );
  stance_hold_active.fill( false );

  switch_active = false;
}


void GaitGenerator::setGaitTypeSmooth(
  DogGaitType new_type,
  double global_time
)
{
  if ( params.gait_type == new_type )
    return;

  GaitParams old_phase_params = params;
  GaitParams old_geom_params  = getCurrentGeomParams( global_time );
  GaitParams new_params = makeGaitParams( new_type );

  GaitCommand zero_cmd;
  zero_cmd.vx       = 0.0;
  zero_cmd.vy       = 0.0;
  zero_cmd.yaw_rate = 0.0;

  for ( int i = 0; i < 4; ++i )
  {
    DogLegId leg_id = static_cast<DogLegId>( i );

    double old_addon = getCurrentPhaseAddon( leg_id, global_time );

    double old_phase = calcPhase(
      old_phase_params,
      leg_id,
      global_time,
      old_addon
    );

    GaitPhaseInfo old_info = decodePhase(
      old_phase_params,
      old_phase
    );

    Vector3 old_target = evalFootTargetByPhaseInfo(
      old_geom_params,
      leg_id,
      old_info,
      zero_cmd
    );

    double desired_new_phase = encodePhase(
      new_params,
      old_info
    );

    double canonical_new_phase = calcPhase(
      new_params,
      leg_id,
      global_time,
      0.0
    );

    phase_addon_on_switch[ i ] = wrapSigned01(
      desired_new_phase - canonical_new_phase
    );

    // If the foot was standing on the ground, do not let the new gait
    // pull it forward along the ground. Keep it locked until the new
    // stance trajectory catches this point from the correct side.
    if ( !old_info.is_swing )
    {
      stance_hold_pos[ i ]    = old_target;
      stance_hold_active[ i ] = true;
    }
    else
    {
      stance_hold_active[ i ] = false;
    }
  }

  transition_from_params = old_geom_params;
  params = new_params;

  switch_start_time = global_time;
  switch_active     = true;
}

// "Затухание": Тут phase_addon постепенно уходит в ноль.
// Значит, после перехода походка не остаётся в “искажённой” фазировке навсегда, а плавно приходит к нормальному TROT, WALK, GALLOP и так далее.
double GaitGenerator::getCurrentPhaseAddon(
  DogLegId leg_id,
  double global_time
) const
{
  if ( !switch_active )
    return 0.0;

  double t = getTransitionBlendK( global_time );

  if ( t <= 0.0 )
    return phase_addon_on_switch[ static_cast<int>( leg_id ) ];

  if ( t >= 1.0 )
    return 0.0;

  double k = 1.0 - t;//smooth01( t );

  return phase_addon_on_switch[ static_cast<int>( leg_id ) ] * k;
}



double GaitGenerator::smooth01( double t )
{
  if ( t < 0.0 ) t = 0.0;
  if ( t > 1.0 ) t = 1.0;

  return t * t * (3.0 - 2.0 * t);
}

double GaitGenerator::swingXProgress01( double t, double arrive_phase )
{
  if ( t < 0.0 ) t = 0.0;
  if ( t > 1.0 ) t = 1.0;

  if ( arrive_phase < 0.05 ) arrive_phase = 0.05;
  if ( arrive_phase > 1.0 )  arrive_phase = 1.0;

  if ( t >= arrive_phase )
    return 1.0;

  return smooth01( t / arrive_phase );
}

double GaitGenerator::parabola01( double t )
{
  // 0 -> 0, 0.5 -> 1, 1 -> 0
  return 4.0 * t * (1.0 - t);
}

double GaitGenerator::skewedBump01( double t, double peak_pos )
{
  if ( t < 0.0 ) t = 0.0;
  if ( t > 1.0 ) t = 1.0;

  if ( peak_pos < 0.05 ) peak_pos = 0.05;
  if ( peak_pos > 0.95 ) peak_pos = 0.95;

  if ( t < peak_pos )
  {
    double u = t / peak_pos;
    return smooth01( u );
  }
  else
  {
    double u = ( t - peak_pos ) / ( 1.0 - peak_pos );
    return 1.0 - smooth01( u );
  }
}

Vector3 GaitGenerator::lerpVector3( Vector3 const& a, Vector3 const& b, double t )
{
  return a * (1.0 - t) + b * t;
}

double GaitGenerator::getPhaseOffset(
  DogGaitType gait_type,
  DogLegId leg_id
)
{
  switch ( gait_type )
  {
  case DogGaitType::TROT:
  //case DogGaitType::GALLOP:
    switch ( leg_id )
    {
    case DogLegId::FrontLeft:  return 0.0;
    case DogLegId::RearRight:  return 0.0;
    case DogLegId::FrontRight: return 0.5;
    case DogLegId::RearLeft:   return 0.5;
    }
    break;

  case DogGaitType::CRAWL:
  case DogGaitType::WALK:
  case DogGaitType::GALLOP:
  default:
    switch ( leg_id )
    {
    case DogLegId::FrontLeft:  return 0.00;
    case DogLegId::RearRight:  return 0.25;
    case DogLegId::FrontRight: return 0.50;
    case DogLegId::RearLeft:   return 0.75;
    }
    break;
  }

  return 0.0;
}


double GaitGenerator::calcPhase(
  GaitParams const& p,
  DogLegId leg_id,
  double global_time,
  double phase_addon
)
{
  double base_phase = global_time / p.period;

  return wrap01(
    base_phase +
    getPhaseOffset( p.gait_type, leg_id ) +
    phase_addon
  );
}

double GaitGenerator::wrapSigned01( double x )
{
  x = fmod( x + 0.5, 1.0 );

  if ( x < 0.0 )
    x += 1.0;

  return x - 0.5;
}


GaitPhaseInfo GaitGenerator::decodePhase(
  GaitParams const& p,
  double phase
)
{
  GaitPhaseInfo info;

  if ( phase < p.duty_factor )
  {
    info.is_swing    = false;
    info.local_phase = phase / p.duty_factor;
  }
  else
  {
    info.is_swing    = true;
    info.local_phase = ( phase - p.duty_factor ) / ( 1.0 - p.duty_factor );
  }

  if ( info.local_phase < 0.0 ) info.local_phase = 0.0;
  if ( info.local_phase > 1.0 ) info.local_phase = 1.0;

  return info;
}

double GaitGenerator::encodePhase(
  GaitParams const& p,
  GaitPhaseInfo const& info
)
{
  double t = info.local_phase;

  if ( t < 0.0 ) t = 0.0;
  if ( t > 1.0 ) t = 1.0;

  if ( info.is_swing )
    return p.duty_factor + t * ( 1.0 - p.duty_factor );

  return t * p.duty_factor;
}

Vector3 GaitGenerator::getNeutralFootPos(
  GaitParams const& p,
  DogLegId leg_id
)
{
  Vector3 res;

  res.x = p.neutral_x;

  double side = 0.0;

  switch ( leg_id )
  {
  case DogLegId::FrontLeft:
  case DogLegId::RearLeft:
    side = +1.0;
    break;

  case DogLegId::FrontRight:
  case DogLegId::RearRight:
    side = -1.0;
    break;
  }

  res.y = p.neutral_y + side * p.lateral_offset;
  res.z = -p.body_height;

  return res;
}


Vector3 GaitGenerator::evalStance(
  GaitParams const& p,
  DogLegId leg_id,
  double local_phase,
  GaitCommand const& cmd
)
{
  Vector3 neutral = getNeutralFootPos( p, leg_id );

  double s = smooth01( local_phase );

  double step_x = p.step_length_x;
  double step_y = p.step_length_y;

  // TODO: привязать к cmd.vx/cmd.vy
  double x_front = neutral.x + 0.5 * step_x;
  double x_back  = neutral.x - 0.5 * step_x;

  double y_outer = neutral.y + 0.5 * step_y;
  double y_inner = neutral.y - 0.5 * step_y;

  Vector3 p0( x_front, y_outer, neutral.z );
  Vector3 p1( x_back,  y_inner, neutral.z );

  return lerpVector3( p0, p1, s );
}

Vector3 GaitGenerator::evalSwing(
  GaitParams const& p,
  DogLegId leg_id,
  double local_phase,
  GaitCommand const& cmd
)
{
  Vector3 neutral = getNeutralFootPos( p, leg_id );

  //double s = smooth01( local_phase );
  double t  = local_phase;
  double sx = swingXProgress01( t, p.swing_front_arrive_phase );

  double step_x = p.step_length_x;
  double step_y = p.step_length_y;

  double x_back  = neutral.x - 0.5 * step_x;
  double x_front = neutral.x + 0.5 * step_x;

  double y_inner = neutral.y - 0.5 * step_y;
  double y_outer = neutral.y + 0.5 * step_y;

  Vector3 p0( x_back,  y_inner, neutral.z );
  Vector3 p1( x_front, y_outer, neutral.z );

  Vector3 res = lerpVector3( p0, p1, sx );

  // Подъём стопы
  //res.z += p.step_height * parabola01( s );
  res.z += p.step_height * skewedBump01( t, p.swing_peak_pos );

  return res;
}


Vector3 GaitGenerator::getFootTarget(
  DogLegId leg_id,
  double global_time,
  GaitCommand const& cmd
) const
{
  GaitParams geom_params = getCurrentGeomParams( global_time );

  double phase_addon = getCurrentPhaseAddon( leg_id, global_time );

  double phase = calcPhase(
    params,
    leg_id,
    global_time,
    phase_addon
  );

  GaitPhaseInfo phase_info = decodePhase(
    params,
    phase
  );

  Vector3 raw_target = evalFootTargetByPhaseInfo(
    geom_params,
    leg_id,
    phase_info,
    cmd
  );

  return applyStanceHold(
    leg_id,
    phase_info,
    raw_target,
    cmd
  );
}

Vector3 GaitGenerator::applyStanceHold(
  DogLegId leg_id,
  GaitPhaseInfo const& phase_info,
  Vector3 const& raw_target,
  GaitCommand const& cmd
) const
{
  int index = static_cast<int>( leg_id );

  if ( !stance_hold_active[ index ] )
    return raw_target;

  // Once the leg has left stance, the hold is no longer needed.
  if ( phase_info.is_swing )
  {
    stance_hold_active[ index ] = false;
    return raw_target;
  }

  Vector3 hold_target = stance_hold_pos[ index ];

  // For forward walking, stance target should move backward in body frame,
  // i.e. x should not increase while the foot is on the ground.
  // If later you implement backward walking, this branch reverses the rule.
  bool is_backward_command = cmd.vx < -1e-6;

  if ( !is_backward_command )
  {
    if ( raw_target.x > hold_target.x )
      return hold_target;
  }
  else
  {
    if ( raw_target.x < hold_target.x )
      return hold_target;
  }

  // The new stance trajectory has caught the locked point from the correct side.
  // From this moment it may continue normally.
  stance_hold_active[ index ] = false;
  return raw_target;
}

Vector3 GaitGenerator::evalFootTargetByPhaseInfo(
  GaitParams const& geom_params,
  DogLegId leg_id,
  GaitPhaseInfo const& phase_info,
  GaitCommand const& cmd
)
{
  if ( phase_info.is_swing )
  {
    return evalSwing(
      geom_params,
      leg_id,
      phase_info.local_phase,
      cmd
    );
  }

  return evalStance(
    geom_params,
    leg_id,
    phase_info.local_phase,
    cmd
  );
}

Vector3 GaitGenerator::evalFootTarget(
  GaitParams const& p,
  DogLegId leg_id,
  double global_time,
  double phase_addon,
  GaitCommand const& cmd
)
{
  double phase = calcPhase(
    p,
    leg_id,
    global_time,
    phase_addon
  );

  if ( phase < p.duty_factor )
  {
    double local_phase = phase / p.duty_factor;

    return evalStance(
      p,
      leg_id,
      local_phase,
      cmd
    );
  } else
  {
    double local_phase = ( phase - p.duty_factor ) / ( 1.0 - p.duty_factor );

    return evalSwing(
      p,
      leg_id,
      local_phase,
      cmd
    );
  }
}

