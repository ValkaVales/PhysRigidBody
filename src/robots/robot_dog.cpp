#include "robot_dog.h"
#include <array>
#include <cmath>


RobotDog::RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode )
  : config ( config )

  , gait   ( DogGaitType::WALK1 )

  , moving_mode ( moving_mode )

  , leg_fl ( setup.leg_fl, this->config, this->config.leg_origin_fl_mm, this->config.front_knee )
  , leg_fr ( setup.leg_fr, this->config, this->config.leg_origin_fr_mm, this->config.front_knee )
  , leg_rl ( setup.leg_rl, this->config, this->config.leg_origin_rl_mm, this->config.rear_knee  )
  , leg_rr ( setup.leg_rr, this->config, this->config.leg_origin_rr_mm, this->config.rear_knee  )

  , simple_jump_controller ( leg_fl, leg_fr, leg_rl, leg_rr )

  , is_faulted ( false )
  , dt_sum_s ( 0.0 )
  , has_joint_offsets ( false )
{
  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets_rad[i] = 0.0f;
}

RobotDog::~RobotDog()
{
}

bool RobotDog::init()
{
  //DOG_LOG( "RobotDog::init()" );

  // The gait needs the leg pivots to rotate foot targets about the body centre (slope adaptation).
  // Origins are DESIGN-frame millimetres; the gait works in metres about the same origin,
  // and the body-attitude rotation only cares about the offsets between legs, so no CoM correction here.
  {
    std::array<Vector3, LEGS_COUNT> origins;
    origins[ (int)DogLegId::FrontLeft  ] = leg_fl.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::FrontRight ] = leg_fr.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::RearLeft   ] = leg_rl.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::RearRight  ] = leg_rr.legOriginBodyMm() / MILLIMETERS_IN_METER;
    gait.setLegOrigins( origins );
  }

  bool ok = true;
  if ( !leg_fl.init() ) ok = false;
  if ( !leg_fr.init() ) ok = false;
  if ( !leg_rl.init() ) ok = false;
  if ( !leg_rr.init() ) ok = false;

  if ( !ok )
  {
    DOG_LOG_ERR( "RobotDog::init(): at least one leg FAILED to arm -- disarming everything" );
    disarmAllLegs();
    is_faulted = true;
    return false;
  }

#if 0
  RobotDog_Leg::HipZeroCalibParams hp;
  //hp.q1_at_mid_deg     = 15.0f;   // <- insert after the measuring pass
  //hp.expected_span_deg = 150.0f;  // <- and this too

  if ( !leg_fl.calibrateHipZero( hp ) )
  {
    DOG_LOG_ERR( "RobotDog::init(): hip zero calibration FAILED -- not moving anywhere" );
    disarmAllLegs();
    is_faulted = true;
    return false;
  }

  // One-time, on a stand, to remove expected_span_deg and the new addon:
  RobotDog_Leg::ShinZeroCalibParams p;
  p.expected_span_deg  = 0.0f;   // first, measuring run
  p.max_zero_shift_deg = 0.0f;

  if ( !leg_fl.calibrateShinZero( p ) )
  {
    DOG_LOG_ERR( "RobotDog::init(): shin zero calibration FAILED -- not moving anywhere" );
    disarmAllLegs();
    is_faulted = true;
    return false;
  }
#endif

#if 0
  // Free moving leg
  RobotDog_Leg::FreeJogParams jog;
  leg_fl.jogFree( jog );
  return true;
#endif

  // Standard start: slowly to the zero position, already in the tested coordinate system.
  // homeAbduction() still needs a reliable output reference before q0 can be considered absolute across power cycles.

  RobotDog_Leg* legs[] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };
  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0f, 0.0f, 0.0f );

  for ( RobotDog_Leg* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    if ( !leg->motors().moveToJointAnglesSlowly( zero_q, 100.0f ) )
    {
      DOG_LOG_ERR( "RobotDog::init(): failed to reach the startup pose" );
      disarmAllLegs();
      is_faulted = true;
      return false;
    }

    if ( !leg->setMaxLimits( 10.0f ) )
    {
      DOG_LOG_ERR( "RobotDog::init(): failed to restore run limits" );
      disarmAllLegs();
      is_faulted = true;
      return false;
    }
  }

  //
  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
  {
    if ( !initSimpleJump() )
    {
      disarmAllLegs();
      is_faulted = true;
      return false;
    }
  }

  return true;
}

void RobotDog::disarmAllLegs()
{
  leg_fl.motors().disarm();
  leg_fr.motors().disarm();
  leg_rl.motors().disarm();
  leg_rr.motors().disarm();
}

double RobotDog::dtSum() const // in seconds
{
  return dt_sum_s;
}

// The controller's OWN time base: the sum of every dt it has been stepped with.
//
// It used to be dogTimeSeconds(), which on PC reads a single GLOBAL SimClock.
// That tied the gait phase to a clock nobody in this class owns, with two consequences that only matter for RL:
//   - an episode reset could not rewind the phase, so every episode started somewhere else in the step cycle for reasons invisible to the learner;
//   - several robots could not be stepped independently, which rules out parallel environments - the single biggest lever on how long a training run takes.
// 
// Accumulating dt is also strictly better on stm32: monotonic, no wraparound, no shared state.
double RobotDog::myGlobalTime() const // in seconds
{
  //return dogTimeSeconds();
  return dt_sum_s;
}

void RobotDog::reset( double start_time_s )
{
  is_faulted = false;
  dt_sum_s   = start_time_s;

  gait_command = GaitCommand();
  gait.reset();

  clearJointOffsets();

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
    initSimpleJump();
}

void RobotDog::setJointOffsetsRad( Real const* offsets_rad, int joints_count )
{
  ZgAssertRelease( joints_count == JOINTS_COUNT );

  if ( !offsets_rad )
  {
    for ( int i = 0; i < JOINTS_COUNT; ++i )
      joint_offsets_rad[i] = 0.0f;

    has_joint_offsets = false;
    return;
  }

  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets_rad[i] = offsets_rad[i];

  has_joint_offsets = true;
}

void RobotDog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();
  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::setGaitTypeHard( DogGaitType type )
{
  gait.reset( type );
}

void RobotDog::setGaitParams( GaitParams const& params )
{
  double time = myGlobalTime();
  gait.setParamsSmooth( params, time );
}

// Inverse kinematics, then the residual correction, then a clamp to the joint limits.
//
// The clamp is not optional:
// setJointAnglesRad() asserts on an out-of-limits pose and, in a release build, returns false - which the caller below turns into disarm + is_faulted.
// A policy that once asks for 0.001 rad past a limit would permanently kill the robot mid-episode.
bool RobotDog::moveFootWithOffsets( RobotDog_Leg& leg, Vector3 const& target_local_pos_m, int leg_index )
{
  if ( !leg.isActive() )
    return true;

  phys::JointAngles q;
  if ( !leg.calcJointAnglesForReachableFootTarget( target_local_pos_m, q ) )
    return false;

  Real const* off = joint_offsets_rad + leg_index * JOINTS_IN_ONE_LEG;

  q.q0 += off[0];
  q.q1 += off[1];
  q.q2 += off[2];

  leg.kinematics().clampToLimits( q );

  return leg.setJointAnglesRad( q );
}

void RobotDog::updateController( Real dt )
{
  if ( is_faulted )
    return;

  if ( !std::isfinite( dt ) || dt <= 0.0f )
  {
    DOG_LOG_ERR( "RobotDog::updateController(): invalid dt %0.7f", dt );
    disarmAllLegs();
    is_faulted = true;
    return;
  }

  dt_sum_s += static_cast<double>(dt);
  double time = myGlobalTime();

  GaitCommand const& cmd = gait_command;

  switch ( moving_mode )
  {
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints(); // only one leg moving
    break;
  case RobotMovingMode::SIMPLE_JUMPING:
    if ( !simple_jump_controller.updateSimpleJump( time ) )
    {
      DOG_LOG_ERR( "RobotDog: jump controller failed -- disarming" );
      disarmAllLegs();
      is_faulted = true;
      return;
    }
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    {
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    bool commands_ok = true;

    if ( !has_joint_offsets )
    {
      // Reachable variant: a gait target beyond the leg's reach stretches the leg instead of disarming the robot.
      if ( !leg_fl.moveFootToReachable( p_fl ) ) commands_ok = false;
      if ( !leg_fr.moveFootToReachable( p_fr ) ) commands_ok = false;
      if ( !leg_rl.moveFootToReachable( p_rl ) ) commands_ok = false;
      if ( !leg_rr.moveFootToReachable( p_rr ) ) commands_ok = false;
    } else
    {
      if ( !moveFootWithOffsets( leg_fl, p_fl, 0 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_fr, p_fr, 1 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_rl, p_rl, 2 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_rr, p_rr, 3 ) ) commands_ok = false;
    }

    if ( !commands_ok )
    {
      DOG_LOG_ERR( "RobotDog: gait command failed -- disarming" );
      disarmAllLegs();
      is_faulted = true;
      return;
    }
    }
    break;
  }

  // Steps the simulated motors; a NO-OP on stm32 - the real motors run by themselves.
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );
}

enum class JumpProfile
{
  SMALL_JUMP,
  AVERAGE_JUMP,
  AVERAGE2_JUMP,
  BIG_JUMP
};

bool RobotDog::initSimpleJump()
{
  DOG_LOG( "RobotDog::initSimpleJump()" );

  SimpleJumpParams jump;
  jump.stand_pos = Vector3( 0.0f, 0.0f, -0.3f );

  JumpProfile jump_profile = JumpProfile::SMALL_JUMP;
  //JumpProfile jump_profile = JumpProfile::AVERAGE_JUMP;
  //JumpProfile jump_profile = JumpProfile::AVERAGE2_JUMP;
  //JumpProfile jump_profile = JumpProfile::BIG_JUMP;

  switch ( jump_profile )
  {
  case JumpProfile::SMALL_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 405 );
    jump.tuck       .set(  0.070f, 220 );
    jump.before_land.set(  0.020f, 300 );
    jump.land       .set(  0.000f, 100 );
    jump.recover    .set(  0.000f, 100 );
    break;

  case JumpProfile::AVERAGE_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 300 );
    jump.tuck       .set(  0.080f,  80 );
    jump.before_land.set( -0.020f,  80 );
    jump.land       .set(  0.070f, 150 );
    jump.recover    .set(  0.000f, 700 );
    break;

  case JumpProfile::AVERAGE2_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 200 );
    jump.tuck       .set(  0.080f,  80 );
    jump.before_land.set( -0.020f, 110 );
    jump.land       .set(  0.070f, 200 );
    jump.recover    .set(  0.000f, 700 );
    break;

  case JumpProfile::BIG_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 150 );
    jump.tuck       .set(  0.096f, 100 );
    jump.before_land.set( -0.020f, 140 );
    jump.land       .set(  0.070f, 300 );
    jump.recover    .set(  0.000f, 700 );
    break;
  }

  jump.prepare_timeout_ms = 4000;
  jump.arrival_timeout_ms = 1600;
  jump.target_tolerance_m = 0.006f;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
  {
    DOG_LOG_ERR( "startSimpleJump() FAILED" );
    return false;
  }

  return true;
}
