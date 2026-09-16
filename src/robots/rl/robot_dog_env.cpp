#include "robot_dog_env.h"

#include <zygo/random/random.h>
#include <zygo/math/common/scalar.h>
#include <cmath>


namespace dogrl {

namespace
{
  const DogLegId LEGS[4] =
  {
      DogLegId::FrontLeft
    , DogLegId::FrontRight
    , DogLegId::RearLeft
    , DogLegId::RearRight
  };
}


RewardWeights::RewardWeights()
  : velocity_tracking ( (Real)1.5 )
  , velocity_sigma    ( (Real)0.15 )
  , lateral_velocity  ( (Real)1.0 )
  , yaw_rate          ( (Real)0.5 )
  , orientation       ( (Real)2.0 )
  , body_height       ( (Real)5.0 )
  , torque            ( (Real)2.0e-4 )
  , joint_velocity    ( (Real)1.0e-3 )
  , action_rate       ( (Real)0.05 )
  , action_magnitude  ( (Real)0.02 )
  , alive             ( (Real)0.5 )
  , termination       ( (Real)5.0 )
{
}

char const* slopeSourceName( SlopeSource s )
{
  switch ( s )
  {
  case SlopeSource::NONE:         return "none";
  case SlopeSource::GROUND_TRUTH: return "ground truth";
  case SlopeSource::ESTIMATED:    return "estimated";
  default:                        return "?";
  }
}

RobotDogEnvConfig::RobotDogEnvConfig()
  : physics_dt                ( (Real)0.004 )
  , physics_steps_per_control ( 5 )   // -> a 50 Hz policy
  , episode_time_s            ( (Real)60.0 ) // 3000 control steps: 20 s is too short to tell
                                            // "holds up" from "has not fallen yet"

  , solver_type               ( phys::SolverType::SEQUENTIAL_IMPULSES )
  , solver_substeps           ( 5 )
  , solver_velocity_iterations( 30 )
  , gait                      ( DogGaitType::WALK1 )
  , moving_mode               ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  , action_scale_rad          ( (Real)0.15 )
  , stance_width_base_m       ( (Real)0.03 )
  , stance_width_scale_m      ( (Real)0.05 )
  , action_delay_steps        ( 1 )
  , terrain_size_m            ( (Real)24.0 )
  , terrain_cell_m            ( (Real)0.04 )
  , terrain_type              ( phys::TerrainType::MIXED )
  , difficulty                ( REAL_ZERO )
  , new_terrain_each_episode  ( true )
  , friction_min              ( (Real)0.6 )
  , friction_max              ( (Real)1.0 )
  , contact_flip_probability  ( (Real)0.05 )
  , randomize_start_phase     ( true )
  , slope_source              ( SlopeSource::ESTIMATED )
  , slope_filter_tau_s        ( (Real)0.3 )
  , min_trunk_clearance_m     ( REAL_ZERO )
  , max_tilt_cos              ( (Real)0.5 )
{
  command.vx = (Real)0.1;
  command.vy = REAL_ZERO;
  command.yaw_rate = REAL_ZERO;
}

RewardTerms::RewardTerms()
  : velocity          ( REAL_ZERO )
  , lateral           ( REAL_ZERO )
  , yaw               ( REAL_ZERO )
  , orientation       ( REAL_ZERO )
  , height            ( REAL_ZERO )
  , torque            ( REAL_ZERO )
  , joint_velocity    ( REAL_ZERO )
  , action_rate       ( REAL_ZERO )
  , action_magnitude  ( REAL_ZERO )
  , alive             ( REAL_ZERO )
  , termination       ( REAL_ZERO )
  , total             ( REAL_ZERO )
{
}

RobotDogEnvInfo::RobotDogEnvInfo()
  : forward_velocity   ( REAL_ZERO )
  , lateral_velocity   ( REAL_ZERO )
  , yaw_rate           ( REAL_ZERO )
  , body_height        ( REAL_ZERO )
  , tilt_cos           ( REAL_ONE )
  , torque_sq_sum      ( REAL_ZERO )
  , distance_travelled ( REAL_ZERO )
  , contacts_count     ( 0 )
  , trunk_clearance    ( REAL_ONE )
  , ground_tilt_cos    ( REAL_ONE )
  , fell               ( false )
  , termination_reason ( nullptr )
{
}


// ------------------------------------------------------------------------------------- Construction
RobotDogEnv::RobotDogEnv( RobotDogEnvConfig const& config )
  : config            ( config )
  , has_initial_state ( false )
  , episode_index     ( 0 )
  , terrain_seed_base ( 0x5EED0000ull )
  , step_in_episode   ( 0 )
  , episode_start_x   ( REAL_ZERO )
  , slope_pitch_filtered ( REAL_ZERO )
  , slope_roll_filtered  ( REAL_ZERO )
  , slope_pitch_true     ( REAL_ZERO )
  , slope_roll_true      ( REAL_ZERO )
  , residual_enabled  ( true )
{
  prev_action   .assign( ACTION_SIZE, REAL_ZERO );
  joint_offsets .assign( JOINTS_COUNT, REAL_ZERO );

  const int delay = ( config.action_delay_steps > 0 ) ? config.action_delay_steps : 0;
  pending_actions.assign( (size_t)delay * ACTION_SIZE, REAL_ZERO );

  for ( int i = 0; i < 4; ++i )
    contact_flags[i] = REAL_ZERO;

  buildWorld();
}

RobotDogEnv::~RobotDogEnv()
{
  // Destruction order matters: the robot holds pointers into the world, the world holds a pointer to the terrain.
  // unique_ptr members are destroyed in reverse declaration order, which is terrain last - exactly wrong. Release them explicitly.
  dog.reset();
  world.reset();
  terrain.reset();
}

int RobotDogEnv::maxStepsInEpisode() const
{
  const Real control_dt = config.physics_dt * (Real)config.physics_steps_per_control;
  return (int)( config.episode_time_s / control_dt );
}

void RobotDogEnv::rebuildTerrain( u64 seed )
{
  phys::TerrainParams tp = phys::TerrainParams::byType( config.terrain_type, config.difficulty, seed );

  if ( !terrain )
  {
    terrain.reset( new phys::HeightField(
        -0.5 * (double)config.terrain_size_m
      , -0.5 * (double)config.terrain_size_m
      , (double)config.terrain_cell_m
      , (int)( config.terrain_size_m / config.terrain_cell_m ) + 1
      , (int)( config.terrain_size_m / config.terrain_cell_m ) + 1
      , 0.0 ) );
  }

  phys::generateTerrain( *terrain, tp );
}

void RobotDogEnv::buildWorld()
{
  // The reset snapshot is taken on FLAT ground, whatever terrain is configured.
  // The robot settles into a clean standing pose; the configured terrain (with its flat spawn disc, exactly where the robot stands) replaces the field afterwards.
  // 
  // Settling on the real terrain was a mistake:
  // on a 9 degree descent the gait had already started to fall by the time the snapshot was taken, so every episode began mid-collapse.
  {
    phys::TerrainParams flat;
    flat.seed = terrain_seed_base;

    terrain.reset( new phys::HeightField(
        -0.5 * (double)config.terrain_size_m
      , -0.5 * (double)config.terrain_size_m
      , (double)config.terrain_cell_m
      , (int)( config.terrain_size_m / config.terrain_cell_m ) + 1
      , (int)( config.terrain_size_m / config.terrain_cell_m ) + 1
      , 0.0 ) );

    phys::generateTerrain( *terrain, flat );
  }

  world.reset( new phys::PhysicsWorld( terrain.get() ) );
  world->setGravity( Vector3( 0, 0, -9.81 ) );
  world->setFrictionMu( (double)( ( config.friction_min + config.friction_max ) * REAL_HALF ) );
  world->setSubsteps( config.solver_substeps );
  world->setVelocityIterations( config.solver_velocity_iterations );
  world->setSolverType( config.solver_type );

  dog.reset( new RobotDogSim( world.get(), dog_config, config.moving_mode, true ) );
  dog->init();
  dog->controller().setGaitTypeHard( config.gait );
  dog->controller().setGaitCommand( config.command );

  // Let the robot settle onto the ground before the snapshot is taken, otherwise every episode starts with the transient of the legs taking up the load -
  // which the policy would have to learn to ride out, over and over, for no reason.
  const Real dt = config.physics_dt;

  const int settle_steps = (int)( (Real)1.0 / dt );

  // No ground probing while settling: the robot starts from its design pose, far from where the gait wants the feet,
  // and a probing foot that is in the air on the way there dives - the snapshot then holds a robot tilted 40 degrees on unevenly extended legs.
  GaitGenerator& gg = dog->controller().gaitGenerator();
  const Real saved_probe_rate = gg.probeRate();
  gg.setGroundProbing( REAL_ZERO, gg.probeMax(), gg.probePress() );

  for ( int i = 0; i < settle_steps; ++i )
  {
    // The gait must see real contacts while settling, or its ground probing (which lowers any stance foot that reports no contact)
    // would drive all four legs 8 cm into the floor and the snapshot would be of a squatting robot.
    if ( i % config.physics_steps_per_control == 0 )
    {
      updateContactFlags();

      bool contact[4];
      for ( int l = 0; l < 4; ++l )
        contact[l] = contact_flags[l] > REAL_HALF;

      dog->controller().gaitGenerator().setFootContacts( contact );
    }

    dog->updateController( dt );
    world->processTick( (double)dt );
  }

  gg.setGroundProbing( saved_probe_rate, gg.probeMax(), gg.probePress() );

  // The snapshot is the settled pose. The controller clock is rewound separately in reset().
  world->saveState( initial_state );
  has_initial_state = true;

  // Now the terrain that was actually asked for.
  rebuildTerrain( terrain_seed_base );
}


// ------------------------------------------------------------------------------------- Reset
void RobotDogEnv::reset( Real* out_obs )
{
  ++episode_index;

  if ( config.new_terrain_each_episode )
  {
    // A new terrain under a restored robot is safe only because TerrainParams keeps a flat disc around the origin - see flat_start_radius.
    // Without it the robot would be restored into whatever the new ground happens to be at its feet, sometimes several centimetres inside it.
    rebuildTerrain( terrain_seed_base + episode_index );
  }

  world->setFrictionMu( (double)Random::rand( config.friction_min, config.friction_max ) );

  world->restoreState( initial_state );

  Real start_time = REAL_ZERO;

  if ( config.randomize_start_phase )
  {
    GaitParams const p = GaitGenerator::makeGaitParams( config.gait );
    start_time = Random::rand( REAL_ZERO, p.period );
  }

  dog->reset( (double)start_time );
  dog->controller().setGaitTypeHard( config.gait );
  dog->controller().setGaitCommand( config.command );

  for ( int i = 0; i < ACTION_SIZE; ++i )
    prev_action[i]   = REAL_ZERO;

  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets[i] = REAL_ZERO;

  for ( size_t i = 0; i < pending_actions.size(); ++i )
    pending_actions[i] = REAL_ZERO;

  dog->controller().clearJointOffsets();
  dog->controller().gaitGenerator().setTerrainSlope( REAL_ZERO, REAL_ZERO );

  terrain_estimator.reset();

  step_in_episode = 0;

  prev_trunk_pos  = dog->trunk().centerOfMassPos();
  episode_start_x = prev_trunk_pos.x;

  last_info = RobotDogEnvInfo();

  updateContactFlags();

  // Seed the slope with what is under the feet RIGHT NOW, without the smoothing ramp.
  // Ramping from zero takes ~1 s, and on a 9 degree descent the unadapted stance has already fallen by then - the very first leg lift is what tips it.
  // In ESTIMATED mode the four standing feet are four touchdown points and give a plane immediately.
  {
    const Real tau = config.slope_filter_tau_s;
    config.slope_filter_tau_s = REAL_ZERO;
    updateSlope();
    config.slope_filter_tau_s = tau;
  }

  fillObservation( out_obs );
}


// ------------------------------------------------------------------------------------- Step
rl::StepResult RobotDogEnv::step( Real const* action, Real* out_obs )
{
  rl::StepResult res;

  // ----------------------------------------------------------------------------------- Action latency
  // The action that reaches the motors is the one decided N control steps ago.
  // On hardware the CAN round trip plus the servo's own loop is one to two control periods;
  // a policy trained without that delay learns a gain that is stable only because it has perfect timing, and enters a limit cycle the moment it meets the real bus.
  std::vector<Real> applied( ACTION_SIZE );

  if ( pending_actions.empty() )
  {
    for ( int i = 0; i < ACTION_SIZE; ++i )
      applied[i] = action[i];
  } else
  {
    for ( int i = 0; i < ACTION_SIZE; ++i )
      applied[i] = pending_actions[i];

    // shift the delay line
    const size_t n = pending_actions.size();
    for ( size_t i = 0; i + ACTION_SIZE < n; ++i )
      pending_actions[i] = pending_actions[i + ACTION_SIZE];

    for ( int i = 0; i < ACTION_SIZE; ++i )
      pending_actions[n - ACTION_SIZE + (size_t)i] = action[i];
  }

  if ( residual_enabled )
  {
    for ( int i = 0; i < JOINTS_COUNT; ++i )
      joint_offsets[i] = applied[i] * config.action_scale_rad;

    dog->controller().setJointOffsetsRad( joint_offsets.data(), JOINTS_COUNT );
    dog->controller().gaitGenerator().setStanceWidthOffset( config.stance_width_base_m + applied[STANCE_WIDTH_ACTION] * config.stance_width_scale_m );
  } else
  {
    dog->controller().gaitGenerator().setStanceWidthOffset( config.stance_width_base_m );
  }

  updateSlope();

  {
    bool contact[4];
    for ( int l = 0; l < 4; ++l )
      contact[l] = contact_flags[l] > REAL_HALF;

    dog->controller().gaitGenerator().setFootContacts( contact );
  }

  // ----------------------------------------------------------------------------------- Simulate
  const Vector3 pos_before = dog->trunk().centerOfMassPos();
  const Real dt = config.physics_dt;

  Real torque_sq = REAL_ZERO;

  for ( int i = 0; i < config.physics_steps_per_control; ++i )
  {
    dog->updateController( dt );
    world->processTick( (double)dt );

    torque_sq += sumJointTorquesSquared();
  }

  torque_sq /= (Real)config.physics_steps_per_control;

  ++step_in_episode;

  // ----------------------------------------------------------------------------------- Measure
  phys::RigidBody const& trunk = dog->trunk();

  const Vector3 vel_body = trunk.worldVectorToLocal( trunk.linearSpeed() );
  const Vector3 ang_body = trunk.worldVectorToLocal( trunk.angularSpeed() );
  const Vector3 up_world = trunk.localDirToWorld( Vector3( 0, 0, 1 ) );

  last_info.forward_velocity   = vel_body.x;
  last_info.lateral_velocity   = vel_body.y;
  last_info.yaw_rate           = ang_body.z;
  last_info.tilt_cos           = up_world.z;
  last_info.torque_sq_sum      = torque_sq;
  last_info.body_height        = trunk.centerOfMassPos().z - groundHeightUnderTrunk();
  last_info.distance_travelled = trunk.centerOfMassPos().x - episode_start_x;

  updateContactFlags();

  // ----------------------------------------------------------------------------------- Termination
  measureTrunkAgainstGround( last_info.trunk_clearance, last_info.ground_tilt_cos );

  last_info.termination_reason = nullptr;

  if ( last_info.trunk_clearance < config.min_trunk_clearance_m )
    last_info.termination_reason = "trunk on the ground";
  else if ( last_info.ground_tilt_cos < config.max_tilt_cos )
    last_info.termination_reason = "tilted over";
  else if ( dog->controller().isFaulted() )
    last_info.termination_reason = "controller fault";

  const bool fell = (last_info.termination_reason != nullptr);

  if ( fell )
    last_termination_reason = last_info.termination_reason;

  last_info.fell = fell;

  res.terminated = fell;
  res.truncated  = ( !fell && step_in_episode >= maxStepsInEpisode() );
  res.reward     = computeReward( action, fell );

  for ( int i = 0; i < ACTION_SIZE; ++i )
    prev_action[i] = action[i];

  prev_trunk_pos = pos_before;

  fillObservation( out_obs );

  return res;
}


// ------------------------------------------------------------------------------------- Reward
Real RobotDogEnv::computeReward( Real const* action, bool terminated )
{
  RewardWeights const& w = config.reward;
  RewardTerms& t = last_info.reward;

  t = RewardTerms();

  // Forward-speed tracking as a bell curve rather than a linear term.
  // A linear reward for speed pays for ever more speed, and the cheapest way to earn it is a dive that ends the episode.
  const Real ve = last_info.forward_velocity - config.command.vx;
  t.velocity = w.velocity_tracking * std::exp( -( ve * ve ) / ( w.velocity_sigma * w.velocity_sigma ) );

  t.lateral = -w.lateral_velocity * sqr( last_info.lateral_velocity - config.command.vy );
  t.yaw     = -w.yaw_rate         * sqr( last_info.yaw_rate - config.command.yaw_rate );

  // Tilt: how far the trunk's up axis has fallen away from vertical.
  t.orientation = -w.orientation * sqr( REAL_ONE - last_info.tilt_cos );

  GaitParams const p = dog->controller().gaitGenerator().targetParams();
  t.height = -w.body_height * sqr( last_info.body_height - p.body_height );

  t.torque = -w.torque * last_info.torque_sq_sum;

  Real joint_vel_sq = REAL_ZERO;
  {
    Real angles[JOINTS_COUNT];
    Real vels  [JOINTS_COUNT];
    readJointState( angles, vels );

    for ( int i = 0; i < JOINTS_COUNT; ++i )
      joint_vel_sq += vels[i] * vels[i];
  }
  t.joint_velocity = -w.joint_velocity * joint_vel_sq;

  Real action_rate_sq = REAL_ZERO;
  Real action_sq      = REAL_ZERO;

  for ( int i = 0; i < ACTION_SIZE; ++i )
    action_rate_sq += sqr( action[i] - prev_action[i] );

  // The magnitude penalty is for the joint RESIDUALS only - "stay near the hand-written gait". The stance width is a legitimate
  // setting of the gait, not a correction of it; a penalty on holding it would teach exactly "never go wide". Its cost is real anyway:
  // wider feet load the abduction joints more, and the torque term already sees that. Its RATE is penalized with the rest.
  for ( int i = 0; i < JOINTS_COUNT; ++i )
    action_sq      += sqr( action[i] );

  t.action_rate      = -w.action_rate      * action_rate_sq;
  t.action_magnitude = -w.action_magnitude * action_sq;

  t.alive = w.alive;

  if ( terminated )
    t.termination = -w.termination;

  t.total = t.velocity + t.lateral + t.yaw + t.orientation + t.height
          + t.torque + t.joint_velocity + t.action_rate + t.action_magnitude
          + t.alive + t.termination;

  return t.total;
}


// ------------------------------------------------------------------------------------- Slope
void RobotDogEnv::trueSlopeUnderTrunk( Real& pitch, Real& roll ) const
{
  phys::RigidBody const& trunk = dog->trunk();
  Vector3 const& p = trunk.centerOfMassPos();

  // Central differences over roughly a body length, so bumps smaller than the robot average out
  // the same way the foot-based estimate averages them.
  const Real d = (Real)0.25;

  const Real gx = (Real)( terrain->heightAt( p.x + d, p.y ) - terrain->heightAt( p.x - d, p.y ) ) / ( 2 * d );
  const Real gy = (Real)( terrain->heightAt( p.x, p.y + d ) - terrain->heightAt( p.x, p.y - d ) ) / ( 2 * d );

  Vector3 fwd = trunk.localDirToWorld( Vector3( 1, 0, 0 ) );
  fwd.z = REAL_ZERO;

  const Real len = std::sqrt( fwd.x * fwd.x + fwd.y * fwd.y );
  if ( len > (Real)1e-6 ) { fwd.x /= len; fwd.y /= len; } else { fwd.x = REAL_ONE; fwd.y = REAL_ZERO; }

  pitch = std::atan( gx * fwd.x + gy * fwd.y );
  roll  = std::atan( gx * ( -fwd.y ) + gy * fwd.x );
}

void RobotDogEnv::updateSlope()
{
  trueSlopeUnderTrunk( slope_pitch_true, slope_roll_true );

  Real pitch = REAL_ZERO;
  Real roll  = REAL_ZERO;

  switch ( config.slope_source )
  {
  case SlopeSource::GROUND_TRUTH:
    pitch = slope_pitch_true;
    roll  = slope_roll_true;
    break;

  case SlopeSource::ESTIMATED:
  {
    Vector3 feet[4];
    bool    contact[4];

    for ( int l = 0; l < 4; ++l )
    {
      if ( !dog->footWorldPos( LEGS[l], feet[l] ) )
        feet[l] = Vector3( 0, 0, 0 );

      contact[l] = contact_flags[l] > REAL_HALF;
    }

    terrain_estimator.update( feet, contact );

    Vector3 fwd = dog->trunk().localDirToWorld( Vector3( 1, 0, 0 ) );
    fwd.z = REAL_ZERO;

    terrain_estimator.slopeInBodyFrame( fwd, pitch, roll );
    break;
  }

  default:
    break;
  }

  // Exponential smoothing: a plane fit jumps every time a point enters the window, and the gait must not.
  const Real control_dt = config.physics_dt * (Real)config.physics_steps_per_control;
  const Real k = ( config.slope_filter_tau_s > REAL_ZERO )
               ? ( REAL_ONE - std::exp( -control_dt / config.slope_filter_tau_s ) )
               : REAL_ONE;

  slope_pitch_filtered += k * ( pitch - slope_pitch_filtered );
  slope_roll_filtered  += k * ( roll  - slope_roll_filtered  );

  dog->controller().gaitGenerator().setTerrainSlope( slope_pitch_filtered, slope_roll_filtered );
}


// ------------------------------------------------------------------------------------- Observation
void RobotDogEnv::readJointState( Real* out_angles, Real* out_velocities ) const
{
  for ( int l = 0; l < 4; ++l )
  {
    RobotDog_Leg const& leg = dog->legOf( LEGS[l] );

    LegActuators& motors = const_cast<RobotDog_Leg&>( leg ).motors();

    MotorJointController const& m0 = motors.abduction();
    MotorJointController const& m1 = motors.hip();
    MotorJointController const& m2 = motors.knee();

    out_angles[l * 3 + 0] = m0.curPosRad();
    out_angles[l * 3 + 1] = m1.curPosRad();
    out_angles[l * 3 + 2] = m2.curPosRad();

    out_velocities[l * 3 + 0] = m0.curVelocityRad();
    out_velocities[l * 3 + 1] = m1.curVelocityRad();
    out_velocities[l * 3 + 2] = m2.curVelocityRad();
  }
}

Real RobotDogEnv::sumJointTorquesSquared() const
{
  Real sum = REAL_ZERO;

  for ( int l = 0; l < 4; ++l )
  {
    RobotDog_Leg& leg = const_cast<RobotDog_Leg&>( dog->legOf( LEGS[l] ) );

    sum += sqr( (Real)leg.motors().abduction().hinge().motorTorque() );
    sum += sqr( (Real)leg.motors().hip()      .hinge().motorTorque() );
    sum += sqr( (Real)leg.motors().knee()     .hinge().motorTorque() );
  }

  return sum;
}

void RobotDogEnv::measureTrunkAgainstGround( Real& out_clearance, Real& out_ground_tilt_cos ) const
{
  phys::RigidBody const& trunk = dog->trunk();

  const DogLegId legs[4] = { DogLegId::FrontLeft, DogLegId::FrontRight, DogLegId::RearLeft, DogLegId::RearRight };

  // The simulated trunk (RobotDogSim::createTrunk): a 500 x 220 x 20 mm plate centred on the leg origins' height, and one
  // 110 mm-radius shoulder motor housing per leg along the body X axis, from 50 to 127 mm INWARD of the leg origin.
  // The design-frame -> trunk-local shift is taken from one leg origin, so this follows the model if the COM moves.
  const Vector3 design_to_local = dog->legOriginLocal( DogLegId::FrontLeft ) - dog_config.leg_origin_fl_mm / MILLIMETERS_IN_METER;
  const Vector3 plate_center    = Vector3( 0, 0, (Real)0.400 ) + design_to_local;

  Real clearance = (Real)1e9;

  auto consider = [&]( Vector3 const& p_world )
  {
    const Real c = (Real)( p_world.z - terrain->heightAt( p_world.x, p_world.y ) );
    if ( c < clearance )
      clearance = c;
  };

  // plate: the four bottom corners
  for ( int sx = -1; sx <= 1; sx += 2 )
    for ( int sy = -1; sy <= 1; sy += 2 )
      consider( trunk.localPointToWorld( plate_center + Vector3( (Real)0.250 * sx, (Real)0.110 * sy, (Real)-0.010 ) ) );

  // housings: the lowest point of each end circle
  const Vector3 axis_world = trunk.localDirToWorld( Vector3( 1, 0, 0 ) );
  Vector3 down_perp = Vector3( 0, 0, -1 ) - axis_world * ( -axis_world.z ); // world down, minus its component along the axis
  const Real down_len = down_perp.length();

  Vector3 hip_ground[4];

  for ( int l = 0; l < 4; ++l )
  {
    const Vector3 origin = dog->legOriginLocal( legs[l] );
    const Real inward = ( l < 2 ) ? (Real)-1 : REAL_ONE; // front housings extend backwards, rear ones forwards

    if ( down_len > (Real)1e-6 )
    {
      const Vector3 drop = down_perp * ( (Real)0.110 / down_len );

      consider( trunk.localPointToWorld( origin + Vector3( inward * (Real)0.050, 0, 0 ) ) + drop );
      consider( trunk.localPointToWorld( origin + Vector3( inward * (Real)0.127, 0, 0 ) ) + drop );
    }

    const Vector3 hip = trunk.localPointToWorld( origin );
    hip_ground[l] = Vector3( hip.x, hip.y, (Real)terrain->heightAt( hip.x, hip.y ) );
  }

  out_clearance = clearance;

  // The ground the robot stands on: the plane through the ground points under the four hips (diagonals FL-RR and FR-RL).
  Vector3 n = ( hip_ground[1] - hip_ground[2] ).crossProduct( hip_ground[0] - hip_ground[3] );
  if ( n.z < REAL_ZERO )
    n = -n;

  const Real n_len = n.length();
  const Vector3 up_trunk = trunk.localDirToWorld( Vector3( 0, 0, 1 ) );

  out_ground_tilt_cos = ( n_len > (Real)1e-9 ) ? (Real)( up_trunk * n / n_len ) : up_trunk.z;
}

Real RobotDogEnv::groundHeightUnderTrunk() const
{
  Vector3 const& p = dog->trunk().centerOfMassPos();
  return (Real)terrain->heightAt( p.x, p.y );
}

void RobotDogEnv::updateContactFlags()
{
  const Real foot_radius = dog_config.foot_radius_mm / MILLIMETERS_IN_METER;
  const Real margin      = (Real)0.01;

  int count = 0;

  for ( int l = 0; l < 4; ++l )
  {
    Vector3 foot;

    Real flag = REAL_ZERO;

    if ( dog->footWorldPos( LEGS[l], foot ) )
    {
      const Real ground = (Real)terrain->heightAt( foot.x, foot.y );

      if ( foot.z - ground <= foot_radius + margin )
        flag = REAL_ONE;
    }

    // Deliberate sensor noise - see the note in the header.
    if ( config.contact_flip_probability > REAL_ZERO
      && Random::rand01() < config.contact_flip_probability )
    {
      flag = REAL_ONE - flag;
    }

    contact_flags[l] = flag;

    if ( flag > REAL_HALF )
      ++count;
  }

  last_info.contacts_count = count;
}

void RobotDogEnv::fillObservation( Real* out_obs )
{
  phys::RigidBody const& trunk = dog->trunk();

  int k = 0;

  // [0..2] gravity direction expressed in the trunk frame
  const Vector3 g_body = trunk.worldVectorToLocal( Vector3( 0, 0, -1 ) );
  out_obs[k++] = g_body.x;
  out_obs[k++] = g_body.y;
  out_obs[k++] = g_body.z;

  // [3..5] angular velocity in the trunk frame
  const Vector3 ang_body = trunk.worldVectorToLocal( trunk.angularSpeed() );
  out_obs[k++] = ang_body.x;
  out_obs[k++] = ang_body.y;
  out_obs[k++] = ang_body.z;

  // [6..8] command
  out_obs[k++] = config.command.vx;
  out_obs[k++] = config.command.vy;
  out_obs[k++] = config.command.yaw_rate;

  // [9..32] joint angles and velocities
  Real angles[JOINTS_COUNT];
  Real vels  [JOINTS_COUNT];
  readJointState( angles, vels );

  for ( int i = 0; i < JOINTS_COUNT; ++i ) out_obs[k++] = angles[i];
  for ( int i = 0; i < JOINTS_COUNT; ++i ) out_obs[k++] = vels[i];

  // [33..45] previous action, the stance width included
  for ( int i = 0; i < ACTION_SIZE; ++i ) out_obs[k++] = prev_action[i];

  // [46..47] gait phase
  const double t = dog->controller().controllerTime();
  const Real phase = dog->controller().gaitGenerator().legPhase01( DogLegId::FrontLeft, t );

  out_obs[k++] = std::sin( (Real)( 2.0 * PI ) * phase );
  out_obs[k++] = std::cos( (Real)( 2.0 * PI ) * phase );

  // [48..51] foot contacts
  for ( int i = 0; i < 4; ++i ) out_obs[k++] = contact_flags[i];

  ZgAssert( k == OBS_SIZE );
}

} // namespace dogrl
