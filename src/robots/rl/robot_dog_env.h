#pragma once

// The robot dog behind zygo::rl::IEnvironment.
//
// WHAT IS BEING LEARNED
//
// Not walking. Walking already works - GaitGenerator produces a gait that carries the robot at
// ~0.095 m/s on flat ground and survives roughly +-2 cm of undulation before it starts falling.
// What is learned here is a RESIDUAL: twelve small joint-angle corrections, added on top of the
// gait's inverse-kinematics result every control step.
//
// That choice is the difference between a training run that works and one that does not. A policy
// with randomly initialized weights outputs approximately zero, so on the very first episode the
// robot already walks; every gradient step then only has to make an already-working gait survive
// ground it currently falls on. Training the same twelve joints from scratch means the policy must
// first rediscover periodic locomotion, which on a 12-DoF robot takes orders of magnitude more
// samples and usually finds a worse gait than the one already written.
//
// OBSERVATION (51 values)
//
//   [ 0.. 2]  gravity direction in the trunk frame      - what a 6-axis IMU gives, not a pose
//   [ 3.. 5]  trunk angular velocity in the trunk frame - the other half of the same IMU
//   [ 6.. 8]  commanded velocity (vx, vy, yaw_rate)
//   [ 9..20]  joint angles, FL/FR/RL/RR x (q0,q1,q2)    - from the actuator encoders
//   [21..32]  joint velocities
//   [33..44]  the previous action
//   [45..46]  sin, cos of the gait phase
//   [47..50]  foot contact flags
//
// Deliberately ABSENT: the trunk's linear velocity. It is available in the simulator and it makes
// training easier, and that is exactly the trap - the real robot has no sensor that measures it.
// A policy that depends on it trains beautifully and then cannot be deployed.
//
// The previous action is in there for a duller reason: without it nothing in the observation tells
// the policy what it just did, and the usual result is a high-frequency tremor that looks fine in
// simulation and destroys gearboxes on hardware.
//
// The contact flags are deliberately NOISY (see contact_flip_probability). Real foot switches only
// close when the foot meets the ground at a sensible angle, and they lie at the edges of a step.
// A policy trained on perfect contacts leans on them; one trained on flaky contacts learns to
// treat them as a hint.
//
// ACTION (12 values, each in [-1, 1])
//
// Scaled by action_scale_rad and added to the IK result, then clamped to the joint limits.

#include <zygo/ai/rl/environment.h>
#include <zygo/physics/terrain/terrain_generator.h>
#include <zygo/physics/world/physics_world.h>
#include <zygo/physics/world/world_state.h>
#include <robots/platform/robot_dog_sim.h>
#include <robots/terrain_estimator.h>

#include <memory>
#include <vector>


namespace dogrl {

using namespace zygo;

const int OBS_SIZE    = 51;
const int ACTION_SIZE = 12;


struct RewardWeights
{
  Real velocity_tracking;   // + for matching the commanded forward speed
  Real velocity_sigma;      // width of the tracking kernel, m/s

  Real lateral_velocity;    // - sideways drift
  Real yaw_rate;            // - unwanted turning
  Real orientation;         // - trunk tilt
  Real body_height;         // - deviation from the gait's nominal height

  Real torque;              // - sum of squared joint torques
  Real joint_velocity;      // - sum of squared joint speeds
  Real action_rate;         // - change of the action between control steps
  Real action_magnitude;    // - the residual itself: stay near the hand-written gait

  Real alive;               // + per surviving control step
  Real termination;         // - once, on a fall

  RewardWeights();
};


// Where the gait gets the terrain slope from.
enum class SlopeSource
{
  NONE,          // no slope adaptation at all - the old behaviour, and the baseline to beat
  GROUND_TRUTH,  // the simulator's own height field. Tests the GAIT's maths in isolation
  ESTIMATED      // a plane through recent touchdowns - what the real robot will have
};

char const* slopeSourceName( SlopeSource s );


struct RobotDogEnvConfig
{
  Real physics_dt;
  int  physics_steps_per_control;
  Real episode_time_s;

  phys::SolverType solver_type;

  // Solver cost, and the single biggest lever on how long a training run takes - but cutting it
  // is not free, and the price is joint tremble.
  //
  // Measured as the RMS angular acceleration of a knee while walking (rad/s^2), commanded
  // trajectory vs what the joint actually did:
  //
  //     substeps  iters  dt      commanded  actual   speed
  //        3        25   4 ms      17.2      28.3    7.5x rt
  //        5        30   4 ms      17.2      20.7    3.9x rt
  //        5        30   2 ms      19.0      17.1    1.9x rt   <- the library defaults
  //
  // At 5/30 and 2 ms the actual motion is SMOOTHER than the command - the leg's own inertia
  // filters it. At 3/25 the servo adds 65% on top of the command instead: that is the tremble.
  //
  // Standing still there is no tremble at ANY of these settings, so this is not the solver
  // chattering on contacts; it is the position servo failing to track a moving target within the
  // iterations it is given.
  //
  // The default below is the middle row: full iterations, 4 ms. Training runs 4x faster than at
  // 2 ms and the tracking error is small. Watch and evaluate at 2 ms (the viewer does), and
  // remember that a policy trained at one fidelity is not the same controller at another.
  int  solver_substeps;
  int  solver_velocity_iterations;

  DogGaitType gait;
  RobotMovingMode moving_mode;

  Real action_scale_rad;    // 0.15 rad of authority per joint
  int  action_delay_steps;  // control steps of latency between decision and actuation

  GaitCommand command;      // what the robot is asked to do

  // --- terrain ---
  Real terrain_size_m;
  Real terrain_cell_m;
  phys::TerrainType terrain_type;
  Real difficulty;          // 0 = flat, 1 = as rough as the chosen family goes
  bool new_terrain_each_episode;

  // --- domain randomization ---
  Real friction_min;
  Real friction_max;
  Real contact_flip_probability; // per foot, per control step
  bool randomize_start_phase;

  // --- slope adaptation ---
  SlopeSource slope_source;
  Real slope_filter_tau_s;  // exponential smoothing of the slope fed to the gait

  // --- termination ---
  Real min_body_height_m;   // above the ground directly beneath the trunk
  Real max_tilt_cos;        // terminate when the trunk's up axis falls below this

  RewardWeights reward;

  RobotDogEnvConfig();
};


// The reward split into its terms.
//
// A shaped reward is a sum of eight things pulling in different directions, and the total tells you
// nothing about which one is winning. Keeping the split is the difference between tuning weights by
// reasoning and tuning them by guessing - almost every "the policy learned something stupid" turns
// out to be one term quietly dominating the rest.
struct RewardTerms
{
  Real velocity;
  Real lateral;
  Real yaw;
  Real orientation;
  Real height;
  Real torque;
  Real joint_velocity;
  Real action_rate;
  Real action_magnitude;
  Real alive;
  Real termination;
  Real total;

  RewardTerms();
};


// One measurement of what happened during the last control step, for logging and for the viewer.
struct RobotDogEnvInfo
{
  RewardTerms reward;

  Real forward_velocity;
  Real lateral_velocity;
  Real yaw_rate;
  Real body_height;
  Real tilt_cos;
  Real torque_sq_sum;
  Real distance_travelled;
  int  contacts_count;
  bool fell;

  RobotDogEnvInfo();
};


class RobotDogEnv : public rl::IEnvironment
{
private:
  RobotDogEnvConfig config;

  std::unique_ptr<phys::HeightField>  terrain;
  std::unique_ptr<phys::PhysicsWorld> world;
  std::unique_ptr<RobotDogSim>        dog;

  phys::WorldState initial_state;
  bool has_initial_state;

  RobotDogConfig dog_config;

  u64 episode_index;
  u64 terrain_seed_base;

  int   step_in_episode;
  Real  episode_start_x;
  Vector3 prev_trunk_pos;

  std::vector<Real> prev_action;      // normalized, as the policy emitted it
  std::vector<Real> pending_actions;  // delay line, action_delay_steps * ACTION_SIZE
  std::vector<Real> joint_offsets;    // radians, what actually goes to the controller

  Real contact_flags[4];

  TerrainEstimator terrain_estimator;
  Real slope_pitch_filtered;
  Real slope_roll_filtered;
  Real slope_pitch_true; // for display: what the field actually is under the trunk
  Real slope_roll_true;

  RobotDogEnvInfo last_info;

public:
  explicit RobotDogEnv( RobotDogEnvConfig const& config );
  ~RobotDogEnv();

  RobotDogEnv( RobotDogEnv const& ) = delete;
  RobotDogEnv& operator=( RobotDogEnv const& ) = delete;

  // --- IEnvironment ------------------------------------------------------------------------
  virtual int  obsSize     () const { return OBS_SIZE; }
  virtual int  actionSize  () const { return ACTION_SIZE; }
  virtual bool isContinuous() const { return true; }
  virtual Real actionLimit ( int ) const { return REAL_ONE; }

  virtual void reset( Real* out_obs );
  virtual rl::StepResult step( Real const* action, Real* out_obs );

  virtual Real stepTime() const { return config.physics_dt * (Real)config.physics_steps_per_control; }

  // --- for the viewer and for logging --------------------------------------------------------
  RobotDogEnvConfig const& cfg() const { return config; }

  phys::PhysicsWorld& physicsWorld() { return *world; }
  phys::HeightField&  heightField () { return *terrain; }
  RobotDogSim&        robot       () { return *dog; }

  RobotDogEnvInfo const& info() const { return last_info; }

  int  stepInEpisode() const { return step_in_episode; }
  int  maxStepsInEpisode() const;
  u64  episodeIndex() const { return episode_index; }

  // Curriculum: raise the difficulty between episodes. Takes effect at the next terrain rebuild.
  void setDifficulty( Real d ) { config.difficulty = d; }
  Real difficulty() const { return config.difficulty; }

  void setTerrainType( phys::TerrainType t ) { config.terrain_type = t; }
  phys::TerrainType terrainType() const { return config.terrain_type; }

  void setEpisodeTime( Real seconds ) { config.episode_time_s = seconds; }

  void setSlopeSource( SlopeSource s ) { config.slope_source = s; }
  SlopeSource slopeSource() const { return config.slope_source; }

  // Slope currently fed to the gait, and the true one, radians. For the viewer.
  Real slopePitchUsed() const { return slope_pitch_filtered; }
  Real slopeRollUsed () const { return slope_roll_filtered;  }
  Real slopePitchTrue() const { return slope_pitch_true; }
  Real slopeRollTrue () const { return slope_roll_true;  }

  TerrainEstimator const& terrainEstimator() const { return terrain_estimator; }

  void setCommand( GaitCommand const& cmd ) { config.command = cmd; }

  // Runs the gait with NO residual at all - the baseline every learned policy has to beat.
  void setResidualEnabled( bool on ) { residual_enabled = on; }
  bool residualEnabled() const { return residual_enabled; }

private:
  bool residual_enabled;

  void buildWorld();
  void rebuildTerrain( u64 seed );

  void fillObservation( Real* out_obs );

  Real groundHeightUnderTrunk() const;
  void updateContactFlags();

  Real computeReward( Real const* action, bool terminated );

  void readJointState( Real* out_angles, Real* out_velocities ) const;

  void updateSlope();
  void trueSlopeUnderTrunk( Real& pitch, Real& roll ) const;
  Real sumJointTorquesSquared() const;
};

} // namespace dogrl
