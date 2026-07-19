#include "robot_dog.h"
#include <zygo/app/sim_clock.h>
#include <iostream>

extern SimClock g_sim;


RobotDog::RobotDog( phys::PhysicsWorld* phys_world, RobotDogConfig const& config )
  : phys::ArticulatedBody( phys_world )

  , config ( config )

  , gait   ( DogGaitType::WALK1 )

  //, moving_mode ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  //, moving_mode ( RobotMovingMode::GOAL_POINTS )
  , moving_mode ( RobotMovingMode::SIMPLE_JUMPING )

  , body ( createRigidBody( 0x555555 ) )

  , leg_fl ( this, body, this->config, this->config.leg_origin_fl_mm, true , this->config.front_knee )
  , leg_fr ( this, body, this->config, this->config.leg_origin_fr_mm, true , this->config.front_knee )
  , leg_rl ( this, body, this->config, this->config.leg_origin_rl_mm, false, this->config.rear_knee  )
  , leg_rr ( this, body, this->config, this->config.leg_origin_rr_mm, false, this->config.rear_knee  )

  , simple_jump_controller ( leg_fl )
{
  Vector3 const p1 = leg_fl.legOriginWorldMm();
  Vector3 const p2 = leg_fr.legOriginWorldMm();
  Vector3 const p3 = leg_rl.legOriginWorldMm();
  Vector3 const p4 = leg_rr.legOriginWorldMm();

  body.addBoxByDiagonal( 3000, Vector3( -250, -110, 410 ), Vector3( 250, 110, 390 ) );
  body.addCylinderBySegment( 500, p1 + Vector3( -127, 0, 0 ), p1 + Vector3( -50, 0, 0 ), 110 );
  body.addCylinderBySegment( 500, p2 + Vector3( -127, 0, 0 ), p2 + Vector3( -50, 0, 0 ), 110 );
  body.addCylinderBySegment( 500, p3 + Vector3(  127, 0, 0 ), p3 + Vector3(  50, 0, 0 ), 110 );
  body.addCylinderBySegment( 500, p4 + Vector3(  127, 0, 0 ), p4 + Vector3(  50, 0, 0 ), 110 );

  leg_fl.createAllObjects();
  leg_fr.createAllObjects();
  leg_rl.createAllObjects();
  leg_rr.createAllObjects();

  rebuildPhysicalParameters_afterAllBodiesCreating();

  leg_fl.createAllJoints_and_finishInitializing( body );
  leg_fr.createAllJoints_and_finishInitializing( body );
  leg_rl.createAllJoints_and_finishInitializing( body );
  leg_rr.createAllJoints_and_finishInitializing( body );

  finishInitializing();
}

RobotDog::~RobotDog()
{
}

void RobotDog::init()
{
  //logg( "RobotD1og::init()" );
  //leg_fl.init();

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
    initSimpleJump();

  //HAL_Delay( 3000 );
  //while ( true ) {}

  //leg_fl.detectJointLimits(); // calibration
  //leg_fl.calibrateJointLimits();

  //HAL_Delay( 3000 );
}

double RobotDog::myGlobalTime()
{
  //return g_sim.timeSinceAppStart_withoutPauses();
  return g_sim.simTime();
}

void RobotDog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();
  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::setGaitParams( GaitParams const& params )
{
  double time = myGlobalTime();
  gait.setParamsSmooth( params, time );
}

void RobotDog::updateController( Real dt )
{
  double time = myGlobalTime();

  GaitCommand cmd; // TODO
  cmd.vx = 0.0;
  cmd.vy = 0.0;
  cmd.yaw_rate = 0.0;

  switch ( moving_mode )
  {
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints(); // only one leg moving
    break;
  case RobotMovingMode::SIMPLE_JUMPING:
    simple_jump_controller.updateSimpleJump( time );
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    {
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    leg_fl.moveFootTo( p_fl );
    leg_fr.moveFootTo( p_fr );
    leg_rl.moveFootTo( p_rl );
    leg_rr.moveFootTo( p_rr );
    }
    break;
  }

  //
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );
}

void RobotDog::initSimpleJump()
{
  SimpleJumpParams jump;
  jump.stand_pos = Vector3( 0.0f, 0.0f, -0.3f );

  jump.crouch_dz_m  =  0.010f;  // First, shorten the leg by 10 mm.
  jump.push_dz_m    = -0.015f;  // Then pull it out relative to the stand by 15 mm.
  jump.tuck_dz_m    =  0.010f;  // After pushing, press down by 10 mm.
  jump.land_dz_m    = -0.003f;  // To land, pull it out slightly relative to the stand.

  jump.crouch_duration_ms   = 600;
  jump.push_duration_ms     = 300;
  jump.tuck_duration_ms     = 200;
  jump.land_duration_ms     = 350;
  jump.recover_duration_ms  = 600;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
    std::cerr << "startSimpleJump() FAILED" << std::endl;
}

void RobotDog::draw( phys::IPhysicsDrawer const& drawer, Real joints_axis_length ) const
{
  leg_fl.draw();

  phys::ArticulatedBody::draw( drawer, joints_axis_length );
}

