#include "robot_dog.h"
#include <zygo/app/sim_clock.h>

extern SimClock g_sim;


Robot2Dog::Robot2Dog( PhysicsWorld* phys_world )
  : ComplexObject3D( phys_world )

  , gait   ( DogGaitType::WALK1 )

  , moving_mode ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  //, moving_mode ( RobotMovingMode::GOAL_POINTS )

  , body ( createRigidObject( 0x555555 ) )

  , leg_fl ( this, body, Vector3(  250, -170, 400 ), true )
  , leg_fr ( this, body, Vector3(  250,  170, 400 ), true )
  , leg_rl ( this, body, Vector3( -250, -170, 400 ) )
  , leg_rr ( this, body, Vector3( -250,  170, 400 ) )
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

  rebuildPhysicalParameters_afterAllObjectsCreating();

  leg_fl.createAllJoints_and_finishInitializing( body );
  leg_fr.createAllJoints_and_finishInitializing( body );
  leg_rl.createAllJoints_and_finishInitializing( body );
  leg_rr.createAllJoints_and_finishInitializing( body );

  finishInitializing();

  //body.addAngularSpeed( Vector3( 1.0f, 0.0f, 0.0f ) );
}

Robot2Dog::~Robot2Dog()
{
}

double Robot2Dog::myGlobalTime()
{
  //return g_sim.timeSinceAppStart_withoutPauses();
  return g_sim.simTime();
}

void Robot2Dog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();

  gait.setGaitTypeSmooth( type, time );
}

void Robot2Dog::updateController( double dt )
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
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    leg_fl.moveFootTo( p_fl );
    leg_fr.moveFootTo( p_fr );
    leg_rl.moveFootTo( p_rl );
    leg_rr.moveFootTo( p_rr );
    break;
  }

  //
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );
}

void Robot2Dog::draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const
{
  leg_fl.draw();

  ComplexObject3D::draw( forces_length, joints_axis_length, joints_torque_visual_coef );
}

