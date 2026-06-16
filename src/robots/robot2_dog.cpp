#include "robot2_dog.h"
#include "common/globals.h"
#include <chrono>

using namespace std;


Robot2Dog::Robot2Dog()
  : gait        ( DogGaitType::WALK )
  , leg_fl      ( *this )
  , moving_mode ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  //, moving_mode ( RobotMovingMode::GOAL_POINTS )
  , time_passed ( 0.0 )
{
  finishInitializing();
}

Robot2Dog::~Robot2Dog()
{
}

void Robot2Dog::setGaitType( DogGaitType type )
{
  double time = globalTime();
  gait.setGaitTypeSmooth( type, time );
}

void Robot2Dog::update( double dt )
{
  ComplexObject3D::updateInertia();

  time_passed += dt;
  double time = globalTime();

  //auto now = chrono::system_clock::now();
  //auto duration = now.time_since_epoch();
  //double time = chrono::duration<double>(duration).count(); // in seconds

  GaitCommand cmd;
  cmd.vx = 0.0;
  cmd.vy = 0.0;
  cmd.yaw_rate = 0.0;


  switch ( moving_mode )
  {
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints();
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    //Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    //Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    //Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    leg_fl.moveFootTo( p_fl );
    //leg_fr.moveFootTo( p_fr );
    //leg_rl.moveFootTo( p_rl );
    //leg_rr.moveFootTo( p_rr );
    break;
  }

  //
  leg_fl.update( dt );

  ComplexObject3D::processTick( dt );
}

void Robot2Dog::draw( double forces_length, double joints_axis_length, double joints_torque_visual_coef ) const
{
  leg_fl.draw();

  ComplexObject3D::draw( forces_length, joints_axis_length, joints_torque_visual_coef );
}

