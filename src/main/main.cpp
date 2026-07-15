#include <zygo/app/sim_clock.h>
#include <zygogl/zygogl.h>
#include <zygogl/input/keyboard.h>
//#include <zygogl/input/mouse.h>
#include "test_inertia_compare.h"
#include "world.h"
#include <stdio.h>
#include <iostream>

using namespace zygo;


const int TICKS_BEFORE_DRAW = 10;// 100;
const double DT = 0.005;// 0.001;

const double CAMERA_MOVING_SPEED    = 0.1;
const int CAMERA_MOVING_MAX_THRUST  = 10;

World world( DT );

int cur_thrust = 0;

SimClock g_sim( DT, TICKS_BEFORE_DRAW  );


void idleFunc()
{
  static int k = 0;

  if ( g_sim.stepAllowed() )
  {
    g_sim.beginStep();
    world.processTick( g_sim.getDT() );
  }

  if ( gl::leftPressed() )
  {
    gl::camera().moveLeft( CAMERA_MOVING_SPEED );
    gl::camera().updateCameraPos();
  } else
    if ( gl::rightPressed() )
    {
      gl::camera().moveRight( CAMERA_MOVING_SPEED );
      gl::camera().updateCameraPos();
    }

  if ( gl::pageDownPressed() )
  {
    gl::camera().moveForward( CAMERA_MOVING_SPEED );
    gl::camera().updateCameraPos();
  } else
    if ( gl::pageUpPressed() )
    {
      gl::camera().moveBackward( CAMERA_MOVING_SPEED );
      gl::camera().updateCameraPos();
    }

  if ( gl::upPressed() )
  {
    gl::camera().moveUp( CAMERA_MOVING_SPEED );
    gl::camera().updateCameraPos();
  } else
    if ( gl::downPressed() )
    {
      gl::camera().moveDown( CAMERA_MOVING_SPEED );
      gl::camera().updateCameraPos();
    }

  if ( ++k < g_sim.ticksPerFrame() )
    return;
  k = 0;

  gl::postRedisplay();
}

void display()
{
  gl::clearFrame();
  //gl::camera().updateCameraPos(); 

  world.draw();

  int yy = 20;

  //
  char buf[256];
  Vector3 const & cam_pos   = gl::camera().getPos ();
  Vector3 const & cam_view  = gl::camera().getView();

  snprintf( buf, 256, "FPS: %d  global iteration %7lld     Camera: pos( %0.2f, %0.2f, %0.2f )  view( %0.2f, %0.2f, %0.2f )    calc time %9.3f   dts sum %9.3f   passed_time %9.3f", 
    gl::fps(), g_sim.stepIndex(),
    cam_pos.getX(), cam_pos.getY(), cam_pos.getZ(), 
    cam_view.getX(), cam_view.getY(), cam_view.getZ(),
    world.totalCalcTime() / 1000000.0f,
    g_sim.simTime(),
    g_sim.stopwatchTime()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, yy, buf );
  yy += 20;

  //
  phys::SolverStatistics const& vs = world.velocitySolverStatistics();
  phys::SolverStatistics const& ps = world.positionSolverStatistics();

  snprintf( buf, 256, "velocity solver iterations count %5d  (total %8lld, average %6.1f)   max iter count %5d  (cnt %5d)   global_iter on max_iter_count %4lld",
    vs.iterations_count, vs.total_iterations_count, vs.averageIterationsCount(), vs.max_iterations_count, vs.count_of_max_iterations_count, vs.global_step_when_max_iterations
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, yy, buf );
  yy += 20;

  //
  snprintf( buf, 256, "position solver iterations count %5d  (total %8lld, average %6.1f)   max iter count %5d  (cnt %5d)   global_iter on max_iter_count %4lld",
    ps.iterations_count, ps.total_iterations_count, ps.averageIterationsCount(), ps.max_iterations_count, ps.count_of_max_iterations_count, ps.global_step_when_max_iterations
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, yy, buf );
  yy += 20;

  //
  snprintf( buf, 256, "cur energy %0.6f   min energy %0.6f   max energy %0.6f   diff %0.6f",
    world.curEnergy(), world.minEnergy(), world.maxEnergy(), world.diffEnergy()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, yy, buf );
  yy += 20;

  //
  snprintf( buf, 256, "cur linear momentum  %0.5f   min linear momentum %0.5f   max linear momentum %0.5f   diff %0.5f",
    world.curLinearMomentum(), world.minLinearMomentum(), world.maxLinearMomentum(), world.diffLinearMomentum()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, yy, buf );
  yy += 20;

  //
  snprintf( buf, 256, "cur angular momentum %0.5f   min angular momentum %0.5f   max angular momentum %0.5f   diff %0.5f",
    world.curAngularMomentum(), world.minAngularMomentum(), world.maxAngularMomentum(), world.diffAngularMomentum()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, yy, buf );
  yy += 20;

/*
  //
  snprintf( buf, 256, "cur angular momentum2 %0.5f   min angular momentum2 %0.5f   max angular momentum2 %0.5f   diff %0.5f", 
    world.curAngularMomentum2(), world.minAngularMomentum2(), world.maxAngularMomentum2(), world.diffAngularMomentum2()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, 120, buf );

  //
  snprintf( buf, 256, "cur angular momentum3 %0.5f   min angular momentum3 %0.5f   max angular momentum3 %0.5f   diff %0.5f", 
    world.curAngularMomentum3(), world.minAngularMomentum3(), world.maxAngularMomentum3(), world.diffAngularMomentum3()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, 140, buf );

  //
  snprintf( buf, 256, "cur angular momentum4 %0.5f   min angular momentum4 %0.5f   max angular momentum4 %0.5f   diff %0.5f", 
    world.curAngularMomentum4(), world.minAngularMomentum4(), world.maxAngularMomentum4(), world.diffAngularMomentum4()
  );

  gl::setColor( 0xffffff );
  gl::printHUD( 5, 160, buf );
*/
  //
  gl::swapBuffers();
}

int main( int argc, char ** argv )
{
  gl::WindowParams params;
  params.title = "PhysRigidBody";

  gl::init( argc, argv, params, gl::Camera::Mode::D3 );
  gl::installStandardSimKeys( &g_sim );

  gl::CameraController cam_ctl( &gl::camera() );

  gl::camera().setInitialVectors( Vector3( 0, -24, 6.2 ), Vector3( 0, 0.98, -0.2 ), Vector3( 0, 0, 1 ), 10, 5, 100 );
  //gl::camera().setInitialVectors( Vector3( 0, -9, -0.9 ), Vector3( 0, 1, -0.2 ), Vector3( 0, 0, 1 ), 10, 5, 100 );
  //gl::camera().setInitialVectors( Vector3( 1.08, -11.65, 2.33 ), Vector3( 0, 1, -0.2 ), Vector3( 0, 0, 1 ), 10, 5, 100 );

  const double DRAW_SCALE = 20.0;
  gl::setScale( DRAW_SCALE, DRAW_SCALE, DRAW_SCALE );
  gl::enableLighting();

  //testCompareRodInertias( 10 );
  //testReferenceInertiaCases();

  gl::setIdleFunc( idleFunc );
  gl::setDrawFunc( display );

  gl::addKeyProcessor( 'c', &world );
  gl::addKeyProcessor( 'C', &world );

  gl::addKeyProcessor( 'v', &world );
  gl::addKeyProcessor( 'V', &world );

  gl::addKeyProcessor( 'b', &world );
  gl::addKeyProcessor( 'B', &world );

  gl::addKeyProcessor( 'x', &world );
  gl::addKeyProcessor( 'X', &world );

  gl::addKeyProcessor( 'w', &world );
  gl::addKeyProcessor( 'W', &world );

  gl::addKeyProcessor( 'e', &world );
  gl::addKeyProcessor( 'E', &world );

  gl::addKeyProcessor( 'r', &world );
  gl::addKeyProcessor( 'R', &world );

  gl::addKeyProcessor( 'f', &world );
  gl::addKeyProcessor( 'F', &world );

  gl::addKeyProcessor( 't', &world );
  gl::addKeyProcessor( 'T', &world );

  gl::addKeyProcessor( 'g', &world );
  gl::addKeyProcessor( 'G', &world );

  gl::run();

  return 0;
}

