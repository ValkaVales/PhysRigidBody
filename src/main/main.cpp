#include "graphics/mygl.h"
#include "common/consts.h"
#include "common/globals.h"
#include "input/keyboard.h"
#include "test_inertia_compare.h"
#include "world.h"
#include <stdio.h>
#include <iostream>


const int TICKS_BEFORE_DRAW = 10;// 100;
const double DT = 0.001;// 0.001;

const double CAMERA_MOVING_SPEED    = 0.1;
const int CAMERA_MOVING_MAX_THRUST  = 10;

World world( DT );

int cur_thrust = 0;


void idleFunc()
{
  static int k = 0;

  if ( !Globals::is_paused || Globals::allowed_iterations_count > 0 )
  {
    if ( Globals::allowed_iterations_count > 0 )
      --Globals::allowed_iterations_count;

    //for ( int i = 0; i < Globals::sub_iterations_in_one_iteration; ++i )
    world.processTick( Globals::dt );

    ++Globals::cur_iteration;

    //if ( Globals::cur_iteration == 1000 )
    //  Globals::is_paused = true;
  }

  if ( Keyboard::leftPressed() )
  {
    MyGL::getCamera().moveLeft( CAMERA_MOVING_SPEED );
    MyGL::getCamera().updateCameraPos();
  } else
    if ( Keyboard::rightPressed() )
    {
      MyGL::getCamera().moveRight( CAMERA_MOVING_SPEED );
      MyGL::getCamera().updateCameraPos();
    }

  if ( Keyboard::pageDownPressed() )
  {
    MyGL::getCamera().moveForward( CAMERA_MOVING_SPEED );
    MyGL::getCamera().updateCameraPos();
  } else
    if ( Keyboard::pageUpPressed() )
    {
      MyGL::getCamera().moveBackward( CAMERA_MOVING_SPEED );
      MyGL::getCamera().updateCameraPos();
    }

  if ( Keyboard::upPressed() )
  {
    MyGL::getCamera().moveUp( CAMERA_MOVING_SPEED );
    MyGL::getCamera().updateCameraPos();
  } else
    if ( Keyboard::downPressed() )
    {
      MyGL::getCamera().moveDown( CAMERA_MOVING_SPEED );
      MyGL::getCamera().updateCameraPos();
    }

  if ( ++k < Globals::ticks_before_draw )
    return;
  k = 0;

  glutPostRedisplay();
}

void display()
{
  glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );

  world.draw();

  int yy = 20;

  //
  char buf[256];
  Vector3 const & cam_pos   = MyGL::getCamera().getPos ();
  Vector3 const & cam_view  = MyGL::getCamera().getView();

  snprintf( buf, 256, "FPS: %d  global iteration %7d     Camera: pos( %0.2f, %0.2f, %0.2f )  view( %0.2f, %0.2f, %0.2f )    calc time %9.3f", 
    MyGL::getFPS(), Globals::cur_iteration,
    cam_pos.getX(), cam_pos.getY(), cam_pos.getZ(), 
    cam_view.getX(), cam_view.getY(), cam_view.getZ(),
    world.totalCalcTime() / 1000000.0f
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, yy, 0, GLUT_BITMAP_9_BY_15, buf );
  yy += 20;

  //
  ComplexObject3D::SolverIterationStatistics const& vs = world.velocitySolverStatistics();
  ComplexObject3D::SolverIterationStatistics const& ps = world.positionSolverStatistics();

  snprintf( buf, 256, "velocity solver iterations count %3d  (total %8lld, average %5.1f)   max iter count %3d   global_iter on max_iter_count %4d",
    vs.iterations_count, vs.total_iterations_count, vs.averageIterationsCount(), vs.max_iterations_count, vs.global_iteration_when_max_iterations_count
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, yy, 0, GLUT_BITMAP_9_BY_15, buf );
  yy += 20;

  //
  snprintf( buf, 256, "position solver iterations count %3d  (total %8lld, average %5.1f)   max iter count %3d   global_iter on max_iter_count %4d",
    ps.iterations_count, ps.total_iterations_count, ps.averageIterationsCount(), ps.max_iterations_count, ps.global_iteration_when_max_iterations_count
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, yy, 0, GLUT_BITMAP_9_BY_15, buf );
  yy += 20;

  //
  snprintf( buf, 256, "cur energy %0.6f   min energy %0.6f   max energy %0.6f   diff %0.6f",
    world.curEnergy(), world.minEnergy(), world.maxEnergy(), world.diffEnergy()
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, yy, 0, GLUT_BITMAP_9_BY_15, buf );
  yy += 20;

  //
  snprintf( buf, 256, "cur linear momentum %0.5f   min linear momentum %0.5f   max linear momentum %0.5f   diff %0.5f",
    world.curLinearMomentum(), world.minLinearMomentum(), world.maxLinearMomentum(), world.diffLinearMomentum()
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, yy, 0, GLUT_BITMAP_9_BY_15, buf );
  yy += 20;

  //
  snprintf( buf, 256, "cur angular momentum %0.5f   min angular momentum %0.5f   max angular momentum %0.5f   diff %0.5f",
    world.curAngularMomentum(), world.minAngularMomentum(), world.maxAngularMomentum(), world.diffAngularMomentum()
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, yy, 0, GLUT_BITMAP_9_BY_15, buf );
  yy += 20;

/*
  //
  snprintf( buf, 256, "cur angular momentum2 %0.5f   min angular momentum2 %0.5f   max angular momentum2 %0.5f   diff %0.5f", 
    world.curAngularMomentum2(), world.minAngularMomentum2(), world.maxAngularMomentum2(), world.diffAngularMomentum2()
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, 120, 0, GLUT_BITMAP_9_BY_15, buf );

  //
  snprintf( buf, 256, "cur angular momentum3 %0.5f   min angular momentum3 %0.5f   max angular momentum3 %0.5f   diff %0.5f", 
    world.curAngularMomentum3(), world.minAngularMomentum3(), world.maxAngularMomentum3(), world.diffAngularMomentum3()
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, 140, 0, GLUT_BITMAP_9_BY_15, buf );

  //
  snprintf( buf, 256, "cur angular momentum4 %0.5f   min angular momentum4 %0.5f   max angular momentum4 %0.5f   diff %0.5f", 
    world.curAngularMomentum4(), world.minAngularMomentum4(), world.maxAngularMomentum4(), world.diffAngularMomentum4()
  );

  MyGL::setColor( 0xffffff );
  MyGL::renderBitmapString( 5, 160, 0, GLUT_BITMAP_9_BY_15, buf );
*/
  //
  glFlush();
  glutSwapBuffers();
}


int main( int argc, char ** argv )
{
  Globals::initGlobals( DT, TICKS_BEFORE_DRAW );

  MyGL::init( argc, argv, Camera::Mode::D3 );
  MyGL::setCameraInitialVectors( Vector3( 0, -9, -0.9 ), Vector3( 0, 1, -0.2 ), Vector3( 0, 0, 1 ), 10, 5, 100 );
  //MyGL::setCameraInitialVectors( Vector3( 1.08, -11.65, 2.33 ), Vector3( 0, 1, -0.2 ), Vector3( 0, 0, 1 ), 10, 5, 100 );
  MyGL::setScale( DRAW_SCALE, DRAW_SCALE, DRAW_SCALE );
  MyGL::enableLighting();

  //testCompareRodInertias( 10 );
  //testReferenceInertiaCases();

  Globals::is_paused = true;

  glutIdleFunc( idleFunc );
  glutDisplayFunc( display );

  Keyboard::addKeyProcessor( 'c', &world );
  Keyboard::addKeyProcessor( 'C', &world );

  Keyboard::addKeyProcessor( 'w', &world );
  Keyboard::addKeyProcessor( 'W', &world );

  Keyboard::addKeyProcessor( 't', &world );
  Keyboard::addKeyProcessor( 'T', &world );

  Keyboard::addKeyProcessor( 'g', &world );
  Keyboard::addKeyProcessor( 'G', &world );

  glutMainLoop();

  return 0;
}

