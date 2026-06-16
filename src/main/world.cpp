#include "world.h"
#include "graphics/mygl.h"
#include <time.h>
#include "math/common/consts.h"
#include "math/common/base.h"
#include "math/random/gauss_random.h"
#include "math/common/base.h"
#include <common/globals.h>


World::MinMaxCur::MinMaxCur()
  : min ( 1e10 )
  , max ( -1e10 )
  , cur ( 0.0 )
{
}

void World::MinMaxCur::upd( double val )
{
  cur = val;
  updMax( max, val );
  updMin( min, val );
}


World::World( double common_dt )
  : energy_diagram          ( "Kinetic Energy"  ,    Vector2(   10, 800 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt )
  , linear_momentum_diagram ( "Linear momentum" , 4, Vector2( 1200, 800 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  , angular_momentum_diagram( "Angular momentum", 4, Vector2( 1200, 550 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )

  //, dbg_pA_diagram            ( "pA"            , 4, Vector2( 1200,  50 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_speed1_diagram        ( "speed1"        , 4, Vector2( 1200, 300 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_rhs_diagram           ( "rhs"           , 4, Vector2(   10,  50 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_J_diagram             ( "J"             , 4, Vector2(   10, 300 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_angular_speed2_diagram( "Angular speed2", 4, Vector2(   10, 550 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
{
  linear_momentum_diagram .setSubNames( { "x", "y", "z", "len" } );
  angular_momentum_diagram.setSubNames( { "x", "y", "z", "len" } );

  //dbg_pA_diagram            .setSubNames( { "x", "y", "z", "len" } );
  //dbg_speed1_diagram        .setSubNames( { "x", "y", "z", "len" } );
  //dbg_rhs_diagram           .setSubNames( { "x", "y", "z", "len" } );
  //dbg_J_diagram             .setSubNames( { "x", "y", "z", "len" } );
  //dbg_angular_speed2_diagram.setSubNames( { "x", "y", "z", "len" } );
}

World::~World()
{
}

void World::draw() const
{
  Quaternion q;
  MyGL::drawAxes( Vector3( 0, 0, 0 ), q, 1 );

  robot1.draw( 10, 1, 100 );

  Vector3 p0 = robot1.curTotalCenterOfMass();

  MyGL::drawLine3( p0, p0 + angular_momentum * 10, 0xffffff );

  energy_diagram          .draw( true );
  linear_momentum_diagram .draw( true );
  angular_momentum_diagram.draw( true );

  //dbg_pA_diagram            .draw( true );
  //dbg_speed1_diagram        .draw( true );
  //dbg_rhs_diagram           .draw( true );
  //dbg_J_diagram             .draw( true );
  //dbg_angular_speed2_diagram.draw( true );
}

void World::processTick( double dt )
{
  if ( Globals::cur_iteration == 100000 )
    Globals::is_paused = true;

  robot1.update( dt );

  Vector3 const& center_of_mass = robot1.curTotalCenterOfMass();

  Vector3 linear_momentum;
  double kinetic_energy;

  robot1.calcMainPhysicalParameters( center_of_mass, linear_momentum, angular_momentum , kinetic_energy );

  double linear_momentum_len   = linear_momentum  .length();
  double angular_momentum_len  = angular_momentum .length();

  if ( Globals::cur_iteration > 30 )
  {
    minmax_kinetic_energy   .upd( kinetic_energy );
    minmax_linear_momentum  .upd( linear_momentum_len );
    minmax_angular_momentum .upd( angular_momentum_len );
  }

  energy_diagram          .addValue( kinetic_energy      , dt );
  linear_momentum_diagram .addVector3_asValue( linear_momentum , dt );
  angular_momentum_diagram.addVector3_asValue( angular_momentum, dt );

  linear_momentum_diagram .addValue( linear_momentum_len  );
  angular_momentum_diagram.addValue( angular_momentum_len );
  // -----------------------
/*
  dbg_pA_diagram.addVector3_asValue( DbgGlobals::pA, dt );
  dbg_pA_diagram.addValue( DbgGlobals::pA.length() );

  dbg_speed1_diagram.addVector3_asValue( DbgGlobals::speed1, dt );
  dbg_speed1_diagram.addValue( DbgGlobals::speed1.length() );

  dbg_rhs_diagram.addVector3_asValue( DbgGlobals::rhs, dt );
  dbg_rhs_diagram.addValue( DbgGlobals::rhs.length() );

  dbg_J_diagram.addVector3_asValue( DbgGlobals::J, dt );
  dbg_J_diagram.addValue( DbgGlobals::J.length() );

  dbg_angular_speed2_diagram.addVector3_asValue( DbgGlobals::angular_speed2, dt );
  dbg_angular_speed2_diagram.addValue( DbgGlobals::angular_speed2.length() );
*/
}

// -------------------------------------------------------------------------------- KeyCallback
void World::onKey( uchar ch )
{
  switch ( ch )
  {
  case 'c':
  case 'C':
    robot1.setGaitType( DogGaitType::CRAWL );
    break;
  case 'w':
  case 'W':
    robot1.setGaitType( DogGaitType::WALK );
    break;
  case 't':
  case 'T':
    robot1.setGaitType( DogGaitType::TROT );
    break;
  case 'g':
  case 'G':
    robot1.setGaitType( DogGaitType::GALLOP );
    break;
  }
}

