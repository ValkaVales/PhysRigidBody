#include "world.h"
#include <time.h>
#include <zygo/math/common/consts.h>
#include <zygo/math/common/scalar.h>
#include <zygo/app/sim_clock.h>
//#include <zygo/core/assert.h>
#include <zygogl/zygogl.h>

extern SimClock g_sim;


World::MinMaxCur::MinMaxCur()
  : min (  1e10 )
  , max ( -1e10 )
  , cur (   0.0 )
{
}

void World::MinMaxCur::upd( double val )
{
  cur = val;
  updMax( max, val );
  updMin( min, val );
}


World::World( double common_dt )
  : terrain ( 0 )
  //: terrain ( -2.0, -2.0, 0.10, 41, 41, 0.0 )
  , phys_world ( &terrain )

  , moving_mode ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  //, moving_mode ( RobotMovingMode::GOAL_POINTS )
  //, moving_mode ( RobotMovingMode::SIMPLE_JUMPING )

  , robot_dog_config()
  //, robot_dog_setup()
  //, robot1( &phys_world, robot_dog_config )
  //, robot1( robot_dog_setup, robot_dog_config, moving_mode )
  , robot_sim( &phys_world, robot_dog_config, moving_mode, false )

  , params_energy_diagram          ( "Kinetic Energy"  , 1, Vector2(   10, 800 ), Vector2( 700, 200 ), 20.0, common_dt )
  , params_linear_momentum_diagram ( "Linear momentum" , 4, Vector2( 1200, 800 ), Vector2( 700, 200 ), 20.0, common_dt, true )
  , params_angular_momentum_diagram( "Angular momentum", 4, Vector2( 1200, 550 ), Vector2( 700, 200 ), 20.0, common_dt, true )

  , energy_diagram          ( params_energy_diagram           )
  , linear_momentum_diagram ( params_linear_momentum_diagram  )
  , angular_momentum_diagram( params_angular_momentum_diagram )

  //, dbg_pA_diagram            ( "pA"            , 4, Vector2( 1200,  50 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_speed1_diagram        ( "speed1"        , 4, Vector2( 1200, 300 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_rhs_diagram           ( "rhs"           , 4, Vector2(   10,  50 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_J_diagram             ( "J"             , 4, Vector2(   10, 300 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
  //, dbg_angular_speed2_diagram( "Angular speed2", 4, Vector2(   10, 550 ), Vector2( 700, 200 ), Vector2( 0.01, 0.01 ), common_dt, true )
{
/*
  terrain.fillFromFunction(
    []( double x, double y )
    {
      return
        0.01 * sin( x * 5.0 ) +
        0.01 * cos( y * 4.0 ) +
        0.01 * sin( ( x + y ) * 7.0 );
    }
  );
*/

  //robot1.init();
  robot_sim.init();

  phys_world.setGravity( Vector3( 0, 0, -9.81 ) );
  phys_world.settings.step.substeps = 2;
  phys_world.settings.step.max_velocity_iterations = 5;
  phys_world.settings.step.position_iterations = 1;

  phys_world.settings.step.solver = phys::SolverType::REDUCED_COORDINATES;
  //phys_world.settings.step.solver = phys::SolverType::SEQUENTIAL_IMPULSES;

  //phys_world.settings.joints.position_solver_activation_error = 1e-5;
  //phys_world.settings.joints.max_position_linear_correction   = 1e-2;

  linear_momentum_diagram .setCurveNames( { "x", "y", "z", "len" } );
  angular_momentum_diagram.setCurveNames( { "x", "y", "z", "len" } );

  //dbg_pA_diagram            .setSubNames( { "x", "y", "z", "len" } );
  //dbg_speed1_diagram        .setSubNames( { "x", "y", "z", "len" } );
  //dbg_rhs_diagram           .setSubNames( { "x", "y", "z", "len" } );
  //dbg_J_diagram             .setSubNames( { "x", "y", "z", "len" } );
  //dbg_angular_speed2_diagram.setSubNames( { "x", "y", "z", "len" } );

  phys_world.addObject( robot_sim );
}

World::~World()
{
}

/*
RobotDog* World::makeRobotDog()
{
  RobotDogSetup setup;

  // front-left: the only leg with real hardware for now
  setup.leg_fl.motor0 = new MotorJointController()
  setup.leg_fl.motor0_node_id = 1;
  setup.leg_fl.motor1_node_id = 2;
  setup.leg_fl.motor2_node_id = 3;
  setup.leg_fl.motor0_angle_addon_deg =  15.0f;
  setup.leg_fl.motor1_angle_addon_deg =  83.0f;
  setup.leg_fl.motor2_angle_addon_deg = 119.0f;

  // no hardware yet: the legs exist in code but stay silent
  setup.leg_fr.can = &can_motors_forward;   setup.leg_fr.enabled = false;
  setup.leg_rl.can = &can_motors_backward;  setup.leg_rl.enabled = false;
  setup.leg_rr.can = &can_motors_backward;  setup.leg_rr.enabled = false;

  RobotDog* dog = new RobotDog( setup, RobotDogConfig(), RobotMovingMode::PHASE_BASED_PARAMETRIC );

  dog->init();

  return dog;
}
*/

void World::draw() const
{
  Quaternion q;
  gl::drawAxes( Vector3( 0, 0, 0 ), q, 1 );

  phys_world.draw( phys_drawer );
  terrain.draw( phys_drawer );
  robot_sim.draw( phys_drawer, 1 );

  Vector3 p0 = robot_sim.curTotalCenterOfMass();

  //!!gl::drawLine3( p0, p0 + angular_momentum * 10, 0xffffff );

  energy_diagram          .draw();
  linear_momentum_diagram .draw();
  angular_momentum_diagram.draw();

  //dbg_pA_diagram            .draw( true );
  //dbg_speed1_diagram        .draw( true );
  //dbg_rhs_diagram           .draw( true );
  //dbg_J_diagram             .draw( true );
  //dbg_angular_speed2_diagram.draw( true );
}

void World::processTick( double dt )
{
  if ( g_sim.stepIndex() == 100000 )
    g_sim.pause();

  robot_sim.updateController( dt );
  phys_world.processTick( dt );

  Vector3 const& center_of_mass = robot_sim.curTotalCenterOfMass();

  Vector3 linear_momentum;
  double kinetic_energy;

  robot_sim.calcMainPhysicalParameters( center_of_mass, linear_momentum, angular_momentum , kinetic_energy );

  double linear_momentum_len   = linear_momentum  .length();
  double angular_momentum_len  = angular_momentum .length();

  if ( g_sim.stepIndex() > 30 )
  {
    minmax_kinetic_energy   .upd( kinetic_energy );
    minmax_linear_momentum  .upd( linear_momentum_len );
    minmax_angular_momentum .upd( angular_momentum_len );
  }

  energy_diagram          .createNewCurValItem( dt );
  linear_momentum_diagram .createNewCurValItem( dt );
  angular_momentum_diagram.createNewCurValItem( dt );

  energy_diagram          .addValue_toCurValItem( kinetic_energy   );
  linear_momentum_diagram .addVectorAsThreeValues_toCurValItem( linear_momentum  );
  angular_momentum_diagram.addVectorAsThreeValues_toCurValItem( angular_momentum );

  linear_momentum_diagram .addValue_toCurValItem( linear_momentum_len  );
  angular_momentum_diagram.addValue_toCurValItem( angular_momentum_len );
  // -----------------------
/*
  dbg_pA_diagram.addVector3_asValue( Dbgg_sim.pA, dt );
  dbg_pA_diagram.addValue( Dbgg_sim.pA.length() );

  dbg_speed1_diagram.addVector3_asValue( Dbgg_sim.speed1, dt );
  dbg_speed1_diagram.addValue( Dbgg_sim.speed1.length() );

  dbg_rhs_diagram.addVector3_asValue( Dbgg_sim.rhs, dt );
  dbg_rhs_diagram.addValue( Dbgg_sim.rhs.length() );

  dbg_J_diagram.addVector3_asValue( Dbgg_sim.J, dt );
  dbg_J_diagram.addValue( Dbgg_sim.J.length() );

  dbg_angular_speed2_diagram.addVector3_asValue( Dbgg_sim.angular_speed2, dt );
  dbg_angular_speed2_diagram.addValue( Dbgg_sim.angular_speed2.length() );
*/
}

// -------------------------------------------------------------------------------- KeyCallback
void World::onKey( uchar ch )
{
  switch ( ch )
  {
  case 'c':
  case 'C':
    robot_sim.setGaitType( DogGaitType::CRAWL1 );
    break;
  case 'v':
  case 'V':
    robot_sim.setGaitType( DogGaitType::CRAWL2 );
    break;
  case 'b':
  case 'B':
    robot_sim.setGaitType( DogGaitType::CRAWL3 );
    break;
  case 'x':
  case 'X':
    robot_sim.setGaitType( DogGaitType::CRAWL4 );
    break;

  case 'w':
  case 'W':
    robot_sim.setGaitType( DogGaitType::WALK1 );
    break;
  case 'e':
  case 'E':
    robot_sim.setGaitType( DogGaitType::WALK2 );
    break;
  case 'r':
  case 'R':
    robot_sim.setGaitType( DogGaitType::WALK3 );
    break;
  case 'f':
  case 'F':
    robot_sim.setGaitType( DogGaitType::WALK4 );
    break;

  case 't':
  case 'T':
    robot_sim.setGaitType( DogGaitType::TROT );
    break;
  case 'g':
  case 'G':
    robot_sim.setGaitType( DogGaitType::GALLOP );
    break;
  }
}

