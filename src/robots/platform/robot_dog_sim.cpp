#include "robot_dog_sim.h"
#include <zygo/physics/world/physics_world.h>
#include <zygogl/zygogl.h>


// Shoulder mating geometry, mm from the leg origin along X, measured toward the body center.
// The trunk socket ends at SHOULDER_JOINT_X_MM, the leg stub reaches from _OUTER_ to _INNER_, and the joint0 anchor sits on the mating plane between them.
static const Real SHOULDER_JOINT_X_MM      = 50.0f;
static const Real SHOULDER_STUB_OUTER_X_MM = 48.0f;
static const Real SHOULDER_STUB_INNER_X_MM = 41.0f;


// ----------------------------------------------------------------- LegSimPlant

LegSimPlant::LegSimPlant( phys::ArticulatedBody* ab, RobotDogConfig const& config, DogLegId leg_id, Vector3 const& leg_origin_body_mm, bool inverted_x )
  : ab                  ( ab )
  , config              ( &config )
  , leg_id              ( leg_id )
  , leg_origin_body_mm  ( leg_origin_body_mm )
  , inverted_x          ( inverted_x )
{
}

LegSimPlant::~LegSimPlant()
{
  delete motor0;
  delete motor1;
  delete motor2;
}

void LegSimPlant::createBodies()
{
  Vector3 const& p0 = leg_origin_body_mm;

  obj1 = &ab->createRigidBody( 0x0000ff );
  obj2 = &ab->createRigidBody( 0x00ffff );
  obj3 = &ab->createRigidBody( 0xffff00 );

  // obj1
  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40, -50, -11 ), p0 + Vector3( 40,  50,  -20 ) );

  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40, -19, -20 ), p0 + Vector3( 40, -22, -100 ) );
  obj1->addBoxByDiagonal( 50, p0 + Vector3( -40,  19, -20 ), p0 + Vector3( 40,  22, -100 ) );

  obj1->addCylinderBySegment( 400, p0 + Vector3( 0, -50, -60 ), p0 + Vector3( 0, -22, -60 ), 80 );
  obj1->addCylinderBySegment( 400, p0 + Vector3( 0,  50, -60 ), p0 + Vector3( 0,  22, -60 ), 80 );

  Real const sx = shoulderSignX();

  obj1->addCylinderBySegment(
  	50,
    p0 + Vector3( sx * SHOULDER_STUB_OUTER_X_MM, 0, 0 ),
    p0 + Vector3( sx * SHOULDER_STUB_INNER_X_MM, 0, 0 ),
    100
    );

  // obj2
  Vector3 p1 = p0 + hipOffsetMm();
  Vector3 p2 = p1;  p2.z -= thighLenMm();
  Vector3 p3 = p2;  p3.z -= shinLenMm() / 2;
  Vector3 p4 = p2;  p4.z -= shinLenMm();

  obj2->addCapsuleBySegment( 80, p1, p2, 44 );

  // obj3
  obj3->addCapsuleBySegment( 40, p2, p3, 32 );
  obj3->addCapsuleBySegment( 40, p3, p4, 20 );

  // NOTE the *2: RigidBody::addSphere takes a DIAMETER, PhysicsWorld::addContactSphere a RADIUS.
  // That mismatch is exactly why the collision foot used to be about twice the drawn one.
  obj3->addSphere( 40, p4, footRadiusMm() * 2.0f );
}

void LegSimPlant::createJointsAndMotors( phys::RigidBody& trunk )
{
  Vector3 const& p0 = leg_origin_body_mm;

  Vector3 p1 = p0 + hipOffsetMm();
  Vector3 p2 = p1;  p2.z -= thighLenMm();
  Vector3 p3 = p2;  p3.z -= shinLenMm() / 2;
  Vector3 p4 = p2;  p4.z -= shinLenMm();

  // The collision foot and the drawn foot are the SAME sphere - one radius, one place.
  ab->physWorld()->addContactSphere( *obj3, p4, footRadiusMm() );

  // joints
  // joint0 sits on the shoulder mating plane, which is mirrored for the rear legs.
  // The anchor lies ON the hinge axis, so this does not change the constraint itself - it just puts the joint, its debug axis and its lever arms where the mechanism is.
  Real const sx = shoulderSignX();

  //
  // Hinge axes follow the leg's angle convention (see leg_kinematics.h), so a hinge angle IS the model angle q0/q1/q2:
  //   q0 > 0 swings the foot toward +Y  -> a right-handed rotation about +X;
  //   q1 > 0 swings the foot toward +X  -> a right-handed rotation about -Y (about +Y the foot hanging at -Z would go BACKWARD);
  //   q2 the same way, relative to the thigh.
  // The hip and knee hinges used to be built around +Y, and LegAxisSigns (+1, -1, -1) compensated for that in the SHARED kinematics.
  // Once the signs became (+1, +1, +1) for the real robot, the sim leg was mirrored front<->back: knees bent forward,
  // the joint limits flipped, and the gait walked backward. A platform's own orientation belongs in its own backend - here.
  phys::HingeJoint& joint0 = ab->createJoint( &trunk, obj1, p0 + Vector3( sx * SHOULDER_JOINT_X_MM, 0, 0 ), Vector3( 1.0, 0.0, 0.0 ) );
  phys::HingeJoint& joint1 = ab->createJoint( obj1  , obj2, p1                          , Vector3( 0.0, -1.0, 0.0 ) );
  phys::HingeJoint& joint2 = ab->createJoint( obj2  , obj3, p2                          , Vector3( 0.0, -1.0, 0.0 ) );

  // The same per-leg limits RobotDog gives this leg's IK (RobotDog::RobotDog() -> RobotDog_Leg), so the hinges and the controller agree.
  LegJointConfigs const joints = config->legJoints( leg_id );

  phys::JointLimits lim0( joints.abduction.min_angle_deg, joints.abduction.max_angle_deg );
  phys::JointLimits lim1( joints.hip      .min_angle_deg, joints.hip      .max_angle_deg );
  phys::JointLimits lim2( joints.knee     .min_angle_deg, joints.knee     .max_angle_deg );

  joint0.enableAngleLimit( lim0 );
  joint1.enableAngleLimit( lim1 );
  joint2.enableAngleLimit( lim2 );

  ActuatorConfig const& act0 = config->actuators.abduction;
  ActuatorConfig const& act1 = config->actuators.hip;
  ActuatorConfig const& act2 = config->actuators.knee;

  motor0 = new MotorJointController( joint0, lim0, act0.max_velocity_deg_s, act0.no_load_speed_deg_s, act0.max_torque_nm, act0.stall_torque_nm ); // abduction
  motor1 = new MotorJointController( joint1, lim1, act1.max_velocity_deg_s, act1.no_load_speed_deg_s, act1.max_torque_nm, act1.stall_torque_nm ); // hip
  motor2 = new MotorJointController( joint2, lim2, act2.max_velocity_deg_s, act2.no_load_speed_deg_s, act2.max_torque_nm, act2.stall_torque_nm ); // knee
}

LegActuatorsSim::Setup LegSimPlant::makeActuatorsSetup() const
{
  LegActuatorsSim::Setup setup;
  setup.motor0 = motor0;
  setup.motor1 = motor1;
  setup.motor2 = motor2;
  return setup;
}


// ----------------------------------------------------------------- RobotDogSim

RobotDogSim::RobotDogSim( phys::PhysicsWorld* phys_world, RobotDogConfig const& config, RobotMovingMode moving_mode, bool add_object )
  : phys::ArticulatedBody( phys_world )

  , config ( config )

  , body ( createRigidBody( 0x555555 ) )

  , plant_fl ( this, this->config, DogLegId::FrontLeft , this->config.leg_origin_fl_mm, true  )
  , plant_fr ( this, this->config, DogLegId::FrontRight, this->config.leg_origin_fr_mm, true  )
  , plant_rl ( this, this->config, DogLegId::RearLeft  , this->config.leg_origin_rl_mm, false )
  , plant_rr ( this, this->config, DogLegId::RearRight , this->config.leg_origin_rr_mm, false )
{
  Vector3 const p1 = this->config.leg_origin_fl_mm;
  Vector3 const p2 = this->config.leg_origin_fr_mm;
  Vector3 const p3 = this->config.leg_origin_rl_mm;
  Vector3 const p4 = this->config.leg_origin_rr_mm;

  body.addBoxByDiagonal( 3000, Vector3( -250, -110, 410 ), Vector3( 250, 110, 390 ) );
  body.addCylinderBySegment( 500, p1 + Vector3( -127, 0, 0 ), p1 + Vector3( -50, 0, 0 ), 110 );
  body.addCylinderBySegment( 500, p2 + Vector3( -127, 0, 0 ), p2 + Vector3( -50, 0, 0 ), 110 );
  body.addCylinderBySegment( 500, p3 + Vector3(  127, 0, 0 ), p3 + Vector3(  50, 0, 0 ), 110 );
  body.addCylinderBySegment( 500, p4 + Vector3(  127, 0, 0 ), p4 + Vector3(  50, 0, 0 ), 110 );

  plant_fl.createBodies();
  plant_fr.createBodies();
  plant_rl.createBodies();
  plant_rr.createBodies();

  rebuildPhysicalParameters_afterAllBodiesCreating();

  plant_fl.createJointsAndMotors( body );
  plant_fr.createJointsAndMotors( body );
  plant_rl.createJointsAndMotors( body );
  plant_rr.createJointsAndMotors( body );

  finishInitializing();

  // The plant is ready - now the shared controller can be created on top of it.
  RobotDogSetup setup;
  setup.leg_fl = plant_fl.makeActuatorsSetup();
  setup.leg_fr = plant_fr.makeActuatorsSetup();
  setup.leg_rl = plant_rl.makeActuatorsSetup();
  setup.leg_rr = plant_rr.makeActuatorsSetup();

  dog = new RobotDog( setup, this->config, moving_mode );

  // Latch the trunk COM while it is still the DESIGN-frame one.
  // rebuildPhysicalParameters_afterAllShapesAdded() shifts every shape so that the COM lands at the local origin,
  // and from then on localPointToWorld() expects points measured from the COM, not from the (0,0,0) the geometry was authored around.
  // Nothing has moved the assembly yet, so centerOfMassPos() here is exactly that design-frame offset.
  body_design_com_m = body.centerOfMassPos();

  if ( add_object )
  {
    // Register with the world right here, instead of leaving it to the caller.
    phys_world->addObject( *this );
  }
}

void RobotDogSim::reset( double start_time_s )
{
  dog->reset( start_time_s );
  dog->init();
}

Vector3 RobotDogSim::legOriginLocal( DogLegId leg_id ) const
{
  // Same two corrections as drawLegGoalPoints():
  // leg origins are DESIGN-frame millimeters, while localPointToWorld() wants meters measured from the trunk center of mass.
  return legOf( leg_id ).legOriginBodyMm() / MILLIMETERS_IN_METER - body_design_com_m;
}

bool RobotDogSim::footWorldPos( DogLegId leg_id, Vector3& out_world_m ) const
{
  phys::JointAngles q;

  if ( !const_cast<RobotDog_Leg&>( legOf( leg_id ) ).motors().readJointAnglesRad( q ) )
    return false;

  Vector3 const foot_leg_local = legOf( leg_id ).kinematics().forward( q );

  out_world_m = body.localPointToWorld( legOriginLocal( leg_id ) + foot_leg_local );

  return true;
}

RobotDog_Leg const& RobotDogSim::legOf( DogLegId leg_id ) const
{
  switch ( leg_id )
  {
  case DogLegId::FrontLeft:  return dog->legFL();
  case DogLegId::FrontRight: return dog->legFR();
  case DogLegId::RearLeft:   return dog->legRL();
  default:                   return dog->legRR();
  }
}

RobotDogSim::~RobotDogSim()
{
  delete dog;
}

void RobotDogSim::draw( phys::IPhysicsDrawer const& drawer, Real joints_axis_length ) const
{
  //drawLegGoalPoints( dog->legFL() );

  phys::ArticulatedBody::draw( drawer, joints_axis_length );
}

void RobotDogSim::drawLegGoalPoints( RobotDog_Leg const& leg ) const
{
  // Two separate corrections live in these two lines.
  //
  // 1. Goal points are in the LEG ORIGIN frame - the same frame LegKinematics::forward() returns,
  //    and forward() already adds hip_offset itself (px = hip_offset.x + x_plane).
  // Adding hip_offset here as well counted it twice and drew every point 60 mm off.
  //
  // 2. leg_origin_body_mm is a DESIGN-frame coordinate, but localPointToWorld() expects a point measured from the body center of mass,
  //    which the engine moved to the local origin when it built the trunk.
  //    Without the subtraction every point was drawn body_design_com_m (~400 mm up) away from the leg.
  Vector3 const p0       = leg.legOriginBodyMm() / MILLIMETERS_IN_METER - body_design_com_m;
  Vector3 const p0_world = body.localPointToWorld( p0 );

  for ( RobotDog_Leg::GoalPoint const& gp : leg.goalPoints() )
  {
    Vector3 const p = body.localPointToWorld( p0 + gp.pos_local_m );
    gl::drawLine3( p0_world, p, 0xffffff );
    gl::drawSphere( p, 0.005, 0xff0000 );
  }
}
