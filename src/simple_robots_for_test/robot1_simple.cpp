#include "robot1_simple.h"


Robot1::Robot1( phys::PhysicsWorld* phys_world )
  : phys::ArticulatedBody( phys_world )
{
  phys::RigidBody& obj0 = createRigidBody( 0xff0000 );
  phys::RigidBody& obj1 = createRigidBody( 0x0000ff );
  phys::RigidBody& obj2 = createRigidBody( 0x00ff00 );

  obj0.addCapsuleBySegment( 2000.0, Vector3( -200, 0, 0 ), Vector3(   0, 0, 0 ), 10 );
  obj1.addCapsuleBySegment( 2000.0, Vector3(    0, 0, 0 ), Vector3( 200, 0, 0 ), 10 );
  obj2.addCapsuleBySegment( 2000.0, Vector3(  200, 0, 0 ), Vector3( 400, 0, 0 ), 10 );

  obj0.rebuildPhysicalParameters_afterAllShapesAdded();
  obj1.rebuildPhysicalParameters_afterAllShapesAdded();
  obj2.rebuildPhysicalParameters_afterAllShapesAdded();

  obj0.addAngularSpeed( Vector3( 0.0, 1.0, 0.0 ) );

  phys_world->addContactSphere( obj0, Vector3( -200, 0, 0 ), 20 );
  //phys_world->addContactSphere( obj1, Vector3(    0, 0, 0 ), 20 );
  phys_world->addContactSphere( obj2, Vector3(  400, 0, 0 ), 20 );

  //
  createJoint( &obj0, &obj1, Vector3(   0.0, 0.0, 0.0 ), Vector3( 0.0, 1.0, 0.5 ) );
  createJoint( &obj1, &obj2, Vector3( 200.0, 0.0, 0.0 ), Vector3( 0.0, 1.0, 0.5 ) );

  finishInitializing();
}

/*
void Robot1::update( double dt )
{
  phys::ArticulatedBody::updateInertia();
  phys::ArticulatedBody::processTick( dt );
}
*/
