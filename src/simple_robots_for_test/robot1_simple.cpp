#include "robot1_simple.h"
#include "physics_engine/physics_world.h"


Robot1::Robot1( PhysicsWorld* phys_world )
  : ComplexObject3D( phys_world )
{
  RigidObject3D& obj0 = createRigidObject( 0xff0000 );
  RigidObject3D& obj1 = createRigidObject( 0x0000ff );
  RigidObject3D& obj2 = createRigidObject( 0x00ff00 );

  obj0.addCapsuleBySegment( 2000.0, Vector3( -200, 0, 0 ), Vector3(   0, 0, 0 ), 10 );
  obj1.addCapsuleBySegment( 2000.0, Vector3(    0, 0, 0 ), Vector3( 200, 0, 0 ), 10 );
  obj2.addCapsuleBySegment( 2000.0, Vector3(  200, 0, 0 ), Vector3( 400, 0, 0 ), 10 );

  obj0.rebuildPhysicalParameters();
  obj1.rebuildPhysicalParameters();
  obj2.rebuildPhysicalParameters();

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
  ComplexObject3D::updateInertia();
  ComplexObject3D::processTick( dt );
}
*/
