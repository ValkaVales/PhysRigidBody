#pragma once

#include <zygo/physics/body/articulated_body.h>
#include <zygo/physics/world/physics_world.h>

using namespace zygo;


class Robot1 : public phys::ArticulatedBody
{
public:
  Robot1( phys::PhysicsWorld* phys_world );

  //void update( double dt );
};

