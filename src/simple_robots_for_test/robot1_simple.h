#pragma once

#include "../physics_engine/complex_object.h"


class Robot1 : public ComplexObject3D
{
public:
  Robot1();

  void update( double dt );
};

