#pragma once

#include "rigid_object3d.h"


// Сфера-стопа, зарегистрированная как контактная геометрия.
struct ContactSphere
{
  RigidObject3D* body;

  Vector3 local_center; // относительно ЦМ тела, в body-frame, м
  double  radius;

  // Накопленные импульсы для warm-starting между кадрами.
  double accumulated_normal_impulse = 0.0;
  double accumulated_t1_impulse     = 0.0;
  double accumulated_t2_impulse     = 0.0;

  bool was_in_contact = false;

  Vector3 prev_normal = Vector3( 0.0, 0.0, 1.0 ); // UP vector by default (for flat horizontal terrain)
};

// Активный контакт текущего подшага (пересоздаётся каждый подшаг).
struct ContactPoint
{
  ContactSphere* sphere;

  Vector3 point;       // точка контакта в мире
  Vector3 normal;      // единичная, наружу из грунта
  Vector3 t1, t2;      // касательный базис

  double penetration;
  double vn0;         // нормальная скорость сближения на момент детекции

  // обратные эффективные массы по n, t1, t2
  double kn;
  double kt1;
  double kt2;
};

/*
struct ContactPoint
{
  RigidObject3D* a = nullptr; // тело робота
  RigidObject3D* b = nullptr; // nullptr или static ground

  Vector3 point;
  Vector3 normal; // от поверхности к телу

  double penetration = 0.0;
  double friction = 0.8;
  double restitution = 0.0;

  double accumulated_normal_impulse = 0.0;
  double accumulated_tangent_impulse_1 = 0.0;
  double accumulated_tangent_impulse_2 = 0.0;
};
*/
