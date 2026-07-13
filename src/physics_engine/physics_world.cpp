#include "physics_world.h"
#include "complex_object.h"
#include "rigid_object3d.h"
#include "terrain.h"
#include "consts_phys.h"

#include <zygo/math/common/scalar.h>
#include <zygogl/zygogl.h>

#include <cmath>
#include <chrono>

using namespace std;


PhysicsWorld::PhysicsWorld( ITerrain* terrain )
  : terrain ( terrain )

  , gravity             ( 0.0, 0.0, -GRAVITY_CONST )
  , friction_mu         ( 0.75 )
  , restitution_coeff   ( 0.0 )   // стопы не должны прыгать, поэтому 0
  , velocity_iterations ( 100 )
  , position_iterations ( 100 )
  , substeps            ( 4 )
{
}

void PhysicsWorld::addObject( ComplexObject3D& obj )
{
  objects.push_back( &obj );
}

void PhysicsWorld::addContactSphere( RigidObject3D& body, Vector3 center_world, double radius )
{
  center_world /= MILLIMETERS_IN_METER;
  radius /= MILLIMETERS_IN_METER;

  ContactSphere cs;
  cs.body         = &body;
  cs.local_center = body.worldPointToLocal( center_world );
  cs.radius       = radius;

  contact_spheres.push_back( cs );
}

void PhysicsWorld::draw() const
{
  for ( auto& cs : contact_spheres )
  {
    Vector3 p = cs.body->localPointToWorld( cs.local_center );

    gl::drawSphere( p, cs.radius, 0xcccccc, 12 );
  }
}


void PhysicsWorld::processTick( double dt )
{
  if ( dt <= 0.0 )
    return;

  auto start = chrono::high_resolution_clock::now();

  int n = max2( 1, substeps );
  double h = dt / n;

  for ( int i = 0; i < n; ++i )
    subStep( h );

  auto end = chrono::high_resolution_clock::now();
  total_calc_time += chrono::duration_cast<chrono::microseconds>( end - start ).count();
}

void PhysicsWorld::subStep( double dt )
{
  // 1) Внешние силы -> скорости (гравитация ДО solve-а).
  for ( auto* co : objects )
    co->applyGravity( gravity, dt );

  // 2) Подготовка суставов (обновляет world-инерцию) + детекция контактов.
  for ( auto* co : objects )
    co->prepareSolve();

  detectContacts();
  warmStartContacts();

#ifdef USE_VELOCITY_SOLVER
  // 3) Общий velocity-solve: суставы и контакты в одном Gauss-Seidel-цикле.
  for ( int i = 0; i < velocity_iterations; ++i )
  {
    velocity_solver_statistics.iterations_count = i + 1;
    bool has_error = false;

    for ( auto* co : objects )
      if ( co->solveVelocitiesOnce( dt ) )
        has_error = true;

#if 1
    solveContactsCollisionOnce( dt );
    solveContactsFrictionOnce();
#else
    if ( solveContactsCollisionOnce( dt ) ) has_error = true;
    if ( solveContactsFrictionOnce() ) has_error = true;
#endif

    //if ( !has_error )
    //  break;
  }

  velocity_solver_statistics.update();
#endif

  // 4) Интегрирование
  for ( auto* co : objects )
    co->integrateVelocities( dt );

  // 5) Position correction для контактов и, опционально, joints.
  for ( auto* co : objects )
    co->updateInertia();

  for ( int i = 0; i < position_iterations; ++i )
  {
    position_solver_statistics.iterations_count = i + 1;
    bool has_error = false;

    // Важно: после каждой position correction геометрия меняется, поэтому контакты лучше пересобрать.
    detectContacts();

    if ( solveContactPositionsOnce() )
      has_error = true;

#ifdef USE_POSITION_SOLVER
    for ( auto* co : objects )
      if ( co->solvePositionsOnce() )
        has_error = true;
#endif

    if ( !has_error )
      break;
  }

  position_solver_statistics.update();

  // 6) Финализация (нормализация кватернионов, world-инерция, общий ЦМ).
  for ( auto* co : objects )
    co->finalizeStep();
}


bool PhysicsWorld::solveContactPositionsOnce()
{
  bool has_error = false;

  for ( auto& c : contacts )
  {
    ContactSphere& cs = *c.sphere;
    RigidObject3D& b  = *cs.body;

    if ( b.isStatic() )
      continue;

    double penetration = c.penetration - CONTACT_POSITION_SLOP;

    if ( penetration <= 0.0 )
      continue;

    double correction = CONTACT_POSITION_BETA * penetration;
    applyMax( correction, MAX_CONTACT_POSITION_CORRECTION );

    double k = b.invEffectiveMassAlong( c.point, c.normal );

    if ( k <= PHYS_EPSILON )
      continue;

    // Нужно получить смещение точки контакта наружу примерно на correction.
    // Смещение точки вдоль normal от псевдо-импульса lambda:
    // delta = k * lambda
    // значит lambda = correction / k.
    double lambda = correction / k;

    Vector3 impulse = c.normal * lambda;

    b.applyPositionImpulseAtWorldPoint( impulse, c.point );

    if ( correction > MIN_CONTACT_POSITION_CORRECTION )
      has_error = true;
  }

  return has_error;
}


void PhysicsWorld::detectContacts()
{
  contacts.clear();

  if ( terrain == nullptr )
  {
    for ( auto& cs : contact_spheres )
      cs.was_in_contact = false;
    return;
  }

  for ( auto& cs : contact_spheres )
  {
    Vector3 world_center = cs.body->localPointToWorld( cs.local_center );

    TerrainContact tc = terrain->querySphere( world_center, cs.radius );

    if ( !tc.hit )
    {
      cs.was_in_contact = false;

      cs.accumulated_normal_impulse = 0.0;
      cs.accumulated_t1_impulse     = 0.0;
      cs.accumulated_t2_impulse     = 0.0;
      continue;
    }

    // Если контакт новый — сбрасываем всё.
    // (Если контакт только появился — сбрасываем накопители. Нечего warm-стартить).
    if ( !cs.was_in_contact )
    {
      cs.accumulated_normal_impulse = 0.0;
      cs.accumulated_t1_impulse     = 0.0;
      cs.accumulated_t2_impulse     = 0.0;
    }
    else
    {
      // Если нормаль сильно изменилась, старое tangent-трение уже относится к другой tangent-плоскости. Сбрасываем только friction.
      double normal_dot = cs.prev_normal * tc.normal;

      if ( normal_dot < 0.98 ) // TODO: make a constant
      {
        cs.accumulated_t1_impulse = 0.0;
        cs.accumulated_t2_impulse = 0.0;
      }
    }

    cs.prev_normal = tc.normal;
    cs.was_in_contact = true;

    ContactPoint c;
    c.sphere      = &cs;
    c.point       = tc.point;
    c.normal      = tc.normal;
    c.penetration = tc.penetration;

    c.normal.buildOrthonormalBasisFromAxis( c.t1, c.t2 );

    // Скорость сближения до контактного отклика (после гравитации, до warm-start).
    Vector3 v = cs.body->pointVelocityWorld( c.point );
    c.vn0 = v * c.normal;

    c.kn  = cs.body->invEffectiveMassAlong( c.point, c.normal );
    c.kt1 = cs.body->invEffectiveMassAlong( c.point, c.t1 );
    c.kt2 = cs.body->invEffectiveMassAlong( c.point, c.t2 );

    contacts.push_back( c );
  }
}

void PhysicsWorld::warmStartContacts()
{
  for ( auto& c : contacts )
  {
    ContactSphere& cs = *c.sphere;

    Vector3 P =
      c.normal * cs.accumulated_normal_impulse
      + c.t1     * cs.accumulated_t1_impulse
      + c.t2     * cs.accumulated_t2_impulse;

    cs.body->applyImpulseAtWorldPoint( P, c.point );
  }
}

bool PhysicsWorld::solveContactsCollisionOnce( double dt )
{
  bool has_error = false;

  for ( auto& c : contacts )
  {
    ContactSphere& cs = *c.sphere;
    RigidObject3D& b  = *cs.body;

    // ------------------------------------------------------------
    // 1. Normal contact impulse
    // 
    // ---------- нормаль (one-sided: импульс только "наружу", acc >= 0)
    if ( c.kn > PHYS_EPSILON )
    {
      Vector3 v = b.pointVelocityWorld( c.point );
      double  vn = v * c.normal; // Speed projection (on the contact normal) length

      // Baumgarte bias: выталкивание из проникновения.
      double bias = 0.0;
      double penetration = c.penetration - CONTACT_SLOP;

      if ( penetration > 0.0 )
      {
        bias = CONTACT_BAUMGARTE_BETA * penetration / dt;
        applyMax( bias, MAX_CONTACT_BIAS_SPEED );
      }

      // Restitution: отскок.
      double restitution_speed = 0.0;
      if ( restitution_coeff > 0.0  &&  c.vn0 < -RESTITUTION_VELOCITY_THRESHOLD ) // c.vn0 < 0 при сближении
        restitution_speed = -restitution_coeff * c.vn0;

      // Хотим либо выталкивание из земли, либо отскок.
      // Целевая нормальная скорость = max( выталкивание, отскок ).
      double target_speed = max2( bias, restitution_speed );

      // c.kn — это J * M^-1 * J^T, то есть обратная эффективная масса.
      double lambda = (target_speed - vn) / c.kn; // == delta_speed * mass  ==  (delta_speed/dt) * mass * dt  ==  F * dt  ==  impulse

      // acceleration
      double old_accumulated_normal_impulse = cs.accumulated_normal_impulse;
      double new_accumulated_normal_impulse = old_accumulated_normal_impulse + lambda;

      applyMin( new_accumulated_normal_impulse, 0.0 ); // Контакт может только толкать, но не тянуть.

      //
      double impulse_delta = new_accumulated_normal_impulse - old_accumulated_normal_impulse;
      cs.accumulated_normal_impulse = new_accumulated_normal_impulse;

      double impulse_len = fabs( impulse_delta );

      if ( !isZero( impulse_len, PHYS_EPSILON ) )
        b.applyImpulseAtWorldPoint( c.normal * impulse_delta, c.point );

      if ( impulse_len > MIN_ERROR_FOR_COLLISION_IMPULSE )
        has_error = true;
    }
  }

  return has_error;
}

#if 0
bool PhysicsWorld::solveContactsFrictionOnce()
{
  bool has_error = false;

  for ( auto& c : contacts )
  {
    ContactSphere& cs = *c.sphere;
    RigidObject3D& b  = *cs.body;

    // ------------------------------------------------------------
    // 2. Friction impulse with circular Coulomb cone
    // 
    // ---------- трение (две касательные, зажим |J_t| <= mu * J_n)
    double max_friction = friction_mu * cs.accumulated_normal_impulse;
    applyMin( max_friction, 0.0 );

    if ( c.kt1 > PHYS_EPSILON )
    {
      Vector3 v = b.pointVelocityWorld( c.point );
      double  vt = v * c.t1;
      double  lambda = -vt / c.kt1;

      double old = cs.accumulated_t1_impulse;
      double now = old + lambda;
      if ( now > max_friction ) now = max_friction;
      if ( now < -max_friction ) now = -max_friction;
      lambda = now - old;
      cs.accumulated_t1_impulse = now;

      b.applyImpulseAtWorldPoint( c.t1 * lambda, c.point );
      if ( fabs( lambda ) > MIN_ERROR_FOR_FRICTION_IMPULSE )
        has_error = true;
    }

    if ( c.kt2 > PHYS_EPSILON )
    {
      Vector3 v = b.pointVelocityWorld( c.point );
      double  vt = v * c.t2;
      double  lambda = -vt / c.kt2;

      double old = cs.accumulated_t2_impulse;
      double now = old + lambda;
      toRange( now, -max_friction, max_friction );

      lambda = now - old;
      cs.accumulated_t2_impulse = now;

      b.applyImpulseAtWorldPoint( c.t2 * lambda, c.point );
      if ( fabs( lambda ) > MIN_ERROR_FOR_FRICTION_IMPULSE )
        has_error = true;
    }
  }

  return has_error;
}

#else

bool PhysicsWorld::solveContactsFrictionOnce()
{
  bool has_error = false;

  for ( auto& c : contacts )
  {
    ContactSphere& cs = *c.sphere;
    RigidObject3D& b  = *cs.body;

    // ------------------------------------------------------------
    // 2. Friction impulse with circular Coulomb cone
    // 
    // ---------- трение (две касательные, зажим |J_t| <= mu * J_n)
    double max_friction = friction_mu * cs.accumulated_normal_impulse;
    applyMin( max_friction, 0.0 );

    // Локальная функция: пытаемся поставить новые накопленные tangent-импульсы; проецируем их внутрь круга |Jt| <= mu * Jn.
    auto setProjectedFrictionImpulse =
      [&]( double wanted_t1, double wanted_t2 ) -> bool
      {
        double old_t1 = cs.accumulated_t1_impulse;
        double old_t2 = cs.accumulated_t2_impulse;

        double new_t1 = wanted_t1;
        double new_t2 = wanted_t2;

        double len = sqrt( sqr(new_t1) + sqr(new_t2) );

        if ( len > max_friction && len > PHYS_EPSILON )
        {
          double scale = max_friction / len;
          new_t1 *= scale;
          new_t2 *= scale;
        }

        double delta_t1 = new_t1 - old_t1;
        double delta_t2 = new_t2 - old_t2;

        cs.accumulated_t1_impulse = new_t1;
        cs.accumulated_t2_impulse = new_t2;

        Vector3 impulse = c.t1 * delta_t1 + c.t2 * delta_t2;

        if ( !isZero( impulse.lengthSqr(), PHYS_EPSILON_SQR ) )
          b.applyImpulseAtWorldPoint( impulse, c.point );

        return fabs( delta_t1 ) > MIN_ERROR_FOR_FRICTION_IMPULSE
            || fabs( delta_t2 ) > MIN_ERROR_FOR_FRICTION_IMPULSE;
      };

    // Важно: если normal impulse уменьшился, старое трение может стать больше нового лимита. Сначала ужимаем старый accumulated friction.
    if ( setProjectedFrictionImpulse( cs.accumulated_t1_impulse, cs.accumulated_t2_impulse ) )
      has_error = true;

    // Решаем t1.
    if ( c.kt1 > PHYS_EPSILON && max_friction > 0.0 )
    {
      Vector3 v = b.pointVelocityWorld( c.point );
      double vt1 = v * c.t1;

      double lambda_t1 = -vt1 / c.kt1;

      if ( setProjectedFrictionImpulse( cs.accumulated_t1_impulse + lambda_t1, cs.accumulated_t2_impulse ) )
        has_error = true;
    }

    // Решаем t2.
    if ( c.kt2 > PHYS_EPSILON && max_friction > 0.0 )
    {
      Vector3 v = b.pointVelocityWorld( c.point );
      double vt2 = v * c.t2;

      double lambda_t2 = -vt2 / c.kt2;

      if ( setProjectedFrictionImpulse( cs.accumulated_t1_impulse, cs.accumulated_t2_impulse + lambda_t2 ) )
        has_error = true;
    }
  }

  return has_error;
}

#endif
