#pragma once

#include "complex_object.h"
#include "contact_point.h"
#include "terrain.h"
#include <vector>

#include <zygo/math/vector/vec3.h>

using namespace zygo;

/*
class PhysicsWorld
{
private:
  std::vector<ComplexObject3D*> complex_objects;
  std::vector<RigidObject3D*> standalone_bodies;
  std::vector<ContactConstraint> contacts;

  Vector3 gravity = Vector3(0.0, 0.0, -9.81);

public:
  void update(double dt);
};
*/


// Мир физики: владеет ссылками на ComplexObject3D-ы и террейн, прикладывает гравитацию, ищет контакты стоп с грунтом.
// и прогоняет общий velocity-solve (суставы + контакты вместе).
//
// Объекты и террейн НЕ принадлежат миру (не удаляются им) — мир хранит только указатели. Время жизни обеспечивает вызывающий код.
class PhysicsWorld
{
private:
  std::vector<ComplexObject3D*> objects;        // не владеем
  ITerrain* terrain; // не владеем

  std::vector<ContactSphere> contact_spheres;
  std::vector<ContactPoint>  contacts;       // пересоздаётся каждый подшаг

  Vector3 gravity;
  double  friction_mu;
  double  restitution_coeff;
  int     velocity_iterations;
  int     position_iterations;
  int     substeps;

  SolverIterationStatistics velocity_solver_statistics;
  SolverIterationStatistics position_solver_statistics;

  long long total_calc_time = 0LL;

public:
  PhysicsWorld( ITerrain* terrain );

  void draw() const;

  //
  void setGravity( Vector3 const& g ) { gravity = g; }
  void setTerrain( ITerrain* t )      { terrain = t; }

  void setFrictionMu      ( double mu ) { friction_mu = mu; }
  void setRestitutionCoeff( double e ) { restitution_coeff = e; }

  void setVelocityIterations( int n ) { velocity_iterations = n; }
  void setPositionIterations( int n ) { position_iterations = n; }
  void setSubsteps          ( int n ) { substeps = n; }

  //
  Vector3 const& getGravity() const { return gravity; }

  void addObject( ComplexObject3D& obj );

  // world_center — текущая мировая позиция центра сферы; мир запоминает её относительно ЦМ тела один раз при регистрации.
  void addContactSphere( RigidObject3D& body, Vector3 center_world_mm, double radius_mm );

  //
  void processTick( double dt );

  // Диагностика.
  int activeContactsCount() const { return (int)contacts.size(); }

  SolverIterationStatistics const& velocitySolverStatistics() const { return velocity_solver_statistics; }
  SolverIterationStatistics const& positionSolverStatistics() const { return position_solver_statistics; }

  inline long long totalCalcTime() const { return total_calc_time; }

private:
  void subStep( double dt );

  bool solveContactPositionsOnce();

  void detectContacts();
  void warmStartContacts();

  bool solveContactsCollisionOnce( double dt ); // returns true, если ещё есть ошибка
  bool solveContactsFrictionOnce();             // returns true, если ещё есть ошибка
};
