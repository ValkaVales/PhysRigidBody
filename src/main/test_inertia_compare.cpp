#include <iostream>
#include <iomanip>
#include <random>
#include <algorithm>
#include <cmath>

#include <zygo/physics/phys_math.h>
#include <zygo/physics/shape/shape_box.h>
#include <zygo/physics/shape/shape_cylinder.h>
#include <zygo/physics/shape/shape_capsule.h>
#include <zygo/physics/phys_consts.h>
#include "test_inertia_compare.h"


static double calcMomentAroundAxis( Matrix const& I, Vector3 const& axis_unit )
{
  Vector3 v = I.multiplyByVector3( axis_unit );
  return axis_unit * v;
}

static Matrix calcWorldInertia( Matrix const& I_local, Quaternion const& q )
{
  Matrix R = q.toRotationMatrix();
  Matrix Rt = R.transpose();
  return R * I_local * Rt;
}

static double relDiff( double a, double b )
{
  double denom = std::max( std::max( std::abs( a ), std::abs( b ) ), 1e-12 );
  return std::abs( a - b ) / denom;
}

void testCompareRodInertias( int N, u32 seed )
{
  std::mt19937 rng( seed );

  // Всё генерируем в "человеческих" единицах:
  // длины в сантиметрах, масса в граммах.
  std::uniform_real_distribution<double> mass_g_dist (  50.0, 5000.0 );  // 50 г .. 5 кг
  std::uniform_real_distribution<double> len_cm_dist (   5.0,  100.0 );  // 5 см .. 1 м
  std::uniform_real_distribution<double> pos_cm_dist ( -80.0,   80.0 );  // центр где угодно рядом
  std::uniform_real_distribution<double> uni01       (   0.0,    1.0 );
  std::uniform_real_distribution<double> uni11       (  -1.0,    1.0 );

  double avg_rel_box_cyl_axial = 0.0;
  double avg_rel_box_cap_axial = 0.0;
  double avg_rel_cyl_cap_axial = 0.0;

  double avg_rel_box_cyl_tr1 = 0.0;
  double avg_rel_box_cap_tr1 = 0.0;
  double avg_rel_cyl_cap_tr1 = 0.0;

  double avg_rel_box_cyl_tr2 = 0.0;
  double avg_rel_box_cap_tr2 = 0.0;
  double avg_rel_cyl_cap_tr2 = 0.0;

  double max_rel_box_cyl_axial = 0.0;
  double max_rel_box_cap_axial = 0.0;
  double max_rel_cyl_cap_axial = 0.0;

  double max_rel_box_cyl_tr1 = 0.0;
  double max_rel_box_cap_tr1 = 0.0;
  double max_rel_cyl_cap_tr1 = 0.0;

  double max_rel_box_cyl_tr2 = 0.0;
  double max_rel_box_cap_tr2 = 0.0;
  double max_rel_cyl_cap_tr2 = 0.0;

  int valid_count = 0;

  for ( int iter = 0; iter < N; ++iter )
  {
    const double mass_g = mass_g_dist( rng );
    const double full_len_cm = len_cm_dist( rng );

    // Диаметр выбираем так, чтобы:
    // 1) был не слишком маленький
    // 2) был меньше длины
    // 3) капсула оставалась валидной: cylinder_len = full_len - diameter > 0
    const double max_diam_cm = std::min( 25.0, full_len_cm * 0.01 );
    const double min_diam_cm = std::min( 1.0, max_diam_cm * 0.5 );

    if ( max_diam_cm <= min_diam_cm )
      continue;

    std::uniform_real_distribution<double> diam_cm_dist( min_diam_cm, max_diam_cm );
    const double diameter_cm = diam_cm_dist( rng );
    const double radius_cm = diameter_cm * 0.5;

    if ( diameter_cm >= full_len_cm )
      continue;

    // Случайное направление
    Vector3 dir;
    while ( true )
    {
      dir = Vector3( uni11( rng ), uni11( rng ), uni11( rng ) );
      if ( dir.lengthSqr() > 1e-12 )
      {
        dir = Vector3::safeNormalized( dir );
        break;
      }
    }

    // Случайный центр
    Vector3 center_cm(
      pos_cm_dist( rng ),
      pos_cm_dist( rng ),
      pos_cm_dist( rng )
    );

    Vector3 half = dir * ( full_len_cm * 0.5 );
    Vector3 p1_cm = center_cm - half;
    Vector3 p2_cm = center_cm + half;

    // Перевод в SI
    const double mass_kg = mass_g / phys::GRAMS_IN_KG;
    const double full_len_m = full_len_cm / phys::MILLIMETERS_IN_METER;
    const double diameter_m = diameter_cm / phys::MILLIMETERS_IN_METER;
    const double radius_m = radius_cm / phys::MILLIMETERS_IN_METER;
    const double cylinder_len_m = full_len_m - 2.0 * radius_m;
    const Vector3 center_m = center_cm / phys::MILLIMETERS_IN_METER;
    const Vector3 p1_m = p1_cm / phys::MILLIMETERS_IN_METER;
    const Vector3 p2_m = p2_cm / phys::MILLIMETERS_IN_METER;

    if ( cylinder_len_m <= BIG_EPSILON )
      continue;

    // Базис сегмента: ось X вдоль палки
    Vector3 xAxis, yAxis, zAxis;
    phys::buildSegmentBasis( p1_m, p2_m, xAxis, yAxis, zAxis );

    Quaternion q = phys::buildQuaternionFromAxes( xAxis, yAxis, zAxis );

    // 1) Прямоугольная палка: L x D x D
    phys::ShapeBox box(
      mass_kg,
      center_m,
      Vector3( full_len_m, diameter_m, diameter_m ),
      q,
      0
    );

    // 2) Цилиндр: длина L, радиус D/2
    // ВАЖНО:
    // Судя по твоему ShapeCylinder::calcLocalInertiaTensorForPart(),
    // его локальная ось инерции направлена вдоль X.
    phys::ShapeCylinder cyl(
      mass_kg,
      center_m,
      Vector3( full_len_m, radius_m, 0.0 ),
      q,
      0
    );

    // 3) Капсула: полная длина L, радиус D/2
    phys::ShapeCapsule cap(
      mass_kg,
      center_m,
      cylinder_len_m,
      radius_m,
      q,
      0
    );

    Matrix I_box_local = box.calcLocalInertiaTensorForPart();
    Matrix I_cyl_local = cyl.calcLocalInertiaTensorForPart();
    Matrix I_cap_local = cap.calcLocalInertiaTensorForPart();

    Matrix I_box_world = calcWorldInertia( I_box_local, q );
    Matrix I_cyl_world = calcWorldInertia( I_cyl_local, q );
    Matrix I_cap_world = calcWorldInertia( I_cap_local, q );

    // Сравниваем моменты вокруг осей сегмента
    double J_box_axial = calcMomentAroundAxis( I_box_world, xAxis );
    double J_cyl_axial = calcMomentAroundAxis( I_cyl_world, xAxis );
    double J_cap_axial = calcMomentAroundAxis( I_cap_world, xAxis );

    double J_box_tr1 = calcMomentAroundAxis( I_box_world, yAxis );
    double J_cyl_tr1 = calcMomentAroundAxis( I_cyl_world, yAxis );
    double J_cap_tr1 = calcMomentAroundAxis( I_cap_world, yAxis );

    double J_box_tr2 = calcMomentAroundAxis( I_box_world, zAxis );
    double J_cyl_tr2 = calcMomentAroundAxis( I_cyl_world, zAxis );
    double J_cap_tr2 = calcMomentAroundAxis( I_cap_world, zAxis );

    double r_box_cyl_axial = relDiff( J_box_axial, J_cyl_axial );
    double r_box_cap_axial = relDiff( J_box_axial, J_cap_axial );
    double r_cyl_cap_axial = relDiff( J_cyl_axial, J_cap_axial );

    double r_box_cyl_tr1 = relDiff( J_box_tr1, J_cyl_tr1 );
    double r_box_cap_tr1 = relDiff( J_box_tr1, J_cap_tr1 );
    double r_cyl_cap_tr1 = relDiff( J_cyl_tr1, J_cap_tr1 );

    double r_box_cyl_tr2 = relDiff( J_box_tr2, J_cyl_tr2 );
    double r_box_cap_tr2 = relDiff( J_box_tr2, J_cap_tr2 );
    double r_cyl_cap_tr2 = relDiff( J_cyl_tr2, J_cap_tr2 );

    avg_rel_box_cyl_axial += r_box_cyl_axial;
    avg_rel_box_cap_axial += r_box_cap_axial;
    avg_rel_cyl_cap_axial += r_cyl_cap_axial;

    avg_rel_box_cyl_tr1 += r_box_cyl_tr1;
    avg_rel_box_cap_tr1 += r_box_cap_tr1;
    avg_rel_cyl_cap_tr1 += r_cyl_cap_tr1;

    avg_rel_box_cyl_tr2 += r_box_cyl_tr2;
    avg_rel_box_cap_tr2 += r_box_cap_tr2;
    avg_rel_cyl_cap_tr2 += r_cyl_cap_tr2;

    max_rel_box_cyl_axial = std::max( max_rel_box_cyl_axial, r_box_cyl_axial );
    max_rel_box_cap_axial = std::max( max_rel_box_cap_axial, r_box_cap_axial );
    max_rel_cyl_cap_axial = std::max( max_rel_cyl_cap_axial, r_cyl_cap_axial );

    max_rel_box_cyl_tr1 = std::max( max_rel_box_cyl_tr1, r_box_cyl_tr1 );
    max_rel_box_cap_tr1 = std::max( max_rel_box_cap_tr1, r_box_cap_tr1 );
    max_rel_cyl_cap_tr1 = std::max( max_rel_cyl_cap_tr1, r_cyl_cap_tr1 );

    max_rel_box_cyl_tr2 = std::max( max_rel_box_cyl_tr2, r_box_cyl_tr2 );
    max_rel_box_cap_tr2 = std::max( max_rel_box_cap_tr2, r_box_cap_tr2 );
    max_rel_cyl_cap_tr2 = std::max( max_rel_cyl_cap_tr2, r_cyl_cap_tr2 );

    ++valid_count;

    // Иногда печатаем подробности по конкретной итерации
    if ( iter < 5 )
    {
      std::cout
        << "\nIter " << iter
        << " | mass_g=" << mass_g
        << " | L_cm=" << full_len_cm
        << " | D_cm=" << diameter_cm
        << "\n"
        << "  axial:  box=" << J_box_axial
        << " cyl=" << J_cyl_axial
        << " cap=" << J_cap_axial
        << "\n"
        << "  tr1:    box=" << J_box_tr1
        << " cyl=" << J_cyl_tr1
        << " cap=" << J_cap_tr1
        << "\n"
        << "  tr2:    box=" << J_box_tr2
        << " cyl=" << J_cyl_tr2
        << " cap=" << J_cap_tr2
        << "\n";
    }
  }

  if ( valid_count == 0 )
  {
    std::cout << "No valid test cases generated.\n";
    return;
  }

  avg_rel_box_cyl_axial /= valid_count;
  avg_rel_box_cap_axial /= valid_count;
  avg_rel_cyl_cap_axial /= valid_count;

  avg_rel_box_cyl_tr1 /= valid_count;
  avg_rel_box_cap_tr1 /= valid_count;
  avg_rel_cyl_cap_tr1 /= valid_count;

  avg_rel_box_cyl_tr2 /= valid_count;
  avg_rel_box_cap_tr2 /= valid_count;
  avg_rel_cyl_cap_tr2 /= valid_count;

  std::cout << std::fixed << std::setprecision( 6 );

  std::cout << "\n========================================\n";
  std::cout << "Inertia compare test finished\n";
  std::cout << "Valid cases: " << valid_count << "\n";

  std::cout << "\nAverage relative differences:\n";
  std::cout << "  axial  box-cyl = " << avg_rel_box_cyl_axial << "\n";
  std::cout << "  axial  box-cap = " << avg_rel_box_cap_axial << "\n";
  std::cout << "  axial  cyl-cap = " << avg_rel_cyl_cap_axial << "\n";

  std::cout << "  tr1    box-cyl = " << avg_rel_box_cyl_tr1 << "\n";
  std::cout << "  tr1    box-cap = " << avg_rel_box_cap_tr1 << "\n";
  std::cout << "  tr1    cyl-cap = " << avg_rel_cyl_cap_tr1 << "\n";

  std::cout << "  tr2    box-cyl = " << avg_rel_box_cyl_tr2 << "\n";
  std::cout << "  tr2    box-cap = " << avg_rel_box_cap_tr2 << "\n";
  std::cout << "  tr2    cyl-cap = " << avg_rel_cyl_cap_tr2 << "\n";

  std::cout << "\nMaximum relative differences:\n";
  std::cout << "  axial  box-cyl = " << max_rel_box_cyl_axial << "\n";
  std::cout << "  axial  box-cap = " << max_rel_box_cap_axial << "\n";
  std::cout << "  axial  cyl-cap = " << max_rel_cyl_cap_axial << "\n";

  std::cout << "  tr1    box-cyl = " << max_rel_box_cyl_tr1 << "\n";
  std::cout << "  tr1    box-cap = " << max_rel_box_cap_tr1 << "\n";
  std::cout << "  tr1    cyl-cap = " << max_rel_cyl_cap_tr1 << "\n";

  std::cout << "  tr2    box-cyl = " << max_rel_box_cyl_tr2 << "\n";
  std::cout << "  tr2    box-cap = " << max_rel_box_cap_tr2 << "\n";
  std::cout << "  tr2    cyl-cap = " << max_rel_cyl_cap_tr2 << "\n";
  std::cout << "========================================\n";
}


static double getM( Matrix const& A, int r, int c )
{
  return A.get( r * 3 + c );
}

static double trace3( Matrix const& A )
{
  return getM( A, 0, 0 ) + getM( A, 1, 1 ) + getM( A, 2, 2 );
}

static bool nearlyEqual( double a, double b, double eps_abs = 1e-10, double eps_rel = 1e-8 )
{
  double d = std::abs( a - b );
  if ( d <= eps_abs )
    return true;

  double scale = std::max( std::max( std::abs( a ), std::abs( b ) ), 1.0 );
  return d <= eps_rel * scale;
}

static bool isSymmetric3x3( Matrix const& A, double eps_abs = 1e-10, double eps_rel = 1e-8 )
{
  return
    nearlyEqual( getM( A, 0, 1 ), getM( A, 1, 0 ), eps_abs, eps_rel ) &&
    nearlyEqual( getM( A, 0, 2 ), getM( A, 2, 0 ), eps_abs, eps_rel ) &&
    nearlyEqual( getM( A, 1, 2 ), getM( A, 2, 1 ), eps_abs, eps_rel );
}

static double momentAroundAxis( Matrix const& I, Vector3 axis_unit )
{
  axis_unit = Vector3::safeNormalized( axis_unit );
  Vector3 v = I.multiplyByVector3( axis_unit );
  return axis_unit * v;
}

static void printMatrix3( Matrix const& A, char const* title )
{
  std::cout << title << "\n";
  for ( int r = 0; r < 3; ++r )
  {
    std::cout
      << "  [ "
      << std::setw( 14 ) << getM( A, r, 0 ) << " "
      << std::setw( 14 ) << getM( A, r, 1 ) << " "
      << std::setw( 14 ) << getM( A, r, 2 ) << " ]\n";
  }
}

struct RefCase
{
  std::string name;
  double mass_g;
  double full_len_cm;
  double diameter_cm;
  Vector3 p1_cm;
  Vector3 p2_cm;
  bool expectRodLike;
};

static bool runOneShapeChecks(
  std::string const& shapeName,
  Matrix const& I_local,
  Quaternion const& q,
  Vector3 const& xAxis,
  Vector3 const& yAxis,
  Vector3 const& zAxis,
  bool rodLike,
  bool axialSymmetryExpected
)
{
  bool ok = true;

  auto fail = [&]( std::string const& msg )
    {
      ok = false;
      std::cout << "    FAIL [" << shapeName << "]: " << msg << "\n";
    };

  if ( !isSymmetric3x3( I_local ) )
    fail( "local inertia tensor is not symmetric" );

  double Ixx = getM( I_local, 0, 0 );
  double Iyy = getM( I_local, 1, 1 );
  double Izz = getM( I_local, 2, 2 );

  if ( !( Ixx > 0.0 && Iyy > 0.0 && Izz > 0.0 ) )
    fail( "local diagonal terms must be positive" );

  if ( axialSymmetryExpected )
  {
    if ( !nearlyEqual( Iyy, Izz, 1e-10, 1e-7 ) )
      fail( "expected Iyy == Izz for axis-symmetric shape along X" );
  }

  Matrix I_world = calcWorldInertia( I_local, q );

  if ( !isSymmetric3x3( I_world ) )
    fail( "world inertia tensor is not symmetric" );

  if ( !nearlyEqual( trace3( I_local ), trace3( I_world ), 1e-10, 1e-8 ) )
    fail( "trace must be invariant under rotation" );

  double Jx = momentAroundAxis( I_world, xAxis );
  double Jy = momentAroundAxis( I_world, yAxis );
  double Jz = momentAroundAxis( I_world, zAxis );

  if ( rodLike )
  {
    if ( !( Jx < Jy && Jx < Jz ) )
      fail( "for a long rod, axial inertia should be less than transverse inertia" );
  }

  return ok;
}

static bool runOneReferenceCase( RefCase const& tc )
{
  std::cout << "\n=== Reference case: " << tc.name << " ===\n";

  const double mass_kg = tc.mass_g / phys::GRAMS_IN_KG;
  const double full_len_m = tc.full_len_cm / phys::MILLIMETERS_IN_METER;
  const double diameter_m = tc.diameter_cm / phys::MILLIMETERS_IN_METER;
  const double radius_m = diameter_m * 0.5;
  const double cylinder_len_m = full_len_m - 2.0 * radius_m;

  if ( cylinder_len_m <= BIG_EPSILON )
  {
    std::cout << "  SKIP: capsule cylinder length <= 0\n";
    return false;
  }

  Vector3 p1 = tc.p1_cm / phys::MILLIMETERS_IN_METER;
  Vector3 p2 = tc.p2_cm / phys::MILLIMETERS_IN_METER;
  Vector3 center = ( p1 + p2 ) * 0.5;

  Vector3 xAxis, yAxis, zAxis;
  phys::buildSegmentBasis( p1, p2, xAxis, yAxis, zAxis );
  Quaternion q = phys::buildQuaternionFromAxes( xAxis, yAxis, zAxis );

  phys::ShapeBox box(
    mass_kg,
    center,
    Vector3( full_len_m, diameter_m, diameter_m ),
    q,
    0
  );

  phys::ShapeCylinder cyl(
    mass_kg,
    center,
    Vector3( full_len_m, radius_m, 0.0 ),
    q,
    0
  );

  phys::ShapeCapsule cap(
    mass_kg,
    center,
    cylinder_len_m,
    radius_m,
    q,
    0
  );

  Matrix I_box = box.calcLocalInertiaTensorForPart();
  Matrix I_cyl = cyl.calcLocalInertiaTensorForPart();
  Matrix I_cap = cap.calcLocalInertiaTensorForPart();

  bool ok = true;

  if ( !runOneShapeChecks( "BOX", I_box, q, xAxis, yAxis, zAxis, tc.expectRodLike, false ) )
    ok = false;
  if ( !runOneShapeChecks( "CYLINDER", I_cyl, q, xAxis, yAxis, zAxis, tc.expectRodLike, true ) )
    ok = false;
  if ( !runOneShapeChecks( "CAPSULE", I_cap, q, xAxis, yAxis, zAxis, tc.expectRodLike, true ) )
    ok = false;

  if ( tc.expectRodLike )
  {
    double box_ax = getM( I_box, 0, 0 );
    double cyl_ax = getM( I_cyl, 0, 0 );
    double cap_ax = getM( I_cap, 0, 0 );

    double box_tr = 0.5 * ( getM( I_box, 1, 1 ) + getM( I_box, 2, 2 ) );
    double cyl_tr = 0.5 * ( getM( I_cyl, 1, 1 ) + getM( I_cyl, 2, 2 ) );
    double cap_tr = 0.5 * ( getM( I_cap, 1, 1 ) + getM( I_cap, 2, 2 ) );

    auto rel = []( double a, double b )
      {
        double s = std::max( std::max( std::abs( a ), std::abs( b ) ), 1e-12 );
        return std::abs( a - b ) / s;
      };

    double r_box_cyl_tr = rel( box_tr, cyl_tr );
    double r_box_cap_tr = rel( box_tr, cap_tr );
    double r_cyl_cap_tr = rel( cyl_tr, cap_tr );

    std::cout
      << "  transverse relative diff: "
      << "box-cyl=" << r_box_cyl_tr
      << "  box-cap=" << r_box_cap_tr
      << "  cyl-cap=" << r_cyl_cap_tr
      << "\n";

    if ( r_box_cyl_tr > 0.15 )
    {
      ok = false;
      std::cout << "    FAIL [COMPARE]: thin rod expected: box and cylinder transverse inertias differ too much\n";
    }

    if ( r_cyl_cap_tr > 0.15 )
    {
      ok = false;
      std::cout << "    FAIL [COMPARE]: thin rod expected: cylinder and capsule transverse inertias differ too much\n";
    }

    std::cout
      << "  axial local: box=" << box_ax
      << " cyl=" << cyl_ax
      << " cap=" << cap_ax
      << "\n";

    std::cout
      << "  trans local(avg): box=" << box_tr
      << " cyl=" << cyl_tr
      << " cap=" << cap_tr
      << "\n";
  }

  if ( !ok )
  {
    printMatrix3( I_box, "  I_box_local:" );
    printMatrix3( I_cyl, "  I_cyl_local:" );
    printMatrix3( I_cap, "  I_cap_local:" );
  }

  std::cout << ( ok ? "  RESULT: OK\n" : "  RESULT: FAILED\n" );
  return ok;
}

void testReferenceInertiaCases()
{
  std::vector<RefCase> cases;

  // Тонкая длинная палка вдоль X
  cases.push_back( RefCase{
    "thin rod along X",
    800.0,       // g
    80.0,        // cm
    4.0,         // cm
    Vector3( -40.0, 0.0, 0.0 ),
    Vector3(  40.0, 0.0, 0.0 ),
    true
    } );

  // Тонкая длинная палка вдоль Y
  cases.push_back( RefCase{
    "thin rod along Y",
    800.0,
    80.0,
    4.0,
    Vector3( 0.0, -40.0, 0.0 ),
    Vector3( 0.0,  40.0, 0.0 ),
    true
    } );

  // Тонкая длинная палка вдоль Z
  cases.push_back( RefCase{
    "thin rod along Z",
    800.0,
    80.0,
    4.0,
    Vector3( 0.0, 0.0, -40.0 ),
    Vector3( 0.0, 0.0,  40.0 ),
    true
    } );

  // Диагональ в пространстве
  cases.push_back( RefCase{
    "thin rod diagonal XYZ",
    800.0,
    90.0,
    3.0,
    Vector3( -20.0, -25.0, -30.0 ),
    Vector3(  32.0,  40.0,  35.0 ),
    true
    } );

  // Толстая короткая
  cases.push_back( RefCase{
    "thick short rod",
    1200.0,
    18.0,
    10.0,
    Vector3( -9.0, 15.0, 5.0 ),
    Vector3(  9.0, 15.0, 5.0 ),
    false
    } );

  // Почти шарообразная
  cases.push_back( RefCase{
    "almost spherical",
    1000.0,
    12.0,
    8.0,
    Vector3( 5.0, 5.0, -6.0 ),
    Vector3( 5.0, 5.0,  6.0 ),
    false
    } );

  int okCount = 0;
  int total = 0;

  for ( size_t i = 0; i < cases.size(); ++i )
  {
    ++total;
    if ( runOneReferenceCase( cases[i] ) )
      ++okCount;
  }

  std::cout
    << "\n========================================\n"
    << "Reference inertia tests: " << okCount << " / " << total << " passed\n"
    << "========================================\n";
}

