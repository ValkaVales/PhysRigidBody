#pragma once

#include <zygo/math/vector/vec3.h>
#include <vector>

using namespace zygo;


// Результат запроса "сфера против грунта".
struct TerrainContact
{
  bool    hit         = false;
  Vector3 normal;             // единичная, наружу из грунта (вверх, к центру сферы)
  Vector3 point;              // точка контакта на поверхности, в мире
  double  penetration = 0.0;  // > 0 => глубина проникновения сферы в грунт
};


// Общий интерфейс грунта. Всё в метрах, +Z вверх.
class ITerrain
{
public:
  virtual ~ITerrain() = default;

  virtual void draw() const = 0;

  // Запрос пересечения сферы (центр, радиус) с грунтом.
  virtual TerrainContact querySphere( Vector3 const& center, double radius ) const = 0;

  // Высота поверхности в точке (x, y).
  virtual double heightAt( double x, double y ) const = 0;
};


// Бесконечная горизонтальная плоскость z = ground_z, нормаль +Z.
// Тривиальный случай "ровной поверхности".
class FlatGround : public ITerrain
{
private:
  double ground_z;

public:
  explicit FlatGround( double ground_z_mm = 0.0 );

  void draw() const;

  double heightAt( double /*x*/, double /*y*/ ) const override { return ground_z; }

  TerrainContact querySphere( Vector3 const& center, double radius ) const override;
};


// Регулярная сетка высот над плоскостью XY (высоты вдоль +Z).
// heights[ iy * nx + ix ], узел (ix,iy) находится в мире на
//   ( origin_x + ix*cell, origin_y + iy*cell ).
class HeightField : public ITerrain
{
private:
  double origin_x;
  double origin_y;
  double cell;   // размер ячейки, м (квадратные ячейки)
  int    nx;
  int    ny;

  std::vector<double> heights;

  double sampleClamped( int ix, int iy ) const;

public:
  HeightField( double origin_x, double origin_y, double cell, int nx, int ny, double init_h = 0.0 );

  int    sizeX()    const { return nx; }
  int    sizeY()    const { return ny; }
  double cellSize() const { return cell; }

  void setHeight( int ix, int iy, double h );

  void draw() const;

  // Заполнить из функции h = f( x, y ) (мировые координаты, метры).
  template <typename F>
  void fillFromFunction( F&& f )
  {
    for ( int iy = 0; iy < ny; ++iy )
      for ( int ix = 0; ix < nx; ++ix )
        heights[iy * nx + ix] = f( origin_x + ix * cell, origin_y + iy * cell );
  }

  double  heightAt( double x, double y ) const override; // билинейная интерполяция
  Vector3 normalAt( double x, double y ) const;          // нормаль из градиента высот

  TerrainContact querySphere( Vector3 const& center, double radius ) const override;
};

