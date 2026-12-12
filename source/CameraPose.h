#ifndef CAMERA_POSE__H_
#define CAMERA_POSE__H_

#include <random>

#include <osg/Matrixd>
#include "raylib.h"

// Поза камеры в системе координат проекта:
// X - вперёд, Y - вверх, Z - вправо.
// В матрице хранятся положение и ориентация камеры (перенос - в последней строке).
struct CameraPose
{
    osg::Matrixd pose;
};

// Поза по положению (м) и углам Эйлера (градусы). Углы применяются по порядку:
// yaw, затем pitch, затем roll. Ноль - камера смотрит вдоль +X, вверх камеры - +Y.
//   yaw   - вокруг Y: положительный - поворот вправо
//   pitch - вокруг Z: положительный - нос вверх
//   roll  - вокруг X: положительный - крен вправо
CameraPose   make_pose(double _x, double _y, double _z, double _yaw, double _pitch, double _roll);

// Положение камеры из матрицы, м.
osg::Vec3d  pose_position(const CameraPose& _pose);

// Углы Эйлера из матрицы, градусы: (yaw, pitch, roll) в компонентах (x, y, z).
// Диапазоны: yaw и roll от -180 до 180, pitch от -90 до 90.
osg::Vec3d  pose_angles(const CameraPose& _pose);

// Вектор в осях raylib (X - вправо, Z - к зрителю), соответствующий вектору _v в осях проекта.
Vector3     to_raylib(const osg::Vec3d& _v);

// Камера raylib, стоящая в этой позе.
Camera3D     make_camera(const CameraPose& _pose);

// Ограничивает положение камеры пределами, в которых ей разрешено находиться:
// по горизонтали - в пределах поверхности, по высоте - от min_height до max_height.
// Ориентация не меняется.
CameraPose   limit_pose(const CameraPose& _pose);

// Случайная поза в разрешённых пределах: камера стоит в случайном месте над полом
// и смотрит в случайную точку над полом.
CameraPose   random_pose(std::mt19937& _rng);

#endif
