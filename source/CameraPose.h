#ifndef CAMERA_POSE__H_
#define CAMERA_POSE__H_

#include <random>
#include <osg/Matrixd>

#include "raylib.h"



// Поле зрения камеры приложения по умолчанию, град (вертикальное).
constexpr double  camera_fovy = 45.0;

// Вектор в осях raylib (X - вправо, Z - к зрителю), соответствующий вектору _v в осях проекта.
Vector3     to_raylib(const osg::Vec3d& _v);

// Камера raylib, стоящая в этой позе, с вертикальным полем зрения _fovy (градусы).
Camera3D     make_camera(const osg::Matrixd& _pose, double _fovy = camera_fovy);

// Ограничивает положение камеры пределами, в которых ей разрешено находиться:
// по горизонтали - в пределах поверхности, по высоте - от _floor_height + min_height
// до _floor_height + max_height: высоты камеры считаются относительно пола сцены (ТЗ, 1.2).
// Ориентация не меняется.
osg::Matrixd   limit_pose(const osg::Matrixd& _pose, double _floor_height);

// Случайная поза в разрешённых пределах: камера стоит в случайном месте над полом
// на высоте _floor_height и смотрит в случайную точку над этим полом.
// Крена нет: в свободной камере Roll всегда ноль (ТЗ, 1.1).
osg::Matrixd   random_pose(std::mt19937& _rng, double _floor_height);

#endif
