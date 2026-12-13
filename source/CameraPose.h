#ifndef CAMERA_POSE__H_
#define CAMERA_POSE__H_

#include <random>

#include "raylib.h"

#include "PoseMath.h"

// Поле зрения камеры приложения по умолчанию, град (вертикальное).
constexpr double  camera_fovy = 45.0;

// Вектор в осях raylib (X - вправо, Z - к зрителю), соответствующий вектору _v в осях проекта.
Vector3     to_raylib(const osg::Vec3d& _v);

// Камера raylib, стоящая в этой позе, с вертикальным полем зрения _fovy (градусы).
Camera3D     make_camera(const CameraPose& _pose, double _fovy = camera_fovy);

// Ограничивает положение камеры пределами, в которых ей разрешено находиться:
// по горизонтали - в пределах поверхности, по высоте - от min_height до max_height.
// Ориентация не меняется.
CameraPose   limit_pose(const CameraPose& _pose);

// Случайная поза в разрешённых пределах: камера стоит в случайном месте над полом
// и смотрит в случайную точку над полом.
CameraPose   random_pose(std::mt19937& _rng);

#endif
