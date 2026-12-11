#ifndef CAMERA_POSE__H_
#define CAMERA_POSE__H_

#include <random>

#include "raylib.h"

// Поза камеры в системе координат проекта:
// X - вперёд, Y - вверх, Z - вправо.
struct CameraPose
{
    float       x = 0.f;        // м
    float       y = 0.f;
    float       z = 0.f;

    // Углы Эйлера в градусах, применяются по порядку: yaw, затем pitch, затем roll.
    // Ноль - камера смотрит вдоль +X, вверх камеры - +Y.
    float       yaw = 0.f;      // вокруг Y: положительный - поворот вправо
    float       pitch = 0.f;    // вокруг Z: положительный - нос вверх
    float       roll = 0.f;     // вокруг X: положительный - крен вправо
};

// Камера raylib, стоящая в этой позе.
Camera3D     make_camera(const CameraPose& _pose);

// Ограничивает позицию камеры пределами, в которых ей разрешено находиться:
// по горизонтали - в пределах поверхности, по высоте - от min_height до max_height.
// Углы не меняются.
CameraPose   limit_pose(const CameraPose& _pose);

// Случайная поза в разрешённых пределах: камера стоит в случайном месте над полом
// и смотрит в случайную точку над полом.
CameraPose   random_pose(std::mt19937& _rng);

#endif
