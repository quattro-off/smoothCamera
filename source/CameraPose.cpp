#include "CameraPose.h"
#include "mathCompat.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "Random.h"
#include "Scene.h"


namespace
{

// Пределы положения камеры: над поверхностью, высота над полом от min_height до max_height.
constexpr double    min_height = 0.5;        // м над полом
constexpr double    max_height = 5.0;        // м над полом

// Откуда случайная поза берёт камеру и точку, в которую камера смотрит.
constexpr double    position_margin = 1.0;   // м, отступ случайной позиции от края поверхности
constexpr double    target_half_size = 8.0;  // м, точка смотрения в квадрате с такой полустороной вокруг центра
constexpr double    target_min_height = 0.0; // м над полом
constexpr double    target_max_height = 3.0; // м над полом

// Половина размера поверхности: в её пределах камере разрешено двигаться по горизонтали.
const double        half_floor = Scene::floor_size * 0.5;

double rad_to_deg(double _radians)
{
    return _radians * 180.0 / std::numbers::pi;
}

}


Vector3 to_raylib(const osg::Vec3d& _v)
{
    // raylib рисует в правосторонней системе: X - вправо, Z - к зрителю.
    // Ось «вперёд» проекта - это -Z у raylib, ось «вправо» - это +X.
    return {float(_v[2]), float(_v[1]), float(-_v[0])};
}

Camera3D make_camera(const osg::Matrixd& _pose, double _fovy)
{
    const osg::Matrixd& matrix = _pose;

    // Оси камеры в осях проекта: строки матрицы поворота и перенос.
    const osg::Vec3d forward(matrix(0, 0), matrix(0, 1), matrix(0, 2));
    const osg::Vec3d up(matrix(1, 0), matrix(1, 1), matrix(1, 2));
    const osg::Vec3d position = matrix.getTrans();

    Camera3D camera = {};
    camera.position = to_raylib(position);
    camera.target = to_raylib(position + forward);
    camera.up = to_raylib(up);
    camera.fovy = float(_fovy);
    camera.projection = CAMERA_PERSPECTIVE;

    return camera;
}

osg::Matrixd limit_pose(const osg::Matrixd& _pose, double _floor_height)
{
    osg::Matrixd pose = _pose;

    osg::Vec3d position = pose.getTrans();
    position[0] = std::clamp(position[0], -half_floor, half_floor);
    position[1] = std::clamp(position[1], _floor_height + min_height, _floor_height + max_height);
    position[2] = std::clamp(position[2], -half_floor, half_floor);
    pose.setTrans(position);

    return pose;
}

osg::Matrixd random_pose(std::mt19937& _rng, double _floor_height)
{
    const float limit = float(half_floor - position_margin);

    const float x = random_float(_rng, -limit, limit);
    const float y = random_float(_rng, float(_floor_height + min_height), float(_floor_height + max_height));
    const float z = random_float(_rng, -limit, limit);

    const float dx = random_float(_rng, -float(target_half_size), float(target_half_size)) - x;
    const float dy = random_float(_rng, float(_floor_height + target_min_height),
                                  float(_floor_height + target_max_height)) - y;
    const float dz = random_float(_rng, -float(target_half_size), float(target_half_size)) - z;

    // Направление на точку: yaw - вправо от +X, pitch - вверх от горизонта.
    // Крена нет: в свободной камере Roll всегда ноль (ТЗ, 1.1).
    const float yaw = rad_to_deg(std::atan2(dz, dx));
    const float pitch = rad_to_deg(std::atan2(dy, std::hypot(dx, dz)));

    return osg::matrixFromEuler(x, y, z, yaw, pitch, 0.0);
}
