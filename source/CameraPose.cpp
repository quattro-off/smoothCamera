#include "CameraPose.h"

#include <cmath>
#include <numbers>

#include "Random.h"
#include "Scene.h"

// Заголовки osgMath, которые подключает mathCompat.h, дают C4189 (неиспользуемые
// локальные переменные в Matrixf). Предупреждение подавляется только для них.
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4189)
#endif

#include "mathCompat.h"

#if defined(_MSC_VER)
#pragma warning(pop)
#endif


namespace
{

constexpr double    camera_fovy = 45.0;      // град

// Пределы положения камеры: над поверхностью, высота от min_height до max_height.
constexpr double    min_height = 0.5;        // м
constexpr double    max_height = 5.0;        // м

// Откуда случайная поза берёт камеру и точку, в которую камера смотрит.
constexpr double    position_margin = 1.0;   // м, отступ случайной позиции от края поверхности
constexpr double    target_half_size = 8.0;  // м, точка смотрения в квадрате с такой полустороной вокруг центра
constexpr double    target_min_height = 0.0;
constexpr double    target_max_height = 3.0;
constexpr double    max_roll = 20.0;         // град

// Половина размера поверхности: в её пределах камере разрешено двигаться по горизонтали.
const double        half_floor = Scene::floor_size * 0.5;

double deg_to_rad(double _degrees)
{
    return _degrees * std::numbers::pi / 180.0;
}

double rad_to_deg(double _radians)
{
    return _radians * 180.0 / std::numbers::pi;
}

}


CameraPose make_pose(double _x, double _y, double _z, double _yaw, double _pitch, double _roll)
{
    // osg::quatFromEuler() считает углы в другой системе осей: у неё
    // X - вперёд, Y - вправо, Z - вверх (yaw вокруг Z, pitch вокруг Y, roll вокруг X).
    // Оси с нашей системой совпадают только наполовину, поэтому в неё передаются
    // (yaw, -pitch, -roll), а результат пересчитывается в наши оси.
    const osg::Quatd rotation = osg::quatFromEuler(deg_to_rad(_yaw), deg_to_rad(-_pitch), deg_to_rad(-_roll));
    const osg::Matrixd turned(rotation);

    // В строках матрицы поворота лежат оси камеры (в osgMath вектор умножается на
    // матрицу справа), а столбцы - это компоненты в осях системы координат.
    // В системе quatFromEuler оси камеры: (вперёд, вправо, вверх), оси координат: X, Y, Z.
    // Оси quatFromEuler и оси проекта различаются порядком Y и Z, поэтому переставляются и строки, и столбцы.
    constexpr int column_of_axis[3] = {0, 2, 1};

    osg::Matrixd matrix;
    for (int column = 0; column < 3; ++column)
    {
        matrix(0, column) = turned(0, column_of_axis[column]);      // вперёд
        matrix(1, column) = turned(2, column_of_axis[column]);      // вверх
        matrix(2, column) = turned(1, column_of_axis[column]);      // вправо
    }

    matrix(3, 0) = matrix(0, 3) = matrix(1, 3) = matrix(2, 3) = 0.0;
    matrix(3, 3) = 1.0;
    matrix.setTrans(osg::Vec3d(_x, _y, _z));

    return {matrix};
}

osg::Vec3d pose_position(const CameraPose& _pose)
{
    return _pose.pose.getTrans();
}

osg::Vec3d pose_angles(const CameraPose& _pose)
{
    // Обратное преобразование к make_pose(): матрица переводится в систему осей
    // osg::quatFromEuler() перестановкой строк и столбцов (Y <-> Z).
    constexpr int project_axis_of_axis[3] = {0, 2, 1};

    osg::Matrixd turned;
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            turned(row, column) = _pose.pose(project_axis_of_axis[row], project_axis_of_axis[column]);

    // Углы читаются в системе осей osg::quatFromEuler(), см. make_pose(): (yaw, -pitch, -roll).
    const osg::Vec3d angles = osg::eulerFromQuat(osg::quatFromMatrix(turned));

    return {rad_to_deg(angles[0]), rad_to_deg(-angles[1]), rad_to_deg(-angles[2])};
}

Camera3D make_camera(const CameraPose& _pose)
{
    const osg::Matrixd& matrix = _pose.pose;

    // Оси камеры в осях проекта: строки матрицы поворота и перенос.
    const osg::Vec3d forward(matrix(0, 0), matrix(0, 1), matrix(0, 2));
    const osg::Vec3d up(matrix(1, 0), matrix(1, 1), matrix(1, 2));
    const osg::Vec3d position = matrix.getTrans();

    // raylib рисует в правосторонней системе: X - вправо, Z - к зрителю.
    // Ось «вперёд» проекта - это -Z у raylib, ось «вправо» - это +X.
    const auto to_raylib = [](const osg::Vec3d& _v)
        { return Vector3{float(_v[2]), float(_v[1]), float(-_v[0])}; };

    Camera3D camera = {};
    camera.position = to_raylib(position);
    camera.target = to_raylib(position + forward);
    camera.up = to_raylib(up);
    camera.fovy = float(camera_fovy);
    camera.projection = CAMERA_PERSPECTIVE;

    return camera;
}

CameraPose limit_pose(const CameraPose& _pose)
{
    CameraPose pose = _pose;

    osg::Vec3d position = pose_position(pose);
    position[0] = std::clamp(position[0], -half_floor, half_floor);
    position[1] = std::clamp(position[1], min_height, max_height);
    position[2] = std::clamp(position[2], -half_floor, half_floor);
    pose.pose.setTrans(position);

    return pose;
}

CameraPose random_pose(std::mt19937& _rng)
{
    const float limit = float(half_floor - position_margin);

    const float x = random_float(_rng, -limit, limit);
    const float y = random_float(_rng, float(min_height), float(max_height));
    const float z = random_float(_rng, -limit, limit);

    const float dx = random_float(_rng, -float(target_half_size), float(target_half_size)) - x;
    const float dy = random_float(_rng, float(target_min_height), float(target_max_height)) - y;
    const float dz = random_float(_rng, -float(target_half_size), float(target_half_size)) - z;

    // Направление на точку: yaw - вправо от +X, pitch - вверх от горизонта.
    const float yaw = rad_to_deg(std::atan2(dz, dx));
    const float pitch = rad_to_deg(std::atan2(dy, std::hypot(dx, dz)));
    const float roll = random_float(_rng, -float(max_roll), float(max_roll));

    return make_pose(x, y, z, yaw, pitch, roll);
}
