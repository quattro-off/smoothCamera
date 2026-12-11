#include "CameraPose.h"

#include <cmath>

#include "Random.h"
#include "Scene.h"


namespace
{

// Половина размера поверхности: в её пределах камере разрешено двигаться по горизонтали.
constexpr float     half_floor = Scene::floor_size * 0.5f;


constexpr float     pi = 3.14159265358979f;
constexpr float     camera_fovy = 45.f;      // град

// Пределы позиции камеры: над поверхностью, высота от min_height до max_height.
constexpr float     min_height = 0.5f;       // м
constexpr float     max_height = 5.f;        // м

// Откуда случайная поза берёт камеру и точку, в которую камера смотрит.
constexpr float     position_margin = 1.f;   // м, отступ случайной позиции от края поверхности
constexpr float     target_half_size = 8.f;  // м, точка смотрения в квадрате с такой полустороной вокруг центра
constexpr float     target_min_height = 0.f;
constexpr float     target_max_height = 3.f;
constexpr float     max_roll = 20.f;         // град

float deg_to_rad(float _degrees)
{
    return _degrees * pi / 180.f;
}

float rad_to_deg(float _radians)
{
    return _radians * 180.f / pi;
}

}


Camera3D make_camera(const CameraPose& _pose)
{
    const float yaw = deg_to_rad(_pose.yaw);
    const float pitch = deg_to_rad(_pose.pitch);
    const float roll = deg_to_rad(_pose.roll);

    const float sin_yaw = std::sin(yaw);
    const float cos_yaw = std::cos(yaw);
    const float sin_pitch = std::sin(pitch);
    const float cos_pitch = std::cos(pitch);
    const float sin_roll = std::sin(roll);
    const float cos_roll = std::cos(roll);

    // В системе проекта (X - вперёд, Z - вправо):
    // горизонтальное направление после yaw, затем нос вверх на pitch.
    const float forward_x = cos_pitch * cos_yaw;
    const float forward_y = sin_pitch;
    const float forward_z = cos_pitch * sin_yaw;

    const float right_x = -sin_yaw;       // pitch вращает вокруг Z, вправо не меняется
    const float right_z = cos_yaw;

    // Вверх без крена; крен наклоняет верх камеры к её правому краю.
    const float up_base_x = -sin_pitch * cos_yaw;
    const float up_base_y = cos_pitch;
    const float up_base_z = -sin_pitch * sin_yaw;

    const float up_x = up_base_x * cos_roll + right_x * sin_roll;
    const float up_y = up_base_y * cos_roll;
    const float up_z = up_base_z * cos_roll + right_z * sin_roll;

    // raylib рисует в правосторонней системе: X - вправо, Z - к зрителю.
    // Ось «вперёд» проекта - это -Z у raylib, ось «вправо» - это +X.
    const Vector3 position {_pose.z, _pose.y, -_pose.x};

    Camera3D camera = {};
    camera.position = position;
    camera.target = {position.x + forward_z, position.y + forward_y, position.z - forward_x};
    camera.up = {up_z, up_y, -up_x};
    camera.fovy = camera_fovy;
    camera.projection = CAMERA_PERSPECTIVE;

    return camera;
}

CameraPose limit_pose(const CameraPose& _pose)
{
    CameraPose pose = _pose;

    pose.x = std::clamp(pose.x, -half_floor, half_floor);
    pose.y = std::clamp(pose.y, min_height, max_height);
    pose.z = std::clamp(pose.z, -half_floor, half_floor);

    return pose;
}

CameraPose random_pose(std::mt19937& _rng)
{
    CameraPose pose {};

    const float limit = half_floor - position_margin;

    pose.x = random_float(_rng, -limit, limit);
    pose.y = random_float(_rng, min_height, max_height);
    pose.z = random_float(_rng, -limit, limit);

    const float dx = random_float(_rng, -target_half_size, target_half_size) - pose.x;
    const float dy = random_float(_rng, target_min_height, target_max_height) - pose.y;
    const float dz = random_float(_rng, -target_half_size, target_half_size) - pose.z;

    // Направление на точку: yaw - вправо от +X, pitch - вверх от горизонта.
    pose.yaw = rad_to_deg(std::atan2(dz, dx));
    pose.pitch = rad_to_deg(std::atan2(dy, std::hypot(dx, dz)));
    pose.roll = random_float(_rng, -max_roll, max_roll);

    return pose;
}
