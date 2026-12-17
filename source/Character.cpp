#include "Character.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "Scene.h"
#include "mathCompat.h"


namespace
{

// Наклон головы не дальше 89° от горизонта: у полюса рыскание теряет смысл.
constexpr double      head_pitch_limit = 89.0;   // град

constexpr double      rad_in_deg = std::numbers::pi / 180.0;
constexpr double      deg_in_rad = 180.0 / std::numbers::pi;
constexpr double      two_pi = 2.0 * std::numbers::pi;

// Отступ от края пола, ближе которого персонаж не подходит: до угла руки 0.46 м от точки
// стояния, поэтому с таким отступом модель целиком остаётся на полу при любом повороте.
constexpr double      floor_margin = 0.5;     // м
constexpr double      floor_limit = Scene::floor_size * 0.5 - floor_margin;

// Проекция взгляда камеры на пол короче этой - камера смотрит вертикально.
constexpr double      vertical_look = 0.001;

}


void Character::update(double _dt, const osg::Vec3d& _direction)
{
    // Ноги всегда на уровне пола: персонаж стоит на полу при любой его высоте.
    position[1] = floor_height;

    // Взяты только горизонтальные составляющие, чтобы персонаж шёл по полу.
    const double length = std::hypot(_direction.x, _direction.z);
    if (length == 0.0)
        return;

    // Длина не важна: по диагонали персонаж идёт с той же скоростью, что и прямо.
    const osg::Vec3d course(_direction.x / length, 0.0, _direction.z / length);

    // Повернуться лицом по движению.
    yaw = std::atan2(course.z, course.x);

    position += course * (walk_speed * _dt);

    // Не сходить с пола по горизонтали (высота уже прижата к floor_height выше).
    position[0] = std::clamp(position[0], -floor_limit, floor_limit);
    position[2] = std::clamp(position[2], -floor_limit, floor_limit);
}

void Character::turn_head(double _yaw, double _pitch)
{
    head_yaw += _yaw;
    head_pitch = std::clamp(head_pitch + _pitch, -head_pitch_limit * rad_in_deg, head_pitch_limit * rad_in_deg);

    // Оборот не накапливается: разность углов читается напрямую, без приведения по модулю.
    head_yaw = std::remainder(head_yaw, two_pi);
}

osg::Matrixd Character::head() const
{
    // Точка глаз - на оси тела над точкой стояния: поворот корпуса её не смещает.
    // Взгляд не следует за корпусом: камера вращается вокруг персонажа, а не поворачивается с ним.
    return osg::matrixFromEuler(position[0], position[1] + eye_height, position[2]
                                 , head_yaw * deg_in_rad, head_pitch * deg_in_rad, 0.0);
}

Aabb Character::world_bounds() const
{
    // Мировой AABB персонажа: охватывает всё тело в мировых координатах.
    // Тело - прямоугольник высотой height, шириной body_width, глубиной body_width.
    // Центр тела - на position, высота от floor_height до floor_height + height.
    // Поворот корпуса не влияет на AABB (приближённо: охватывающий мировой AABB).

    const double half_width = body_width * 0.5;
    const double half_height = height * 0.5;

    // Минимальные и максимальные координаты в мировых осях.
    const double min_x = position[0] - half_width;
    const double max_x = position[0] + half_width;
    const double min_y = floor_height;
    const double max_y = floor_height + height;
    const double min_z = position[2] - half_width;
    const double max_z = position[2] + half_width;

    return Aabb{{min_x, min_y, min_z}, {max_x, max_y, max_z}};
}

osg::Vec3d move_direction(const osg::Matrixd& _camera, bool _forward, bool _back, bool _left, bool _right)
{
    // Оси камеры в осях проекта - строки матрицы поворота (как в make_camera).
    // Для движения берутся их проекции на пол.
    osg::Vec3d forward(_camera(0, 0), 0.0, _camera(0, 2));
    osg::Vec3d right(_camera(2, 0), 0.0, _camera(2, 2));

    // Камера смотрит вертикально: у взгляда нет проекции на пол, и «вперёд» для игрока -
    // это верх экрана, то есть ось «вверх» камеры.
    if (forward.length2() < vertical_look * vertical_look)
        forward = osg::Vec3d(_camera(1, 0), 0.0, _camera(1, 2));

    forward.normalize();
    right.normalize();

    return forward * double(int(_forward) - int(_back)) + right * double(int(_right) - int(_left));
}
