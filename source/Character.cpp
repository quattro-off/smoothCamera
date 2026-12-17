#include "Character.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

#include "raylib.h"

#include "CameraPose.h"
#include "mathCompat.h"
#include "Scene.h"


namespace
{

// Сторона «пикселя» скина: рост модели 32 пикселя (ноги 12, туловище 12, голова 8).
constexpr double      pixel = Character::height / 32.0;      // м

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

// Насколько глаза, нос и рот выступают над лицом: на одной глубине с лицом они спорили бы
// за пиксели экрана (z-fighting).
constexpr double      face_lift = 0.25;       // пиксель

// Цвета модели - близкие к классическому скину Стива.
constexpr Color       skin          {169, 125, 100, 255};
constexpr Color       skin_shadow   {128,  93,  75, 255};     // нос
constexpr Color       mouth         { 95,  69,  55, 255};
constexpr Color       hair          { 49,  48,  43, 255};
constexpr Color       eye_white     {255, 255, 255, 255};
constexpr Color       eye_iris      { 82,  61, 137, 255};
constexpr Color       shirt         { 14, 174, 174, 255};
constexpr Color       trousers      { 73,  70, 151, 255};
constexpr Color       shoes         {107, 107, 107, 255};

// Часть модели: параллелепипед. Центр и размеры - в пикселях скина, в осях персонажа
// (X - вперёд, Y - вверх, Z - вправо), начало - точка, где он стоит.
struct Part
{
    osg::Vec3d     center;
    osg::Vec3d     size;       // глубина, высота, ширина
    Color          color;
};

// Модель стоит, руки вдоль тела. Голова 8x8x8, туловище 8x12x4, руки и ноги 4x12x4
// (ширина x высота x глубина).
const std::array<Part, 16> parts
{{
    // Голова: волосы сверху и на затылке, лицо смотрит вдоль +X.
    {{  0.0, 31.0,  0.0}, { 8.0,  2.0, 8.0}, hair},
    {{ -3.5, 27.0,  0.0}, { 1.0,  6.0, 8.0}, hair},
    {{  0.5, 27.0,  0.0}, { 7.0,  6.0, 8.0}, skin},

    // Глаза (у носа синие, снаружи белые), нос и рот.
    {{  4.0 + face_lift * 0.5, 28.5, -2.5}, {face_lift, 1.0, 1.0}, eye_white},
    {{  4.0 + face_lift * 0.5, 28.5, -1.5}, {face_lift, 1.0, 1.0}, eye_iris},
    {{  4.0 + face_lift * 0.5, 28.5,  1.5}, {face_lift, 1.0, 1.0}, eye_iris},
    {{  4.0 + face_lift * 0.5, 28.5,  2.5}, {face_lift, 1.0, 1.0}, eye_white},
    {{  4.0 + face_lift * 0.5, 27.5,  0.0}, {face_lift, 1.0, 2.0}, skin_shadow},
    {{  4.0 + face_lift * 0.5, 26.5,  0.0}, {face_lift, 1.0, 2.0}, mouth},

    // Туловище и руки.
    {{  0.0, 18.0,  0.0}, { 4.0, 12.0, 8.0}, shirt},
    {{  0.0, 18.0, -6.0}, { 4.0, 12.0, 4.0}, skin},
    {{  0.0, 18.0,  6.0}, { 4.0, 12.0, 4.0}, skin},

    // Ноги: брюки и ботинки.
    {{  0.0,  7.0, -2.0}, { 4.0, 10.0, 4.0}, trousers},
    {{  0.0,  7.0,  2.0}, { 4.0, 10.0, 4.0}, trousers},
    {{  0.0,  1.0, -2.0}, { 4.0,  2.0, 4.0}, shoes},
    {{  0.0,  1.0,  2.0}, { 4.0,  2.0, 4.0}, shoes},
}};

// Грань параллелепипеда: четвёрка углов против часовой стрелки, если смотреть на грань
// снаружи, и её яркость. Угол с номером i лежит с положительной стороны оси, бит которой
// выставлен в номере: 1 - X, 2 - Y, 4 - Z.
struct Face
{
    std::array<int, 4>    corners;
    double                brightness;
};

// Яркость как у моделей в Minecraft: верх светлый, низ тёмный, перед и зад светлее боков.
// Без этого грани одного цвета сливаются: стандартный шейдер raylib их не освещает.
constexpr std::array<Face, 6> faces
{{
    {{{5, 1, 3, 7}}, 0.8},      // перед,  +X
    {{{0, 4, 6, 2}}, 0.8},      // зад,    -X
    {{{7, 3, 2, 6}}, 1.0},      // верх,   +Y
    {{{4, 0, 1, 5}}, 0.5},      // низ,    -Y
    {{{4, 5, 7, 6}}, 0.6},      // правый, +Z
    {{{1, 0, 2, 3}}, 0.6},      // левый,  -Z
}};

// Цвет, затемнённый до заданной яркости.
Color shaded(Color _color, double _brightness)
{
    const auto channel = [_color, _brightness](unsigned char _value)
        { return static_cast<unsigned char>(_value * _brightness); };

    return {channel(_color.r), channel(_color.g), channel(_color.b), _color.a};
}

// Рисует одну часть модели: поворачивает её углы вокруг вертикали вместе с персонажем
// и переносит в точку, где он стоит.
void draw_part(const Character& _character, const Part& _part)
{
    const double sin_yaw = std::sin(_character.yaw);
    const double cos_yaw = std::cos(_character.yaw);

    const osg::Vec3d center = _part.center * pixel;
    const osg::Vec3d half = _part.size * (pixel * 0.5);

    std::array<Vector3, 8> corners;
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        const osg::Vec3d local = center + osg::Vec3d((i & 1) ? half.x : -half.x
                                                    , (i & 2) ? half.y : -half.y
                                                    , (i & 4) ? half.z : -half.z);

        // При положительном yaw перед (местный +X) уходит вправо, к +Z.
        corners[i] = to_raylib(_character.position + osg::Vec3d(local.x * cos_yaw - local.z * sin_yaw
                                                              , local.y
                                                              , local.z * cos_yaw + local.x * sin_yaw));
    }

    for (const Face& face : faces)
    {
        const Color color = shaded(_part.color, face.brightness);
        const Vector3& a = corners[face.corners[0]];
        const Vector3& b = corners[face.corners[1]];
        const Vector3& c = corners[face.corners[2]];
        const Vector3& d = corners[face.corners[3]];

        DrawTriangle3D(a, b, c, color);
        DrawTriangle3D(a, c, d, color);
    }
}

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

void Character::draw() const
{
    for (const Part& part : parts)
        draw_part(*this, part);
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
