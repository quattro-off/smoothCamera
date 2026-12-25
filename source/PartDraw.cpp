#include "PartDraw.h"

#include <array>
#include <cstddef>

#include "CameraPose.h"
#include "CharacterModule.h"


namespace
{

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

}


void draw_part(const osg::Matrixd& _frame, const osg::Vec3d& _center, const osg::Vec3d& _size, Color _color)
{
    const osg::Vec3d center = _center * Character::pixel;
    const osg::Vec3d half = _size * (Character::pixel * 0.5);

    std::array<Vector3, 8> corners;
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        // Угол с номером i лежит с положительной стороны оси, бит которой выставлен в номере.
        const osg::Vec3d local = center + osg::Vec3d((i & 1) ? half.x : -half.x
                                                    , (i & 2) ? half.y : -half.y
                                                    , (i & 4) ? half.z : -half.z);

        corners[i] = to_raylib(local * _frame);
    }

    for (const Face& face : faces)
    {
        const Color color = shaded(_color, face.brightness);
        const Vector3& a = corners[face.corners[0]];
        const Vector3& b = corners[face.corners[1]];
        const Vector3& c = corners[face.corners[2]];
        const Vector3& d = corners[face.corners[3]];

        DrawTriangle3D(a, b, c, color);
        DrawTriangle3D(a, c, d, color);
    }
}
