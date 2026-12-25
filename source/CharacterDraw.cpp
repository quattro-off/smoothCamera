#include "Character.h"

#include <array>

#include "raylib.h"

#include "ModelColors.h"
#include "PartDraw.h"


namespace
{

// Насколько глаза, нос и рот выступают над лицом: на одной глубине с лицом они спорили бы
// за пиксели экрана (z-fighting).
constexpr double      face_lift = 0.25;       // пиксель

// Часть модели: параллелепипед. Центр и размеры - в пикселях скина, в осях рамки, где часть
// задана (X - вперёд, Y - вверх, Z - вправо). Тело задано в осях персонажа с началом в точке
// стояния, правая рука и ружьё - в осях своих рамок.
struct Part
{
    osg::Vec3d     center;
    osg::Vec3d     size;       // глубина, высота, ширина
    Color          color;
};

// Модель стоит, руки вдоль тела. Голова 8x8x8, туловище 8x12x4, руки и ноги 4x12x4
// (ширина x высота x глубина). Правой руки здесь нет: она задана отдельно (right_arm).
const std::array<Part, 15> body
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

    // Туловище и левая рука.
    {{  0.0, 18.0,  0.0}, { 4.0, 12.0, 8.0}, shirt},
    {{  0.0, 18.0, -6.0}, { 4.0, 12.0, 4.0}, skin},

    // Ноги: брюки и ботинки.
    {{  0.0,  7.0, -2.0}, { 4.0, 10.0, 4.0}, trousers},
    {{  0.0,  7.0,  2.0}, { 4.0, 10.0, 4.0}, trousers},
    {{  0.0,  1.0, -2.0}, { 4.0,  2.0, 4.0}, shoes},
    {{  0.0,  1.0,  2.0}, { 4.0,  2.0, 4.0}, shoes},
}};

// Правая рука 4x12x4 в осях своей рамки (Character::right_arm_frame). Начало рамки - плечевой
// сустав на 2 пикселя ниже верха опущенной руки, поэтому центр руки на 4 пикселя ниже начала.
const Part right_arm
{
    {  0.0, -4.0,  0.0}, { 4.0, 12.0, 4.0}, skin
};

}


void Character::draw() const
{
    // Тело задано в осях персонажа, правая рука и ружьё - в осях своих рамок. Матрица части
    // в осях мира - её рамка, умноженная на рамку персонажа.
    const osg::Matrixd character_frame = frame();

    for (const Part& part : body)
        draw_part(character_frame, part.center, part.size, part.color);

    draw_part(right_arm_frame() * character_frame, right_arm.center, right_arm.size, right_arm.color);

    const osg::Matrixd rifle_in_world = rifle_frame() * character_frame;
    for (const RiflePart& part : rifle_parts())
        draw_part(rifle_in_world, part.center, part.size, rifle_color(part.material));
}
