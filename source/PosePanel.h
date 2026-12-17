#ifndef POSE_PANEL__H_
#define POSE_PANEL__H_

#include <osg/Matrixd>
#include <array>
#include <cstddef>

#include "raylib.h"



// Панель поверх 3D-сцены: поля позы камеры (X, Y, Z, Yaw, Pitch) и кнопки Apply, Random.
// Показывается только в режиме свободной камеры (ТЗ, 1.1): крена нет - поле Roll удалено.
struct PosePanel
{
    enum class Action
    {
        none,
        apply,      // нажата Apply: применить позу из полей
        random,     // нажата Random: показать и применить случайную позу
    };

    static constexpr std::size_t     field_count = 5;      // x, y, z, yaw, pitch

    void            set_pose(const osg::Matrixd& _pose);
    osg::Matrixd    pose() const;

    Action          draw();     // вызывается между BeginDrawing и EndDrawing после EndMode3D

private:

    struct Field
    {
        char        text[32] = {};     // текст поля; 32 символа - предел GuiValueBoxFloat
        float       value = 0.f;
    };

    // Поля в порядке: x, y, z, yaw, pitch
    std::array<Field, field_count>    fields;
    int                             active_field = -1;    // поле в режиме ввода или -1

};

#endif
