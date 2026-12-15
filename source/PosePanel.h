#ifndef POSE_PANEL__H_
#define POSE_PANEL__H_

#include <osg/Matrixd>
#include <array>
#include <cstddef>

#include "raylib.h"



// Панель поверх 3D-сцены: поля позы камеры и кнопки Apply, Random и Follow.
struct PosePanel
{
    enum class Action
    {
        none,
        apply,      // нажата Apply: применить позу из полей
        random,     // нажата Random: показать и применить случайную позу
        follow,     // нажата Follow: вернуть камеру от позы панели к персонажу
    };

    static constexpr std::size_t     field_count = 6;      // x, y, z, yaw, pitch, roll

    void            set_pose(const osg::Matrixd& _pose);
    osg::Matrixd    pose() const;

    Action          draw();     // вызывается между BeginDrawing и EndDrawing после EndMode3D

private:

    struct Field
    {
        char        text[32] = {};     // текст поля; 32 символа - предел GuiValueBoxFloat
        float       value = 0.f;
    };

    // Поля в порядке: x, y, z, yaw, pitch, roll
    std::array<Field, field_count>    fields;
    int                             active_field = -1;    // поле в режиме ввода или -1

};

#endif
