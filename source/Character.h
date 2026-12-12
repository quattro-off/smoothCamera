#ifndef CHARACTER__H_
#define CHARACTER__H_

#include <osg/Matrixd>
#include <osg/Vec3d>

// Человек как в Minecraft: голова, туловище, руки и ноги - прямоугольные параллелепипеды
// размером в пиксели скина (рост модели 32 пикселя). Поза всегда одна, анимации нет.
// Оси проекта: X - вперёд, Y - вверх, Z - вправо.
struct Character
{
    static constexpr double          height = 1.8;      // м
    static constexpr double          walk_speed = 1.4;  // м/с, скорость шага человека (5 км/ч)

    // Шаг времени. _direction - желаемое направление движения в плоскости пола (в осях
    // проекта), длина не важна. Персонаж поворачивается лицом по этому направлению
    // и проходит walk_speed * _dt метров, не сходя с пола. Нулевой вектор - стоять на месте.
    void            update(double _dt, const osg::Vec3d& _direction);

    void            draw() const;   // вызывается между BeginMode3D и EndMode3D

    osg::Vec3d      position;       // точка на полу под серединой туловища
    double          yaw = 0.0;      // рад: 0 - лицом вдоль +X, положительный - поворот вправо
};

// Направление движения по нажатым клавишам относительно камеры. Камера задана матрицей
// позы (в строках поворота лежат её оси), клавиши - признаками: W и S - от камеры и к камере,
// A и D - влево и вправо. Результат лежит в плоскости пола и годится для Character::update().
osg::Vec3d  move_direction(const osg::Matrixd& _camera, bool _forward, bool _back, bool _left, bool _right);

#endif
