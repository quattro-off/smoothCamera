#ifndef SCENE__H_
#define SCENE__H_

#include <cstddef>
#include <cstdint>
#include <vector>

#include <osg/Vec3d>

#include "raylib.h"

// Конус, стоящий на полу. position - центр основания, лежит на полу.
struct Cone
{
    Vector3     position;
    float       radius;     // m
    float       height;     // m
    Color       color;
};

// Пол 20x20 м с сеткой 1 м и случайные конусы на нём.
struct Scene
{
    static constexpr float           floor_size = 20.f;      // m
    static constexpr float           grid_step = 1.f;        // m

    static constexpr std::size_t     min_cones = 3;
    static constexpr std::size_t     max_cones = 6;
    static constexpr float           min_height = 1.f;       // m
    static constexpr float           max_height = 3.f;       // m
    static constexpr float           min_radius = 0.3f;      // m
    static constexpr float           max_radius = 0.8f;      // m

    explicit Scene(std::uint32_t _seed);
    ~Scene();

    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;

    void            draw() const;    // вызывается между BeginMode3D и EndMode3D

    // Проверка препятствий для камеры (годится для CollisionCast): сфера радиуса _radius
    // идёт по отрезку _from - _to в осях проекта. Возвращается расстояние от _from до первого
    // касания либо длина отрезка, если касания нет. Препятствия - пол и конусы (Obstacles.h).
    double          cast(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius) const;

private:

    // Единичный конус (радиус 1, высота 1), масштабируется под каждый конус сцены.
    // Основание на y = -0.5, вершина на y = +0.5.
    Model               cone {};
    std::vector<Cone>   cones;

};


// Случайная расстановка конусов: количество, размеры и цвета берутся из констант Scene.
// Каждый конус целиком стоит на полу и не пересекается с остальными.
std::vector<Cone>    generate_cones(std::uint32_t _seed);

#endif
