#ifndef SCENE__H_
#define SCENE__H_

#include <cstddef>
#include <cstdint>
#include <vector>

#include <osg/Vec3d>

#include "FloorHeight.h"
#include "raylib.h"

// Бокс, стоящий на полу. position - центр основания, лежит на полу.
struct Box
{
    Vector3     position;
    float       radius;     // m, половина ширины основания
    float       height;     // m
    float       yaw;        // рад, азимут: поворот вокруг вертикальной оси
    Color       color;
};

// Пол 20x20 м с сеткой 1 м и случайные боксы на нём.
struct Scene
{
    static constexpr float           floor_size = 20.f;      // m
    static constexpr float           grid_step = 1.f;        // m

    static constexpr std::size_t     min_boxes = 3;
    static constexpr std::size_t     max_boxes = 6;
    static constexpr float           min_height = 1.f;       // m
    static constexpr float           max_height = 3.f;       // m
    static constexpr float           min_radius = 0.3f;      // m
    static constexpr float           max_radius = 0.8f;      // m

    // Сцена со случайной высотой пола: генерируется один раз при создании,
    // равномерно [-10.0, 10.0] м (ТЗ, 1.2); в течение жизни сцены неизменна.
    explicit Scene(std::uint32_t _seed);
    // Сцена с заданной конфигурацией - для тестов и воспроизводимых сцен (ТЗ, 1.2).
    // Конфигурация с высотой пола вне диапазона - std::invalid_argument.
    explicit Scene(std::uint32_t _seed, const SceneConfig& _config);
    ~Scene();

    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;

    // Конфигурация сцены: высота пола (y) сгенерирована один раз при создании (ТЗ, 1.2)
    // и в течение жизни сцены не изменяется.
    const SceneConfig& config() const { return config_; }

    // Высота пола сцены (y), м.
    float               floor_height() const;

    void            draw() const;    // вызывается между BeginMode3D и EndMode3D

    // Проверка препятствий для камеры (годится для CollisionCast): сфера радиуса _radius
    // идёт по отрезку _from - _to в осях проекта. Возвращается расстояние от _from до первого
    // касания либо длина отрезка, если касания нет. Препятствия - пол и боксы (Collision.h).
    double          cast(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius) const;

private:

    // Единичный куб (1x1x1), масштабируется под каждый бокс сцены.
    // Основание на y = -0.5, верх на y = +0.5.
    Model               box {};
    std::vector<Box>    boxes;
    SceneConfig         config_;                // высота пола; боксы и персонаж стоят на ней

};


// Случайная расстановка боксов: количество, размеры, азимут и цвета берутся из констант Scene.
// Каждый бокс целиком стоит на полу на высоте _floor_height и не пересекается с остальными.
std::vector<Box>      generate_boxes(std::uint32_t _seed, float _floor_height = 0.f);

#endif
