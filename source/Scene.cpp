#include "Scene.h"

#include <algorithm>
#include <numbers>
#include <random>
#include <stdexcept>

#include "CharacterModule.h"
#include "FloorHeight.h"
#include "Random.h"


namespace
{

constexpr float     box_gap = 0.2f;          // m, минимальное расстояние между основаниями
constexpr float     sqrt2 = std::numbers::sqrt2_v<float>;  // квадрат основания вписан в круг этого радиуса
constexpr int       max_attempts = 100;      // попыток найти свободное место на полу

constexpr float     grid_y = 0.002f;         // сетка приподнята над полом, чтобы не мигать на нём (z-fighting)

constexpr Color     floor_color {54, 58, 66, 255};
constexpr Color     grid_color {110, 116, 126, 255};

Color random_color(std::mt19937& _rng)
{
    // Случайный тон при высокой насыщенности и яркости даёт сочные цвета.
    // Случайные RGB в этом смысле хуже: чаще получаются блёклые или тёмные.
    return ColorFromHSV(random_float(_rng, 0.f, 360.f)
                      , random_float(_rng, 0.65f, 1.f)
                      , random_float(_rng, 0.75f, 1.f));
}

}


std::vector<Box> generate_boxes(std::uint32_t _seed, float _floor_height)
{
    std::mt19937 rng(_seed);

    const std::size_t count = std::uniform_int_distribution<std::size_t>(Scene::min_boxes, Scene::max_boxes)(rng);

    std::vector<Box> boxes;
    boxes.reserve(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        Box box {};
        box.radius = random_float(rng, Scene::min_radius, Scene::max_radius);
        box.height = random_float(rng, Scene::min_height, Scene::max_height);
        box.yaw = random_float(rng, 0.f, 2.f*std::numbers::pi_v<float>);
        box.color = random_color(rng);

        // Бокс должен целиком стоять на полу при любом азимуте: его квадрат основания
        // вписан в круг радиуса radius*sqrt2, центр - не ближе этого радиуса к краю.
        const float reach = box.radius*sqrt2;
        const float limit = Scene::floor_size * 0.5f - reach;
        std::uniform_real_distribution<float> coordinate(-limit, limit);

        for (int attempt = 0; attempt < max_attempts; ++attempt)
        {
            box.position = {coordinate(rng), _floor_height, coordinate(rng)};

            // Круги-ограждения радиуса radius*sqrt2: боксы в них вписаны, поэтому
            // непересекающиеся круги дают непересекающиеся боксы при любом азимуте.
            const bool overlaps = std::ranges::any_of(boxes, [&](const Box& _other)
                {
                    const float dx = box.position.x - _other.position.x;
                    const float dz = box.position.z - _other.position.z;
                    const float min_distance = reach + _other.radius*sqrt2 + box_gap;
                    return dx * dx + dz * dz < min_distance * min_distance;
                });

            if (!overlaps)
                break;
        }

        boxes.push_back(box);
    }

    return boxes;
}

// Случайная высота пола генерируется один раз при создании сцены (ТЗ, 1.2).
Scene::Scene(std::uint32_t _seed)
    : Scene(_seed, SceneConfig{random_floor_height(_seed)})
{
}

// Сцена с заданной конфигурацией: для тестов и воспроизводимых сцен (ТЗ, 1.2).
Scene::Scene(std::uint32_t _seed, const SceneConfig& _config)
    : boxes(generate_boxes(_seed, _config.floor_height))
    , config_(_config)
{
    if (!config_.validate())
        throw std::invalid_argument("Scene: floor_height must be finite and within [-10.0, 10.0]");

    box = LoadModelFromMesh(GenMeshCube(1.f, 1.f, 1.f));
}

float Scene::floor_height() const
{
    return config_.floor_height;
}

Scene::~Scene()
{
    // Вызывается раньше CloseWindow(): для выгрузки нужен живой GL-контекст.
    UnloadModel(box);
}

void Scene::draw() const
{
    DrawPlane({0.f, config_.floor_height, 0.f}, {floor_size, floor_size}, floor_color);

    const float half = floor_size * 0.5f;
    const float grid = config_.floor_height + grid_y;    // сетка приподнята над полом (z-fighting)
    const int lines = static_cast<int>(floor_size / grid_step) + 1;
    for (int i = 0; i < lines; ++i)
    {
        const float offset = -half + i * grid_step;

        DrawLine3D({-half, grid, offset}, {half, grid, offset}, grid_color);
        DrawLine3D({offset, grid, -half}, {offset, grid, half}, grid_color);
    }

    for (const Box& item : boxes)
    {
        // Основание единичного куба на y = -0.5, поэтому центр поднимаем на половину высоты
        // над основанием бокса (item.position.y - пол). Радиус - половина ширины, поэтому
        // ширина и длина удваиваются.
        const Vector3 center {item.position.x, item.position.y + item.height * 0.5f, item.position.z};
        const Vector3 scale {item.radius*2.f, item.height, item.radius*2.f};
        DrawModelEx(box, center, {0.f, 1.f, 0.f}, item.yaw, scale, item.color);
    }
}

double Scene::cast(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius) const
{
    double contact = floor_contact(_from, _to, _radius, floor_size, config_.floor_height);

    // Габаритный ящик отрезка с запасом на сферу: бокс вне его проверять не нужно.
    const osg::Vec3d low(std::min(_from[0], _to[0]) - _radius, std::min(_from[1], _to[1]) - _radius,
                         std::min(_from[2], _to[2]) - _radius);
    const osg::Vec3d high(std::max(_from[0], _to[0]) + _radius, std::max(_from[1], _to[1]) + _radius,
                          std::max(_from[2], _to[2]) + _radius);

    for (const Box& item : boxes)
    {
        // Габаритная проверка по фактическому положению бокса: основание на item.position.y
        // (пол), верх на item.position.y + height.
        if (item.position.x + item.radius < low[0] || item.position.x - item.radius > high[0]
            || item.position.y + item.height < low[1] || item.position.z + item.radius < low[2]
            || item.position.z - item.radius > high[2])
            continue;

        // Бокс приближается цилиндром от пола до вершины: цилиндр вписан в бокс,
        // углы бокса за цилиндром не покрыты.
        const osg::Vec3d axis(item.position.x, item.position.y, item.position.z);
        contact = std::min(contact, obstacles_contact(_from, _to, axis, item.radius, item.height, _radius, config_.floor_height));
    }

    return contact;
}
