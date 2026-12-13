#include "Scene.h"

#include <algorithm>
#include <random>

#include "Obstacles.h"
#include "Random.h"


namespace
{

constexpr int       cone_slices = 64;
constexpr float     cone_gap = 0.2f;         // m, минимальное расстояние между основаниями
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


std::vector<Cone> generate_cones(std::uint32_t _seed)
{
    std::mt19937 rng(_seed);

    const std::size_t count = std::uniform_int_distribution<std::size_t>(Scene::min_cones, Scene::max_cones)(rng);

    std::vector<Cone> cones;
    cones.reserve(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        Cone cone {};
        cone.radius = random_float(rng, Scene::min_radius, Scene::max_radius);
        cone.height = random_float(rng, Scene::min_height, Scene::max_height);
        cone.color = random_color(rng);

        // Конус должен целиком стоять на полу: центр его основания не ближе radius к краю.
        const float limit = Scene::floor_size * 0.5f - cone.radius;
        std::uniform_real_distribution<float> coordinate(-limit, limit);

        for (int attempt = 0; attempt < max_attempts; ++attempt)
        {
            cone.position = {coordinate(rng), 0.f, coordinate(rng)};

            const bool overlaps = std::ranges::any_of(cones, [&](const Cone& _other)
                {
                    const float dx = cone.position.x - _other.position.x;
                    const float dz = cone.position.z - _other.position.z;
                    const float min_distance = cone.radius + _other.radius + cone_gap;
                    return dx * dx + dz * dz < min_distance * min_distance;
                });

            if (!overlaps)
                break;
        }

        cones.push_back(cone);
    }

    return cones;
}

Scene::Scene(std::uint32_t _seed)
    : cones(generate_cones(_seed))
{
    cone = LoadModelFromMesh(GenMeshCone(1.f, 1.f, cone_slices));
}

Scene::~Scene()
{
    // Вызывается раньше CloseWindow(): для выгрузки нужен живой GL-контекст.
    UnloadModel(cone);
}

void Scene::draw() const
{
    DrawPlane({0.f, 0.f, 0.f}, {floor_size, floor_size}, floor_color);

    const float half = floor_size * 0.5f;
    const int lines = static_cast<int>(floor_size / grid_step) + 1;
    for (int i = 0; i < lines; ++i)
    {
        const float offset = -half + i * grid_step;

        DrawLine3D({-half, grid_y, offset}, {half, grid_y, offset}, grid_color);
        DrawLine3D({offset, grid_y, -half}, {offset, grid_y, half}, grid_color);
    }

    for (const Cone& item : cones)
    {
        // Основание единичного конуса на y = -0.5, поэтому центр поднимаем на половину высоты.
        const Vector3 center {item.position.x, item.height * 0.5f, item.position.z};
        const Vector3 scale {item.radius, item.height, item.radius};
        DrawModelEx(cone, center, {0.f, 1.f, 0.f}, 0.f, scale, item.color);
    }
}

double Scene::cast(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius) const
{
    double contact = floor_contact(_from, _to, _radius, floor_size);

    // Габаритный ящик отрезка с запасом на сферу: конус вне его проверять не нужно.
    const osg::Vec3d low(std::min(_from[0], _to[0]) - _radius, std::min(_from[1], _to[1]) - _radius,
                         std::min(_from[2], _to[2]) - _radius);
    const osg::Vec3d high(std::max(_from[0], _to[0]) + _radius, std::max(_from[1], _to[1]) + _radius,
                          std::max(_from[2], _to[2]) + _radius);

    for (const Cone& item : cones)
    {
        if (item.position.x + item.radius < low[0] || item.position.x - item.radius > high[0]
            || item.height < low[1] || item.position.z + item.radius < low[2] || item.position.z - item.radius > high[2])
            continue;

        // Конус заменён цилиндром от пола до вершины: конус кверху уже, препятствие взято с запасом.
        const osg::Vec3d axis(item.position.x, 0.0, item.position.z);
        contact = std::min(contact, cylinder_contact(_from, _to, axis, item.radius, item.height, _radius));
    }

    return contact;
}
