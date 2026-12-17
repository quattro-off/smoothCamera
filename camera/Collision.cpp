#include "StdAfx.h"
#include "Collision.h"

namespace
{

// Допуск сравнения долей пути: погрешность округления, а не выход за отрезок.
constexpr double    share_epsilon = 1e-12;

// Доли пути, между которыми выполняется условие. Вторая может быть бесконечной.
struct Span
{
    double          first;
    double          last;
};

// Первый момент, когда сфера проходит и по горизонтали (_horizontal), и по высоте (_vertical).
// Такого момента на отрезке нет - nullopt.
std::optional<double> first_contact(const Span& _horizontal, const Span& _vertical)
{
    const double contact = std::max(_horizontal.first, _vertical.first);

    if (contact > std::min(_horizontal.last, _vertical.last) + share_epsilon || contact > 1.0 + share_epsilon)
        return std::nullopt;

    return std::clamp(contact, 0.0, 1.0);
}

// Доли пути, между которыми сфера радиуса _sphere пересекается по высоте с вертикальным
// отрезком [_low, _top]: её низ не выше _top, а верх не ниже _low. Плоскость - вырожденный
// отрезок [_top, _top], цилиндр - [0, _top]. Сфера не может оказаться на этой высоте - nullopt.
std::optional<Span> height_window(const osg::Vec3d& _from, const osg::Vec3d& _to, double _low, double _top, double _sphere)
{
    const double bottom = _from[1] - _sphere;
    const double climb = _to[1] - _from[1];
    const double under = _low - 2.0 * _sphere;              // низ сферы, при котором её верх на уровне _low

    Span span {0.0, 1.0};

    if (bottom > _top)
    {
        if (!(climb < 0.0))
            return std::nullopt;                        // сфера выше и не опускается

        span.first = (_top - bottom) / climb;
    }
    else if (bottom + climb > _top)
        span.last = (_top - bottom) / climb;

    if (bottom < under)
    {
        if (!(climb > 0.0))
            return std::nullopt;                        // сфера ниже и не поднимается

        span.first = std::max(span.first, (under - bottom) / climb);
    }
    else if (bottom + climb < under)
        span.last = std::min(span.last, (under - bottom) / climb);

    return span;
}

}


double floor_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius, double _size, double _floor_y)
{
    const osg::Vec3d path = _to - _from;
    const double length = path.length();
    const double half = _size * 0.5;

    // Горизонталь: доли пути, между которыми центр сферы проецируется внутрь квадрата пола.
    Span square {0.0, 1.0};

    for (const int axis : {0, 2})
    {
        if (path[axis] == 0.0)
        {
            if (std::abs(_from[axis]) > half)
                return length;                          // мимо: по этой оси путь вне пола

            continue;
        }

        const double near = (-half - _from[axis]) / path[axis];
        const double far = (half - _from[axis]) / path[axis];

        square.first = std::max(square.first, std::min(near, far));
        square.last = std::min(square.last, std::max(near, far));
    }

    // Вертикаль: плоскость пола на высоте _floor_y - вырожденный отрезок [_floor_y, _floor_y].
    const std::optional<Span> window = height_window(_from, _to, _floor_y, _floor_y, _radius);
    if (!window)
        return length;

    const std::optional<double> contact = first_contact(square, *window);
    return contact ? *contact * length : length;
}


double terrain_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _top, double _radius)
{
    const osg::Vec3d path = _to - _from;
    const double length = path.length();

    // Вертикаль: поверхность - вырожденный отрезок высоты [_top, _top].
    const std::optional<Span> window = height_window(_from, _to, _top, _top, _radius);
    if (!window)
        return length;

    const std::optional<double> contact = first_contact(Span{ 0.0, 1.0 }, window.value());
    return contact ? *contact * length : length;
}

double obstacles_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, const osg::Vec3d& _axis,
                        double _radius, double _height, double _sphere, double _floor_y)
{
    const osg::Vec3d path = _to - _from;
    const double length = path.length();
    const double reach = _radius + _sphere;

    // Горизонталь: путь центра сферы против окружности радиуса reach вокруг оси.
    const osg::Vec3d start(_from[0] - _axis[0], 0.0, _from[2] - _axis[2]);
    const osg::Vec3d across(path[0], 0.0, path[2]);
    const double quadratic = across * across;
    const double linear = 2.0 * (start * across);
    const double constant = start * start - reach * reach;
    const double discriminant = linear * linear - 4.0 * quadratic * constant;

    // Доли пути входа в окружность и выхода из неё. Старт внутри - вход в нуле.
    Span circle {0.0, std::numeric_limits<double>::infinity()};

    if (quadratic > 0.0)
    {
        if (discriminant < 0.0 && constant > 0.0)
            return length;                               // мимо: старт снаружи, окружность не пересекается

        const double root = std::sqrt(std::max(0.0, discriminant));
        const double near = (-linear - root) / (2.0 * quadratic);
        const double far = (-linear + root) / (2.0 * quadratic);

        if (constant > 0.0)
        {
            circle.first = near;
            if (circle.first > 1.0 + share_epsilon)
                return length;                           // касание за концом отрезка
        }

        // Выход нужен и при старте внутри: сферу может вынести из окружности раньше,
        // чем она опустится до высоты цилиндра.
        circle.last = far;
    }
    else if (constant > 0.0)
        return length;                                   // мимо: путь вертикальный, старт снаружи

    // Вертикаль: цилиндр от пола на высоте _floor_y до _floor_y + _height.
    const std::optional<Span> window = height_window(_from, _to, _floor_y, _floor_y + _height, _sphere);
    if (!window)
        return length;

    const std::optional<double> contact = first_contact(circle, *window);
    return contact ? *contact * length : length;
}
