#include "ScalarTransition.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <utility>


namespace
{

// Точность поиска момента пересечения границы: половина интервала после такого числа делений.
constexpr int       bisection_steps = 60;

// Доля пути, ближе которой к концу отрезок считается пройденным: шаги времени складываются с погрешностью
// округления, и накопленное время может не дотянуться до длительности на несколько ulp.
constexpr double    completion_epsilon = 1e-9;

// Базисные функции отрезка: h задаёт путь к цели, g - движение по начальной скорости.
double h(double _s)
{
    return _s * _s * (3.0 - 2.0 * _s);
}

double g(double _s)
{
    return _s * (1.0 - _s) * (1.0 - _s);
}

double h_derivative(double _s)
{
    return 6.0 * _s * (1.0 - _s);
}

double g_derivative(double _s)
{
    return (1.0 - _s) * (1.0 - 3.0 * _s);
}

bool finite_state(const ScalarTransitionState& _state)
{
    return std::isfinite(_state.value) && std::isfinite(_state.velocity) && std::isfinite(_state.target)
        && std::isfinite(_state.start_value) && std::isfinite(_state.start_velocity)
        && std::isfinite(_state.duration) && std::isfinite(_state.elapsed);
}

// Завершает канал: значение равно цели, скорость нулевая.
ScalarTransitionResult complete(ScalarTransitionState& _state, double _target)
{
    _state.target = _target;
    _state.value = _target;
    _state.velocity = 0.0;
    _state.elapsed = _state.duration;
    _state.active = false;
    return ScalarTransitionResult::completed;
}

// Значение и скорость на отрезке в доле пути _s.
double value_at(const ScalarTransitionState& _state, double _s)
{
    return _state.start_value + (_state.target - _state.start_value) * h(_s) + _state.duration * _state.start_velocity * g(_s);
}

double velocity_at(const ScalarTransitionState& _state, double _s)
{
    return ((_state.target - _state.start_value) * h_derivative(_s) + _state.duration * _state.start_velocity * g_derivative(_s)) / _state.duration;
}

// Доля пути на монотонном отрезке [_from, _to], где траектория равна границе _bound.
double bisect(const ScalarTransitionState& _state, double _from, double _to, double _bound)
{
    double low = _from;
    double high = _to;
    const bool rising = value_at(_state, _to) >= value_at(_state, _from);

    for (int i = 0; i < bisection_steps; ++i)
    {
        const double middle = 0.5 * (low + high);
        const bool beyond = rising ? value_at(_state, middle) > _bound : value_at(_state, middle) < _bound;

        if (beyond)
            high = middle;
        else
            low = middle;
    }

    return low;
}

struct Crossing
{
    double          at;         // доля пути, где траектория впервые выходит за диапазон
    double          bound;      // граница, которой она достигла
};

// Первое пересечение границы на участке пути от _from до _to. Производная траектории - квадратный
// трёхчлен; его корни внутри участка делят его на монотонные части, поэтому выход за границу
// виден по концам каждой части. Так обнаруживается и выход с возвратом внутрь за один кадр.
std::optional<Crossing> crossing(const ScalarTransitionState& _state, double _from, double _to, const ScalarBounds& _bounds)
{
    const double start_value = value_at(_state, _from);
    if (start_value > _bounds.maximum)
        return Crossing{_from, _bounds.maximum};
    if (start_value < _bounds.minimum)
        return Crossing{_from, _bounds.minimum};

    const double path = _state.target - _state.start_value;
    const double push = _state.duration * _state.start_velocity;

    std::array<double, 4> points {_from, _to, 0.0, 0.0};
    std::size_t count = 2;

    const double quadratic = 3.0 * push - 6.0 * path;
    const double linear = 6.0 * path - 4.0 * push;
    if (std::abs(quadratic) < 1e-300)
    {
        if (linear != 0.0)
            points[count++] = -push / linear;
    }
    else
    {
        const double discriminant = linear * linear - 4.0 * quadratic * push;
        if (discriminant >= 0.0)
        {
            const double root = std::sqrt(discriminant);
            points[count++] = (-linear - root) / (2.0 * quadratic);
            points[count++] = (-linear + root) / (2.0 * quadratic);
        }
    }

    std::sort(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(count));

    for (std::size_t i = 0; i + 1 < count; ++i)
    {
        const double from = std::max(points[i], _from);
        const double to = std::min(points[i + 1], _to);
        if (!(to > from))
            continue;

        const double start = value_at(_state, from);
        const double end = value_at(_state, to);
        const bool rising = end >= start;

        if (rising && end > _bounds.maximum)
            return Crossing{bisect(_state, from, to, _bounds.maximum), _bounds.maximum};
        if (!rising && end < _bounds.minimum)
            return Crossing{bisect(_state, from, to, _bounds.minimum), _bounds.minimum};
    }

    return std::nullopt;
}

}

ScalarTransitionResult ScalarTransition::set_target(ScalarTransitionState& _state, double _target, double _duration, double _max_initial_speed)
{
    if (!finite_state(_state) || !std::isfinite(_target) || !std::isfinite(_duration) || std::isnan(_max_initial_speed))
        return ScalarTransitionResult::invalid_input;
    if (!(_duration > 0.0) || !(_max_initial_speed >= 0.0))
        return ScalarTransitionResult::invalid_input;

    if (_target == _state.target)
        return ScalarTransitionResult::unchanged;

    if (_target == _state.value && _state.velocity == 0.0)
        return complete(_state, _target);

    _state.start_value = _state.value;
    _state.start_velocity = std::clamp(_state.velocity, -_max_initial_speed, _max_initial_speed);
    _state.target = _target;
    _state.duration = _duration;
    _state.elapsed = 0.0;
    _state.active = true;
    return ScalarTransitionResult::advanced;
}

ScalarTransitionResult ScalarTransition::update(ScalarTransitionState& _state, double _dt, std::optional<ScalarBounds> _bounds)
{
    if (!std::isfinite(_dt))
        return ScalarTransitionResult::invalid_input;
    if (_dt == 0.0)
        return ScalarTransitionResult::unchanged;
    if (!(_dt > 0.0) || !finite_state(_state))
        return ScalarTransitionResult::invalid_input;
    if (_bounds && (!std::isfinite(_bounds->minimum) || !std::isfinite(_bounds->maximum) || _bounds->minimum > _bounds->maximum))
        return ScalarTransitionResult::invalid_input;
    if (!_state.active)
        return ScalarTransitionResult::unchanged;
    if (!(_state.duration > 0.0))
        return ScalarTransitionResult::invalid_input;

    // Цель вне диапазона ограничивается диапазоном.
    if (_bounds)
        _state.target = std::clamp(_state.target, _bounds->minimum, _bounds->maximum);

    const double from = std::clamp(_state.elapsed / _state.duration, 0.0, 1.0);
    const double elapsed = std::min(_state.elapsed + _dt, _state.duration);
    double to = elapsed / _state.duration;
    if (to >= 1.0 - completion_epsilon)
        to = 1.0;                     // конец отрезка, до которого не хватило нескольких ulp времени

    // Первое пересечение границы внутри шага: значение останавливается точно на ней,
    // скорость нулевая, остаток шага для этого канала отбрасывается.
    if (_bounds)
    {
        const std::optional<Crossing> hit = crossing(_state, from, to, *_bounds);
        if (hit)
        {
            _state.value = hit->bound;
            _state.velocity = 0.0;
            _state.elapsed = hit->at * _state.duration;
            _state.active = false;
            return ScalarTransitionResult::boundary_hit;
        }
    }

    if (to >= 1.0)
    {
        _state.value = _state.target;
        _state.velocity = 0.0;
        _state.elapsed = _state.duration;
        _state.active = false;
        return ScalarTransitionResult::completed;
    }

    _state.elapsed = elapsed;
    _state.value = value_at(_state, to);
    _state.velocity = velocity_at(_state, to);
    return ScalarTransitionResult::advanced;
}
