#include "CameraRig.h"
#include "mathCompat.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>


namespace
{

constexpr double    pi = std::numbers::pi;
constexpr double    two_pi = 2.0 * pi;
constexpr double    rad_in_deg = pi / 180.0;           // радиан в одном градусе
constexpr double    deg_in_rad = 180.0 / pi;           // градусов в одном радиане
constexpr double    no_limit = std::numeric_limits<double>::infinity();

// Затухание пружины на время полураспада: 1,678 - корень уравнения (1 + x)·e^(-x) = 1/2.
constexpr double    spring_decay_per_halflife = 1.6783469900166605;

// Остаток разницы пределов выноса меньше этой величины снимается сразу и принимается точно.
constexpr double    collision_snap = 0.001;            // м

// Превышение результата проверки препятствий над длиной отрезка в этих пределах - округление, а не ошибка.
constexpr double    cast_tolerance = 1e-6;             // м

// Разница цели канала панели со значением в этих пределах - нулевой остаточный путь: торможение, а не
// новая поездка. Углы и тангенс цели проходят через разложение позы и отличаются на округление.
constexpr double    panel_rest_tolerance = 1e-9;       // м, рад

// Предел начальной скорости канала: доли диапазона (единицы) в секунду на единицу длительности.
constexpr double    speed_cap = 1.5;

// Значения view.
constexpr double    first_person = 0.0;
constexpr double    third_person = 1.0;
constexpr double    free_camera = 2.0;

// Значения aim.
constexpr double    aim_off = 0.0;
constexpr double    aim_on = 1.0;

// Каналы перехода позы панели.
constexpr std::size_t     channel_x = 0;
constexpr std::size_t     channel_y = 1;
constexpr std::size_t     channel_z = 2;
constexpr std::size_t     channel_yaw = 3;
constexpr std::size_t     channel_pitch = 4;
constexpr std::size_t     channel_roll = 5;
constexpr std::size_t     channel_tan = 6;

using Channels = std::array<double, PanelTransitionState::channel_count>;

// Желаемое размещение камеры по текущим значениям каналов, до проверки препятствий.
struct Placement
{
    osg::Vec3d     position;        // м
    osg::Vec3d     angles;          // рад: рыскание, наклон, крен
    osg::Matrixd   pose;
    double         tan_half_fov = 0.0;
};

bool finite_matrix(const osg::Matrixd& _m)
{
    for (int row = 0; row < 4; ++row)
    {
        for (int column = 0; column < 4; ++column)
        {
            if (!std::isfinite(_m(row, column)))
                return false;
        }
    }

    return true;
}

// Разница углов, приведённая к диапазону (-180°, 180°].
double wrap_angle(double _angle)
{
    double turned = std::fmod(_angle + pi, two_pi);
    if (turned < 0.0)
        turned += two_pi;

    return turned == 0.0 ? pi : turned - pi;
}

// Кривая пути отрезка (раздел 6): доля пути к цели на доле времени _s.
double curve(double _s)
{
    return _s * _s * (3.0 - 2.0 * _s);
}

double fov_from_tangent(double _tan_half_fov)
{
    return 2.0 * std::atan(_tan_half_fov) * deg_in_rad;
}

template <std::size_t size>
bool any_active(const std::array<ScalarTransitionState, size>& _channels)
{
    for (const ScalarTransitionState& channel : _channels)
    {
        if (channel.active)
            return true;
    }

    return false;
}

// Останавливает канал на значении: значение равно цели, скорость нулевая.
void rest(ScalarTransitionState& _channel, double _value)
{
    _channel.value = _value;
    _channel.target = _value;
    _channel.velocity = 0.0;
    _channel.elapsed = _channel.duration;
    _channel.active = false;
}

// Неактивный канал за пределами диапазона останавливается на ближайшей границе.
// Активный делает то же самое решатель - по правилу пересечения внутри кадра.
void rest_within(ScalarTransitionState& _channel, const ScalarBounds& _bounds)
{
    if (_channel.active || (_bounds.minimum <= _channel.value && _channel.value <= _bounds.maximum))
        return;

    rest(_channel, std::clamp(_channel.value, _bounds.minimum, _bounds.maximum));
}

// Начинает отрезок канала к цели. У завершённого отрезка прежняя цель сбрасывается: решатель не
// перезапускает отрезок, если новая цель совпала с установленной, а после остановки на границе такая
// цель остаётся недостигнутой. У активного отрезка цель не трогается: та же цель его не перезапускает.
ScalarTransitionResult restart(ScalarTransitionState& _channel, double _target, double _duration, double _max_initial_speed)
{
    if (!_channel.active)
        _channel.target = _channel.value;

    return ScalarTransition::set_target(_channel, _target, _duration, _max_initial_speed);
}

ScalarBounds pitch_bounds(const CameraConfig& _config)
{
    const double limit = _config.free_pitch_limit * rad_in_deg;

    return ScalarBounds{-limit, limit};
}

ScalarBounds distance_bounds(const CameraConfig& _config)
{
    return ScalarBounds{_config.free_min_distance, _config.free_max_distance};
}

// Наименьшая из длительностей view и aim: задаёт предел переносимой скорости (5.4).
double min_duration(const CameraConfig& _config)
{
    return std::min({_config.view_duration, _config.aim_in_duration, _config.aim_out_duration});
}

// Шаг пружины (раздел 6). Цель считается равномерно движущейся внутри шага - от last_target к _target.
void step_spring(SpringState& _spring, const osg::Vec3d& _target, double _dt, double _halflife)
{
    if (!(_halflife > 0.0))
    {
        // Пружина отключена: ведомая точка принимает цель, скорость - ноль.
        _spring.position = _target;
        _spring.velocity = osg::Vec3d();
        _spring.last_target = _target;
        return;
    }

    const double omega = spring_decay_per_halflife / _halflife;
    const double decay = std::exp(-omega * _dt);

    osg::Vec3d position;
    osg::Vec3d velocity;
    for (int axis = 0; axis < 3; ++axis)
    {
        const double from = _spring.last_target[axis];
        const double speed = (_target[axis] - from) / _dt;
        const double y = _spring.position[axis] - from + 2.0 * speed / omega;
        const double y_velocity = _spring.velocity[axis] - speed;
        const double push = (y_velocity + y * omega) * _dt;

        position[axis] = _target[axis] - 2.0 * speed / omega + (y + push) * decay;
        velocity[axis] = (y_velocity - push * omega) * decay + speed;
    }

    _spring.position = position;
    _spring.velocity = velocity;
    _spring.last_target = _target;
}

// Сферическая интерполяция единичных направлений. Для противоположных направлений ось поворота - _axis.
osg::Vec3d slerp_direction(const osg::Vec3d& _from, const osg::Vec3d& _to, double _part, const osg::Vec3d& _axis)
{
    if (_part <= 0.0)
        return _from;
    if (_part >= 1.0)
        return _to;

    const double cosine = std::clamp(_from * _to, -1.0, 1.0);

    if (cosine < -1.0 + 1e-12)
        return _from * std::cos(pi * _part) + (_axis ^ _from) * std::sin(pi * _part);

    if (cosine > 1.0 - 1e-12)
        return _from + (_to - _from) * _part;

    const double angle = std::acos(cosine);
    const double sine = std::sin(angle);

    return _from * (std::sin((1.0 - _part) * angle) / sine) + _to * (std::sin(_part * angle) / sine);
}

double arm_length(const CameraConfig& _config, double _aim)
{
    return _config.arm_length * (1.0 - _aim) + _config.arm_length_aim * _aim;
}

double node_length(const CameraConfig& _config, double _aim)
{
    return (_config.shoulder * (1.0 - _aim) + _config.shoulder_aim * _aim).length();
}

// Тангенс половины поля зрения (раздел 6): линейно по tan(fov/2) на каждом участке view.
double fov_tangent(const CameraState& _state, const CameraConfig& _config)
{
    const double view = _state.view.value;
    const double aim = _state.aim.value;

    const double first = std::tan(_config.fov_first * 0.5 * rad_in_deg);
    const double first_aim = std::tan(_config.fov_first_aim * 0.5 * rad_in_deg);
    const double third = std::tan(_config.fov_third * 0.5 * rad_in_deg);
    const double third_aim = std::tan(_config.fov_third_aim * 0.5 * rad_in_deg);
    const double third_mix = (1.0 - aim) * third + aim * third_aim;

    if (view > third_person)
    {
        const double part = view - third_person;
        const double orbit = std::tan(_config.fov_free * 0.5 * rad_in_deg);

        return (1.0 - part) * third_mix + part * orbit;
    }

    const double first_mix = (1.0 - aim) * first + aim * first_aim;

    return view * third_mix + (1.0 - view) * first_mix;
}

// Множитель чувствительности мыши (раздел 6): отношение текущего tan(fov/2) к tan(fov/2) вида без прицела.
double sensitivity_of(const CameraState& _state, const CameraConfig& _config, double _tan_half_fov)
{
    const double view = _state.view.value;
    const double third = std::tan(_config.fov_third * 0.5 * rad_in_deg);

    if (view > third_person)
    {
        const double part = view - third_person;
        const double orbit = std::tan(_config.fov_free * 0.5 * rad_in_deg);

        return _tan_half_fov / ((1.0 - part) * third + part * orbit);
    }

    const double first = std::tan(_config.fov_first * 0.5 * rad_in_deg);

    return _tan_half_fov / (view * third + (1.0 - view) * first);
}

// Желаемое размещение камеры: формулы 5.3 и 5.6.
Placement place(const CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look)
{
    const double view = _state.view.value;
    const double aim = _state.aim.value;

    const osg::Vec3d eyes = _eyes.getTrans();
    const osg::Vec3d forward(_eyes(0, 0), _eyes(0, 1), _eyes(0, 2));
    const osg::Vec3d head_up(_eyes(1, 0), _eyes(1, 1), _eyes(1, 2));
    const osg::Vec3d head_right(_eyes(2, 0), _eyes(2, 1), _eyes(2, 2));

    // Ведомая точка слежения (5.5): запаздывание снимается к первому виду и к свободной камере.
    const double lag = view <= third_person ? view : free_camera - view;
    const osg::Vec3d led = eyes + (_state.follow_spring.position - eyes) * lag;

    // Узел и вынос - линейно между положениями без прицела и с прицелом.
    const osg::Vec3d node = _config.shoulder * (1.0 - aim) + _config.shoulder_aim * aim;
    const osg::Vec3d node_world = forward * node[0] + head_up * node[1] + head_right * node[2];
    const double arm = arm_length(_config, aim);

    Placement placement;

    if (view <= third_person)
    {
        // Участок от первого вида к третьему: C = E + v·[S(a) + L(a)·d(v)].
        osg::Vec3d arc = _config.view_arc;
        arc.normalize();
        const osg::Vec3d right(-std::sin(_look[0]), 0.0, std::cos(_look[0]));
        const osg::Vec3d direction = slerp_direction(arc, -forward, view, right);

        placement.position = led + (node_world + direction * arm) * view;
        placement.angles = _look;
        placement.pose = _eyes;                 // ориентация камеры равна ориентации взгляда, без смешивания
    }
    else
    {
        // Участок от третьего вида к свободной камере: углы идут к углам каналов, вынос - к расстоянию орбиты.
        const double part = view - third_person;
        const double yaw = _look[0] + part * wrap_angle(_state.free_yaw.value - _look[0]);
        const double pitch = _look[1] + part * (_state.free_pitch.value - _look[1]);
        const osg::Vec3d direction(std::cos(pitch) * std::cos(yaw), std::sin(pitch), std::cos(pitch) * std::sin(yaw));
        const double length = arm + part * (_state.free_distance.value - arm);

        placement.position = led + node_world * (1.0 - part) - direction * length;
        placement.angles = osg::Vec3d(yaw, pitch, _look[2] * (1.0 - part));
        placement.pose = osg::matrixFromEuler(0.0, 0.0, 0.0,
                                   placement.angles[0] * deg_in_rad, placement.angles[1] * deg_in_rad, placement.angles[2] * deg_in_rad);
    }

    placement.pose.setTrans(placement.position);
    placement.tan_half_fov = fov_tangent(_state, _config);

    return placement;
}

// Препятствия (5.8). Обновляет предел выноса и возвращает фактическую длину выноса - не больше желаемой.
// Предел конечен только пока контакт его занизил: тогда он возвращается плавно. Пока препятствий нет,
// предел бесконечен, и вынос равен желаемому - переходы вида, прицела и дистанция свободной камеры
// не замедляются восстановлением после препятствия.
double resolve_collision(CameraState& _state, const CameraConfig& _config, const CollisionCast& _cast,
                         const osg::Vec3d& _eyes, const osg::Vec3d& _desired, double _dt, bool& _error)
{
    const osg::Vec3d offset = _desired - _eyes;
    const double wanted = offset.length();

    double contact = wanted;
    if (_cast)
    {
        contact = _cast(_eyes, _desired, _config.collision_radius);
        if (!std::isfinite(contact) || contact < 0.0 || contact > wanted + cast_tolerance)
        {
            // Ошибка callback: для безопасного результата кадр трактуется как контакт в точке глаз.
            contact = 0.0;
            _error = true;
        }
        else
        {
            contact = std::min(contact, wanted);
        }
    }

    const bool hit = contact < wanted;
    const double safe = hit ? std::max(0.0, contact - _config.collision_margin) : wanted;

    double limit = _state.collision_limit;
    if (hit && safe < limit)
    {
        // Контакт ближе предела: втягивание в тот же кадр.
        limit = safe;
    }
    else if (std::isfinite(limit))
    {
        // Предел занижен контактом: он растёт плавно - к наименьшему из желаемой длины и безопасной.
        const double goal = std::min(wanted, safe);
        if (!(_config.collision_release_halflife > 0.0))
            limit = goal;
        else
            limit += (goal - limit) * (1.0 - std::pow(2.0, -_dt / _config.collision_release_halflife));

        if (std::abs(goal - limit) < collision_snap)
            limit = goal;

        // Предел дошёл до желаемой длины: препятствие больше не сковывает камеру.
        if (limit >= wanted)
            limit = no_limit;
    }

    _state.collision_limit = limit;
    _state.collision_target = safe;

    return std::isfinite(limit) ? limit : wanted;
}

// Значения семи каналов для позы. Углы берутся ближайшими к прежним целям: каналы не делают лишних оборотов.
Channels channel_values(const osg::Vec3d& _position, osg::Vec3d _angles, double _tan_half_fov, const Channels& _previous)
{
    for (int axis = 0; axis < 3; ++axis)
        _angles[axis] -= two_pi * std::round((_angles[axis] - _previous[channel_yaw + axis]) / two_pi);

    return Channels{_position[0], _position[1], _position[2], _angles[0], _angles[1], _angles[2], _tan_half_fov};
}

Channels pose_values(const osg::Matrixd& _pose, const osg::Vec3d& _angles, double _tan_half_fov)
{
    const osg::Vec3d position = _pose.getTrans();

    return Channels{position[0], position[1], position[2], _angles[0], _angles[1], _angles[2], _tan_half_fov};
}

// Длительность поездки панели (5.10): по большей из затрат времени на путь и на поворот, в настроенных пределах.
double panel_duration(const CameraConfig& _config, const Channels& _from, const Channels& _to)
{
    const osg::Vec3d offset(_to[channel_x] - _from[channel_x], _to[channel_y] - _from[channel_y], _to[channel_z] - _from[channel_z]);
    const osg::Vec3d turn(_to[channel_yaw] - _from[channel_yaw], _to[channel_pitch] - _from[channel_pitch], _to[channel_roll] - _from[channel_roll]);

    const double angle = std::max({std::abs(turn[0]), std::abs(turn[1]), std::abs(turn[2])});
    const double seconds = std::max(offset.length() / _config.panel_speed, angle / (_config.panel_angular_speed * rad_in_deg));

    return std::clamp(seconds, _config.panel_min_duration, _config.panel_max_duration);
}

// Новые цели всех семи каналов с общей длительностью: отрезки начинаются от текущих значений и скоростей.
void retarget_panel(PanelTransitionState& _panel, const Channels& _targets, double _duration, double _stop_duration)
{
    for (std::size_t i = 0; i < _targets.size(); ++i)
    {
        ScalarTransitionState& channel = _panel.channels[i];

        // На отрезке с движущейся целью скорость канала - это скорость относительно цели плюс скорость цели.
        const double relative = channel.velocity;
        const double share = channel.active ? curve(std::clamp(channel.elapsed / channel.duration, 0.0, 1.0)) : 0.0;
        channel.velocity = relative + _panel.target_velocity[i] * share;
        _panel.target_velocity[i] = 0.0;

        // Цель, совпавшая со значением при ненулевой скорости, - тормозной отрезок. Цель позы проходит
        // через разложение углов и может отличаться от значения канала на округление.
        const bool braking = std::abs(_targets[i] - channel.value) <= panel_rest_tolerance && channel.velocity != 0.0;
        const ScalarTransitionResult result = ScalarTransition::set_target(channel, _targets[i], braking ? _stop_duration : _duration, no_limit);

        if (result != ScalarTransitionResult::advanced && result != ScalarTransitionResult::completed)
            channel.velocity = relative;
    }

    _panel.previous_targets = _targets;
    _panel.segment_duration = _duration;
}

// Сколько осталось самому короткому из активных отрезков; 0, если активных нет.
double remaining_time(const std::array<ScalarTransitionState, PanelTransitionState::channel_count>& _channels)
{
    double remaining = 0.0;
    for (const ScalarTransitionState& channel : _channels)
    {
        if (!channel.active)
            continue;

        const double left = channel.duration - channel.elapsed;
        remaining = remaining > 0.0 ? std::min(remaining, left) : left;
    }

    return remaining;
}

// Оценка сверху длины пути камеры на участке от третьего вида к свободной камере (раздел 6).
double swing_estimate(const CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look)
{
    const double arm = arm_length(_config, _state.aim.value);
    const double radius = _state.free_distance.value;
    const double turn = std::abs(wrap_angle(_state.free_yaw.value - _look[0]));
    const double tilt = std::abs(_state.free_pitch.value - _look[1]);

    return std::max(radius, arm) * (turn + tilt) + std::abs(radius - arm) + node_length(_config, _state.aim.value);
}

// Начинает следующий отрезок view: до цели или до значения 1, если цель по другую сторону от него.
void start_view_stretch(CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look)
{
    const double from = _state.view.value;
    const double goal = _state.view_goal;

    // Значение 1 всегда бывает концом отрезка.
    double end = goal;
    if (from != third_person && (from < third_person) != (goal < third_person))
        end = third_person;

    if (end == from)
    {
        // Тормозный отрезок: цель уже достигнута, скорость ещё есть.
        if (_state.view.velocity != 0.0)
            restart(_state.view, end, _config.view_stop_duration, speed_cap / min_duration(_config));

        return;
    }

    // Отрезок на участке от третьего вида к свободной камере идёт медленнее единицы view_duration:
    // его длительность не меньше оценки пути, делённой на скорость камеры на этом пути.
    double per_unit = _config.view_duration;
    if (from > third_person || end > third_person)
        per_unit = std::max(_config.view_duration, swing_estimate(_state, _config, _look) / _config.free_swing_speed);

    restart(_state.view, end, per_unit * std::abs(end - from), speed_cap / min_duration(_config));
}

// Вход в свободную камеру (5.6): каналы принимают текущее размещение камеры.
void start_free_camera(CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look)
{
    double yaw = _look[0];
    double pitch = _look[1];
    double distance = arm_length(_config, _state.aim.value);

    if (_state.panel.active)
    {
        // Камеру ведёт панель: её поза и есть текущее размещение.
        const osg::Vec3d position(_state.panel.channels[channel_x].value, _state.panel.channels[channel_y].value,
                                  _state.panel.channels[channel_z].value);
        yaw = _state.panel.channels[channel_yaw].value;
        pitch = _state.panel.channels[channel_pitch].value;
        distance = (position - _state.last_eyes.getTrans()).length();
    }

    const ScalarBounds pitch_range = pitch_bounds(_config);
    const ScalarBounds distance_range = distance_bounds(_config);

    rest(_state.free_yaw, yaw);
    rest(_state.free_pitch, std::clamp(pitch, pitch_range.minimum, pitch_range.maximum));
    rest(_state.free_distance, std::clamp(distance, distance_range.minimum, distance_range.maximum));
}

void set_view_goal(CameraState& _state, const CameraConfig& _config, double _target, const osg::Vec3d& _look)
{
    if (!std::isfinite(_target))
        return;

    const double goal = std::clamp(_target, first_person, free_camera);
    const bool changed = goal != _state.view_goal;

    if (changed)
    {
        if (goal == free_camera && _state.view_goal != free_camera)
            start_free_camera(_state, _config, _look);

        _state.view_goal = goal;
    }

    // Отрезок к новой цели начинается сразу; следующий участок - когда предыдущий пройден.
    if (_state.view.active && !changed)
        return;
    if (!_state.view.active && _state.view.value == goal)
        return;

    start_view_stretch(_state, _config, _look);
}

void set_aim_goal(CameraState& _state, const CameraConfig& _config, double _target)
{
    if (!std::isfinite(_target))
        return;

    const double goal = std::clamp(_target, aim_off, aim_on);
    if (!_state.aim.active && _state.aim.value == goal)
        return;                                 // цель достигнута
    if (_state.aim.active && goal == _state.aim.target)
        return;                                 // та же цель не перезапускает отрезок

    // Длительность - по направлению движения; при нулевом остаточном пути - тормозная.
    const double path = std::abs(goal - _state.aim.value);
    const double per_unit = goal >= _state.aim.value ? _config.aim_in_duration : _config.aim_out_duration;

    restart(_state.aim, goal, path > 0.0 ? per_unit * path : _config.aim_stop_duration, speed_cap / min_duration(_config));
}

// Прибавляет приращение к цели канала свободной камеры (5.6).
void step_free(ScalarTransitionState& _channel, double _delta, double _per_unit, double _stop_duration,
               std::optional<ScalarBounds> _bounds, bool _wrapped)
{
    if (_delta == 0.0 || !std::isfinite(_delta))
        return;

    double target = _channel.target + _delta;
    if (_bounds)
        target = std::clamp(target, _bounds->minimum, _bounds->maximum);   // цель, вышедшая за предел, остаётся на границе

    if (_wrapped)
    {
        // Нормализуется только разность: само состояние угла остаётся непрерывным и развёрнутым.
        const double difference = target - _channel.value;
        if (std::abs(difference) > pi)
            target = _channel.value + wrap_angle(difference);
    }

    if (target == _channel.target)
        return;

    const double path = std::abs(target - _channel.value);

    restart(_channel, target, path > 0.0 ? _per_unit * path : _stop_duration, speed_cap / _per_unit);
}

void step_panel(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look, double _dt)
{
    PanelTransitionState& panel = _state.panel;

    if (panel.returning_to_character)
    {
        // Движущаяся цель (5.10): поза персонажа подставляется в формулу отрезков каждый кадр.
        // Отрезки не перезапускаются - начало, начальная скорость и длительность остаются прежними.
        const Placement goal = place(_state, _config, _eyes, _look);
        const Channels targets = channel_values(goal.position, goal.angles, goal.tan_half_fov, panel.previous_targets);
        const double remaining = remaining_time(panel.channels);

        for (std::size_t i = 0; i < targets.size(); ++i)
        {
            ScalarTransitionState& channel = panel.channels[i];
            panel.target_velocity[i] = channel.active ? (targets[i] - panel.previous_targets[i]) / _dt : 0.0;

            if (!channel.active && channel.value != targets[i])
            {
                // Канал уже пришёл, а цель ушла: он догоняет её к концу поездки.
                if (remaining > 0.0)
                    ScalarTransition::set_target(channel, targets[i], std::max(remaining, _dt), no_limit);
                else
                    channel.value = targets[i];
            }

            channel.target = targets[i];
        }

        panel.previous_targets = targets;
        panel.target_pose = goal.pose;
        panel.target_fovy = fov_from_tangent(goal.tan_half_fov);
    }

    for (ScalarTransitionState& channel : panel.channels)
        ScalarTransition::update(channel, _dt);
}

// Шаг времени для текущих отрезков и пружины. Новые цели принимаются после него.
void step_time(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look, double _dt)
{
    const osg::Vec3d eyes = _eyes.getTrans();

    // Слежение: пружина обновляется каждый кадр, даже когда её результат не используется.
    if (!_state.spring_started)
    {
        _state.follow_spring = SpringState{eyes, osg::Vec3d(), eyes};
        _state.spring_started = true;
    }
    step_spring(_state.follow_spring, eyes, _dt, _config.follow_position_halflife);

    if (_state.panel.active)
    {
        step_panel(_state, _config, _eyes, _look, _dt);
        return;
    }

    ScalarTransition::update(_state.view, _dt, ScalarBounds{first_person, free_camera});
    ScalarTransition::update(_state.aim, _dt, ScalarBounds{aim_off, aim_on});
    ScalarTransition::update(_state.free_yaw, _dt);
    ScalarTransition::update(_state.free_pitch, _dt, pitch_bounds(_config));
    ScalarTransition::update(_state.free_distance, _dt, distance_bounds(_config));

    // Диапазон мог измениться вместе с конфигурацией или снимком.
    rest_within(_state.free_pitch, pitch_bounds(_config));
    rest_within(_state.free_distance, distance_bounds(_config));
}

// Новые цели: влияют на выход со следующего кадра.
void accept_targets(CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look, const CameraInput& _input)
{
    set_view_goal(_state, _config, _input.view_target, _look);
    set_aim_goal(_state, _config, _input.aim_target);

    // Приращения каналов свободной камеры действуют, пока цель view - свободная камера или view больше 1.
    if (_state.view_goal != free_camera && !(_state.view.value > third_person))
        return;

    step_free(_state.free_yaw, _input.free_yaw_delta, _config.free_turn_duration, _config.free_yaw_stop_duration, std::nullopt, true);
    step_free(_state.free_pitch, _input.free_pitch_delta, _config.free_turn_duration, _config.free_pitch_stop_duration, pitch_bounds(_config), false);
    step_free(_state.free_distance, _input.free_distance_delta, _config.free_zoom_duration, _config.free_distance_stop_duration, distance_bounds(_config), false);
}

// Идёт переход: активен отрезок текущего режима - семь каналов панели либо view, aim и, на участке
// свободной камеры, её каналы.
bool moving(const CameraState& _state)
{
    if (_state.panel.active)
        return any_active(_state.panel.channels);

    return _state.view.active || _state.aim.active
        || (_state.view.value > third_person
            && (_state.free_yaw.active || _state.free_pitch.active || _state.free_distance.active));
}

// Выход кадра по состоянию. Кроме кадра с нулевым шагом обновляет предел выноса и флаг скрытия тела.
CameraOutput evaluate(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look,
                      double _dt, const CollisionCast& _cast, bool _changes, osg::Vec3d& _angles, double& _tan_half_fov)
{
    CameraOutput output;
    output.weapon_fov = _config.weapon_fov;

    const osg::Vec3d eyes = _eyes.getTrans();
    osg::Vec3d position;
    _angles = _state.last_angles;

    if (_state.panel.active)
    {
        // Режим панели: камеру ведёт переход позы, препятствия не проверяются.
        const bool riding = any_active(_state.panel.channels);

        if (_state.panel.returning_to_character && !riding)
        {
            // Последний кадр возврата: выводится сама целевая поза - побитово равная выходу решателя состояний.
            const Placement goal = place(_state, _config, _eyes, _look);

            if (_changes)
                _state.panel.active = false;

            output.pose = goal.pose;
            output.fovy = fov_from_tangent(goal.tan_half_fov);
            output.sensitivity = sensitivity_of(_state, _config, goal.tan_half_fov);
            _tan_half_fov = goal.tan_half_fov;
            _angles = goal.angles;
        }
        else if (!riding)
        {
            // Поездка в заданную позу закончена: выводится сама эта поза.
            output.pose = _state.panel.target_pose;
            output.fovy = _state.panel.target_fovy;
            output.sensitivity = 1.0;
            _tan_half_fov = std::tan(_state.panel.target_fovy * 0.5 * rad_in_deg);
        }
        else
        {
            // Положение меняется по прямой в мировых координатах, ориентация - по трём углам.
            const ScalarTransitionState* const channel = _state.panel.channels.data();
            const osg::Vec3d orientation(channel[channel_yaw].value, channel[channel_pitch].value, channel[channel_roll].value);

            output.pose = osg::matrixFromEuler(channel[channel_x].value, channel[channel_y].value, channel[channel_z].value,
                                    orientation[0] * deg_in_rad, orientation[1] * deg_in_rad, orientation[2] * deg_in_rad);
            output.fovy = fov_from_tangent(channel[channel_tan].value);
            output.sensitivity = 1.0;
            _tan_half_fov = channel[channel_tan].value;
            _angles = orientation;
        }

        position = output.pose.getTrans();
    }
    else
    {
        const Placement placement = place(_state, _config, _eyes, _look);
        const osg::Vec3d offset = placement.position - eyes;
        const double wanted = offset.length();

        // Фактический вынос не превосходит предела; в кадре с нулевым шагом предел не меняется.
        double limit = _state.collision_limit;
        if (_changes)
            limit = resolve_collision(_state, _config, _cast, eyes, placement.position, _dt, output.collision_error);
        else if (!(limit < wanted))
            limit = wanted;

        position = limit < wanted ? eyes + offset * (limit / wanted) : placement.position;

        output.pose = placement.pose;
        output.pose.setTrans(position);
        output.fovy = fov_from_tangent(placement.tan_half_fov);
        output.sensitivity = sensitivity_of(_state, _config, placement.tan_half_fov);
        _tan_half_fov = placement.tan_half_fov;
        _angles = placement.angles;
    }

    output.moving = moving(_state);

    // Скрытие тела (5.9): два порога не дают видимости мигать.
    const double distance = (position - eyes).length();
    if (_changes)
    {
        if (distance < _config.hide_body_on_distance)
            _state.hide_body = true;
        else if (distance > _config.hide_body_off_distance)
            _state.hide_body = false;
    }
    output.hide_body = _state.hide_body;

    return output;
}

}


std::expected<void, ConfigError> CameraConfig::validate() const
{
    const auto fail = [](const char* _field, const char* _reason) -> std::expected<void, ConfigError>
        {
            return std::unexpected(ConfigError{_field, _reason});
        };

    struct Field
    {
        double          value;
        const char*     name;
    };

    // Длительности, скорости, радиусы и отступы, служащие делителями или физическими ограничениями.
    const Field positive[] = {
        {view_duration, "view_duration"},
        {view_stop_duration, "view_stop_duration"},
        {aim_in_duration, "aim_in_duration"},
        {aim_out_duration, "aim_out_duration"},
        {aim_stop_duration, "aim_stop_duration"},
        {free_turn_duration, "free_turn_duration"},
        {free_zoom_duration, "free_zoom_duration"},
        {free_yaw_stop_duration, "free_yaw_stop_duration"},
        {free_pitch_stop_duration, "free_pitch_stop_duration"},
        {free_distance_stop_duration, "free_distance_stop_duration"},
        {free_swing_speed, "free_swing_speed"},
        {collision_radius, "collision_radius"},
        {panel_speed, "panel_speed"},
        {panel_angular_speed, "panel_angular_speed"},
        {panel_min_duration, "panel_min_duration"},
        {panel_max_duration, "panel_max_duration"},
        {panel_stop_duration, "panel_stop_duration"},
        {max_dt, "max_dt"},
    };
    for (const Field& field : positive)
    {
        if (!(std::isfinite(field.value) && field.value > 0.0))
            return fail(field.name, "must be finite and positive");
    }

    // Времена полураспада и отступ могут быть нулём: это отключает соответствующее сглаживание.
    const Field nonnegative[] = {
        {follow_position_halflife, "follow_position_halflife"},
        {collision_release_halflife, "collision_release_halflife"},
        {collision_margin, "collision_margin"},
    };
    for (const Field& field : nonnegative)
    {
        if (!(std::isfinite(field.value) && field.value >= 0.0))
            return fail(field.name, "must be finite and not negative");
    }

    const Field finite[] = {
        {arm_length, "arm_length"},
        {arm_length_aim, "arm_length_aim"},
        {shoulder[0], "shoulder"},
        {shoulder[1], "shoulder"},
        {shoulder[2], "shoulder"},
        {shoulder_aim[0], "shoulder_aim"},
        {shoulder_aim[1], "shoulder_aim"},
        {shoulder_aim[2], "shoulder_aim"},
        {view_arc[0], "view_arc"},
        {view_arc[1], "view_arc"},
        {view_arc[2], "view_arc"},
        {hide_body_on_distance, "hide_body_on_distance"},
        {hide_body_off_distance, "hide_body_off_distance"},
    };
    for (const Field& field : finite)
    {
        if (!std::isfinite(field.value))
            return fail(field.name, "must be finite");
    }

    const Field degrees[] = {
        {fov_first, "fov_first"},
        {fov_first_aim, "fov_first_aim"},
        {fov_third, "fov_third"},
        {fov_third_aim, "fov_third_aim"},
        {fov_free, "fov_free"},
        {weapon_fov, "weapon_fov"},
    };
    for (const Field& field : degrees)
    {
        if (!(field.value > 0.0 && field.value < 180.0))
            return fail(field.name, "must be between 0 and 180 degrees");
    }

    if (!(view_arc.length() > 0.0))
        return fail("view_arc", "must not be a zero vector");
    if (!(collision_margin <= collision_radius))
        return fail("collision_margin", "must not exceed collision_radius");
    if (!(free_pitch_limit > 0.0 && free_pitch_limit < 90.0))
        return fail("free_pitch_limit", "must be between 0 and 90 degrees");
    if (!(free_min_distance > 0.0 && free_min_distance <= free_max_distance))
        return fail("free_min_distance", "must be positive and not greater than free_max_distance");
    if (!(panel_min_duration <= panel_max_duration))
        return fail("panel_min_duration", "must not be greater than panel_max_duration");
    if (!(hide_body_on_distance < hide_body_off_distance))
        return fail("hide_body_off_distance", "must be greater than hide_body_on_distance");

    return {};
}

CameraRig::CameraRig(const CameraConfig& _config)
    : config_(_config)
{
    // Старт - третий вид без прицела, без движения.
    rest(state_.view, third_person);
    state_.view_goal = third_person;
}

std::expected<CameraRig, ConfigError> CameraRig::create(const CameraConfig& _config)
{
    const std::expected<void, ConfigError> valid = _config.validate();
    if (!valid)
        return std::unexpected(valid.error());

    return CameraRig(_config);
}

CameraOutput CameraRig::update(const CameraInput& _input)
{
    CameraOutput output = output_;
    output.collision_error = false;
    output.input_error = false;

    // Некорректный шаг времени или поза головы: состояние не меняется, выход повторяет предыдущий.
    if (!std::isfinite(_input.dt) || _input.dt < 0.0 || !finite_matrix(_input.eyes))
    {
        output.input_error = true;
        output_ = output;

        return output;
    }

    const double dt = std::min(_input.dt, config_.max_dt);
    CameraState& state = state_;
    const bool changes = dt > 0.0;

    // Углы взгляда - непрерывным разложением позы головы относительно углов предыдущего кадра.
    const osg::Vec3d look_degrees = osg::eulerFromMatrixDeg(_input.eyes, state.previous_pose_angles);
    const osg::Vec3d look(look_degrees * rad_in_deg);

    if (changes)
        step_time(state, config_, _input.eyes, look, dt);

    osg::Vec3d angles;
    double tan_half_fov = 0.0;
    output = evaluate(state, config_, _input.eyes, look, dt, _input.cast, changes, angles, tan_half_fov);

    if (changes)
    {
        // Запоминается фактический выход: из него выходят отрезки панели, по разности двух кадров - их скорости.
        state.earlier_pose = state.last_pose;
        state.earlier_angles = state.last_angles;
        state.earlier_tan_half_fov = state.last_tan_half_fov;
        state.has_earlier = state.has_last;

        state.last_pose = output.pose;
        state.last_angles = angles;
        state.last_tan_half_fov = tan_half_fov;
        state.has_last = true;
        state.last_eyes = _input.eyes;
        state.last_step = dt;
        state.previous_pose_angles = look_degrees;

        accept_targets(state, config_, look, _input);

        // Цели приняты: в кадре, где один отрезок view закончился и начался следующий, переход продолжается.
        output.moving = moving(state);
    }

    output_ = output;

    return output;
}

void CameraRig::set_panel_target(const osg::Matrixd& _pose, double _fovy)
{
    if (!finite_matrix(_pose) || !std::isfinite(_fovy) || !(_fovy > 0.0) || !(_fovy < 180.0))
        return;

    CameraState& state = state_;
    PanelTransitionState& panel = state.panel;
    Channels from;

    for (std::size_t i = 0; i < from.size(); ++i)
        from[i] = panel.channels[i].value;

    if (!panel.active)
    {
        // Вход из состояний персонажа: отрезки выходят из последней фактической позы; их скорости - разности
        // поз за последний кадр. В первом кадре и после teleport() скорости нулевые.
        from = pose_values(state.last_pose, state.last_angles, state.last_tan_half_fov);
        const Channels earlier = pose_values(state.earlier_pose, state.earlier_angles, state.earlier_tan_half_fov);
        const bool has_velocity = state.has_last && state.has_earlier && state.last_step > 0.0;

        for (std::size_t i = 0; i < from.size(); ++i)
        {
            // Прежняя цель отработанного перехода не должна блокировать новый отрезок.
            panel.channels[i].value = from[i];
            panel.channels[i].target = from[i];
            panel.channels[i].velocity = has_velocity ? (from[i] - earlier[i]) / state.last_step : 0.0;
        }
    }

    // Углы цели - непрерывным разложением, ближайшие к начальным: разница рыскания - по кратчайшей стороне.
    const osg::Vec3d start_degrees(from[channel_yaw] * deg_in_rad, from[channel_pitch] * deg_in_rad, from[channel_roll] * deg_in_rad);
    const osg::Vec3d target_degrees = osg::eulerFromMatrixDeg(_pose, start_degrees);

    const Channels to = pose_values(_pose, target_degrees * rad_in_deg, std::tan(_fovy * 0.5 * rad_in_deg));

    retarget_panel(panel, to, panel_duration(config_, from, to), config_.panel_stop_duration);

    panel.active = true;
    panel.returning_to_character = false;
    panel.target_pose = _pose;
    panel.target_fovy = _fovy;
}

void CameraRig::follow(double _view, double _aim)
{
    CameraState& state = state_;
    PanelTransitionState& panel = state.panel;
    const osg::Vec3d look(state.previous_pose_angles * rad_in_deg);

    // Цели view и aim меняются сразу, но пока активен режим панели их значения не подменяют позу панели.
    set_view_goal(state, config_, _view, look);
    set_aim_goal(state, config_, _aim);

    if (!panel.active || panel.returning_to_character)
        return;

    // Возврат к персонажу: явная новая цель - поза, вычисленная из состояний персонажа. Дальше цель движется
    // по правилу 5.10, без перезапуска отрезков.
    const Placement goal = place(state, config_, state.last_eyes, look);
    const Channels to = channel_values(goal.position, goal.angles, goal.tan_half_fov, panel.previous_targets);
    Channels from;

    for (std::size_t i = 0; i < from.size(); ++i)
        from[i] = panel.channels[i].value;

    retarget_panel(panel, to, panel_duration(config_, from, to), config_.panel_stop_duration);

    panel.returning_to_character = true;
    panel.target_pose = goal.pose;
    panel.target_fovy = fov_from_tangent(goal.tan_half_fov);
}

void CameraRig::teleport(const osg::Matrixd& _eyes)
{
    if (!finite_matrix(_eyes))
        return;

    CameraState& state = state_;

    // Все отрезки завершаются с нулевой скоростью; цели сохраняются и ограничиваются диапазонами.
    state.view_goal = std::clamp(state.view_goal, first_person, free_camera);
    rest(state.view, state.view_goal);
    rest(state.aim, std::clamp(state.aim.target, aim_off, aim_on));

    const ScalarBounds pitch_range = pitch_bounds(config_);
    const ScalarBounds distance_range = distance_bounds(config_);
    rest(state.free_yaw, state.free_yaw.target);
    rest(state.free_pitch, std::clamp(state.free_pitch.target, pitch_range.minimum, pitch_range.maximum));
    rest(state.free_distance, std::clamp(state.free_distance.target, distance_range.minimum, distance_range.maximum));
    state.panel.active = false;
    state.panel.returning_to_character = false;

    // Ведомая точка пружины - точно в новой точке глаз, скорость нулевая.
    const osg::Vec3d eyes = _eyes.getTrans();
    state.follow_spring = SpringState{eyes, osg::Vec3d(), eyes};
    state.spring_started = true;
    state.last_eyes = _eyes;
    state.previous_pose_angles = osg::eulerFromMatrixDeg(_eyes, state.previous_pose_angles);

    // Вывод строится из сохранённых целей и новой позы головы. Предел выноса сбрасывается в желаемую длину
    // текущего вида: сама проверка препятствий выполняется в следующем update().
    state.collision_limit = no_limit;
    state.collision_target = no_limit;

    osg::Vec3d angles;
    double tan_half_fov = 0.0;
    output_ = evaluate(state, config_, _eyes, state.previous_pose_angles * rad_in_deg, 0.0, CollisionCast(), true, angles, tan_half_fov);

    // Скрытие тела немедленно пересчитывается по новой целевой позе.
    state.hide_body = (output_.pose.getTrans() - eyes).length() < config_.hide_body_on_distance;
    output_.hide_body = state.hide_body;

    state.last_pose = output_.pose;
    state.last_angles = angles;
    state.last_tan_half_fov = tan_half_fov;
    state.has_last = true;

    // Скорости для следующего входа в панель не определены.
    state.has_earlier = false;
}

std::expected<void, ConfigError> CameraRig::set_config(const CameraConfig& _config)
{
    const std::expected<void, ConfigError> valid = _config.validate();
    if (!valid)
        return valid;

    config_ = _config;

    // Канал вне нового диапазона: неактивный останавливается на ближайшей границе сразу,
    // активный - в следующем update(), по правилу пересечения.
    rest_within(state_.free_pitch, pitch_bounds(config_));
    rest_within(state_.free_distance, distance_bounds(config_));

    return {};
}

CameraOutput CameraRig::state() const
{
    return output_;
}

CameraState CameraRig::save() const
{
    return state_;
}

std::expected<void, RestoreError> CameraRig::restore(const CameraState& _state)
{
    if (_state.version != CameraState::current_version)
        return std::unexpected(RestoreError::version);

    // Сегменты не пересчитываются и скорости не обнуляются: выход пересобирается из восстановленного состояния.
    state_ = _state;

    const osg::Vec3d look_degrees = osg::eulerFromMatrixDeg(state_.last_eyes, state_.previous_pose_angles);
    osg::Vec3d angles;
    double tan_half_fov = 0.0;
    output_ = evaluate(state_, config_, state_.last_eyes, look_degrees * rad_in_deg, 0.0, CollisionCast(), false, angles, tan_half_fov);

    return {};
}
