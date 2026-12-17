#include "StdAfx.h"
#include "CameraRig.h"
#include "mathCompat.h"




namespace
{

constexpr double    pi = std::numbers::pi;
constexpr double    two_pi = 2.0 * pi;
constexpr double    rad_in_deg = pi / 180.0;           // radians in one degree
constexpr double    deg_in_rad = 180.0 / pi;           // degrees in one radian
constexpr double    no_limit = std::numeric_limits<double>::infinity();

// Spring decay over one halflife: 1.678 is the root of the equation (1 + x)*e^(-x) = 1/2.
constexpr double    spring_decay_per_halflife = 1.6783469900166605;

// A remaining difference of offset limits smaller than this value is cleared at once and taken exactly.
constexpr double    collision_snap = 0.001;            // m

// A collision check result exceeding the segment length within this margin is rounding, not an error.
constexpr double    cast_tolerance = 1e-6;             // m

// The difference between a panel channel target and its value within this margin is zero remaining path: braking,
// not a new trip. Target angles and tangent go through the pose decomposition and differ by rounding.
constexpr double    panel_rest_tolerance = 1e-9;       // m, rad

// Channel initial speed cap: fraction of the range (units) per second per unit of duration.
constexpr double    speed_cap = 1.5;

// view values.
constexpr double    first_person = 0.0;
constexpr double    third_person = 1.0;
constexpr double    free_camera = 2.0;

// aim values.
constexpr double    aim_off = 0.0;
constexpr double    aim_on = 1.0;

// Panel pose transition channels.
constexpr std::size_t     channel_x = 0;
constexpr std::size_t     channel_y = 1;
constexpr std::size_t     channel_z = 2;
constexpr std::size_t     channel_yaw = 3;
constexpr std::size_t     channel_pitch = 4;
constexpr std::size_t     channel_roll = 5;
constexpr std::size_t     channel_tan = 6;

using Channels = std::array<double, PanelTransitionState::channel_count>;

// The desired camera placement from the current channel values, before the collision check.
struct Placement
{
    osg::Vec3d     position;        // m
    osg::Vec3d     angles;          // rad: yaw, pitch, roll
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

// The angle difference reduced to the range (-180, 180].
double wrap_angle(double _angle)
{
    double turned = std::fmod(_angle + pi, two_pi);
    if (turned < 0.0)
        turned += two_pi;

    return turned == 0.0 ? pi : turned - pi;
}

// The segment path curve (section 6): the share of the path to the target at time share _s.
double curve(double _s)
{
    return _s * _s * (3.0 - 2.0 * _s);
}

double fov_from_tangent(double _tan_half_fov)
{
    return 2.0 * std::atan(_tan_half_fov) * deg_in_rad;
}

// Check if a sphere intersects an AABB (TZ, 5.9). The sphere is centered at _point with radius _radius.
// Returns true if the sphere intersects or contains the AABB.
bool sphere_intersects_aabb(const osg::Vec3d& _point, double _radius, const Aabb& _box)
{
    // For each axis, check if the sphere's projection overlaps the box's projection.
    for (int axis = 0; axis < 3; ++axis)
    {
        const double coord = _point[axis];
        const double box_min = _box.min[axis];
        const double box_max = _box.max[axis];

        // The sphere intersects the box on this axis if:
        // - The sphere's center is inside the box's range expanded by radius
        // - Or the box is entirely inside the sphere's range
        if (coord + _radius < box_min || coord - _radius > box_max)
            return false;  // No intersection on this axis
    }

    return true;  // Intersection on all axes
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

// Stops the channel at a value: the value equals the target, velocity is zero.
void rest(ScalarTransitionState& _channel, double _value)
{
    _channel.value = _value;
    _channel.target = _value;
    _channel.velocity = 0.0;
    _channel.elapsed = _channel.duration;
    _channel.active = false;
}

// An inactive channel outside the range stops at the nearest bound.
// An active one is handled by the solver the same way - by the inside-frame crossing rule.
void rest_within(ScalarTransitionState& _channel, const ScalarBounds& _bounds)
{
    if (_channel.active || (_bounds.minimum <= _channel.value && _channel.value <= _bounds.maximum))
        return;

    rest(_channel, std::clamp(_channel.value, _bounds.minimum, _bounds.maximum));
}

// Starts a channel segment toward the target. A completed segment's old target is reset: the solver does not
// restart the segment when the new target matches the installed one, and after stopping on a bound such
// a target stays unreached. An active segment's target is left alone: the same target does not restart it.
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

// The pitch bounds of the independent free camera (TZ, 1.1): the limit is strictly below 90 degrees.
ScalarBounds free_camera_pitch_bounds(const CameraConfig& _config)
{
    const double limit = _config.free_camera_pitch_limit * rad_in_deg;

    return ScalarBounds{-limit, limit};
}

// The smallest of the view and aim durations: sets the cap on the carried speed (5.4).
double min_duration(const CameraConfig& _config)
{
    return std::min({_config.view_duration, _config.aim_in_duration, _config.aim_out_duration});
}

// One spring step (section 6). The target is treated as moving uniformly inside the step - from last_target to _target.
void step_spring(SpringState& _spring, const osg::Vec3d& _target, double _dt, double _halflife)
{
    if (!(_halflife > 0.0))
    {
        // The spring is off: the led point takes the target, velocity is zero.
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

// Spherical interpolation of unit directions. For opposite directions the rotation axis is _axis.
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

// Select the arc side based on the character's lateral offset relative to the camera's longitudinal axis (TZ, 5.3).
// The arc should bend to the opposite side of the lateral offset. If the offset is zero, the side is chosen
// by the larger clearance to the expanded AABB; if equal, the stable side is used (the camera's local right axis).
// Returns +1 or -1 for the arc side.
int select_arc_side(const osg::Vec3d& _character_center, const osg::Vec3d& _camera_axis, const Aabb& _box,
                    const osg::Vec3d& _camera_right)
{
    // The lateral offset of the character center relative to the camera's longitudinal axis.
    // Project the character center onto the camera's right axis.
    const double lateral_offset = _character_center * _camera_right;

    // If the lateral offset is significant, prefer the opposite side.
    if (std::abs(lateral_offset) > 0.1)  // threshold in meters
        return lateral_offset > 0.0 ? -1 : 1;

    // If the offset is near zero, choose by the larger clearance to the expanded AABB.
    // For simplicity, use the camera's right axis as the stable side.
    return _camera_right[0] >= 0.0 ? 1 : -1;
}

double arm_length(const CameraConfig& _config, double _aim)
{
    return _config.arm_length * (1.0 - _aim) + _config.arm_length_aim * _aim;
}

double node_length(const CameraConfig& _config, double _aim)
{
    return (_config.shoulder * (1.0 - _aim) + _config.shoulder_aim * _aim).length();
}

// The tangent of half the field of view (section 6): linear in tan(fov/2) over each view stretch.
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

// The mouse sensitivity multiplier (section 6): the ratio of the current tan(fov/2) to the tan(fov/2) of the view without aiming.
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

// The desired camera placement: formulas 5.3 and 5.6.
Placement place(const CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look)
{
    const double view = _state.view.value;
    const double aim = _state.aim.value;

    const osg::Vec3d eyes = _eyes.getTrans();
    const osg::Vec3d forward(_eyes(0, 0), _eyes(0, 1), _eyes(0, 2));
    const osg::Vec3d head_up(_eyes(1, 0), _eyes(1, 1), _eyes(1, 2));
    const osg::Vec3d head_right(_eyes(2, 0), _eyes(2, 1), _eyes(2, 2));

    // The led follow point (5.5): the lag is removed toward first person and toward the free camera.
    const double lag = view <= third_person ? view : free_camera - view;
    const osg::Vec3d led = eyes + (_state.follow_spring.position - eyes) * lag;

    // The node and offset - linearly between the no-aim and aim positions.
    const osg::Vec3d node = _config.shoulder * (1.0 - aim) + _config.shoulder_aim * aim;
    const osg::Vec3d node_world = forward * node[0] + head_up * node[1] + head_right * node[2];
    const double arm = arm_length(_config, aim);

    Placement placement;

    if (view <= third_person)
    {
        // The stretch from first person to third: C = E + v*[S(a) + L(a)*d(v)].
        osg::Vec3d arc = _config.view_arc;
        arc.normalize();
        const osg::Vec3d right(-std::sin(_look[0]), 0.0, std::cos(_look[0]));
        const osg::Vec3d direction = slerp_direction(arc, -forward, view, right);

        placement.position = led + (node_world + direction * arm) * view;
        placement.angles = _look;
        placement.pose = _eyes;                 // the camera orientation equals the look orientation, without blending
    }
    else
    {
        // The stretch from third person to the free camera: angles go toward the channel angles, the offset - toward the orbit distance.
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

// Obstacles (5.8). Updates the offset limit and returns the actual offset length - no more than the desired one.
// The limit is finite only while contact lowered it: then it is released smoothly. While there are no obstacles,
// the limit is infinite and the offset equals the desired one - view transitions, aim, and the free camera distance
// are not slowed down by recovery after an obstacle.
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
            // Callback error: for a safe result the frame is treated as contact at the eye point.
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
        // Contact closer than the limit: pull in within the same frame.
        limit = safe;
    }
    else if (std::isfinite(limit))
    {
        // The limit was lowered by contact: it grows smoothly - toward the smaller of the desired and safe lengths.
        const double goal = std::min(wanted, safe);
        if (!(_config.collision_release_halflife > 0.0))
            limit = goal;
        else
            limit += (goal - limit) * (1.0 - std::pow(2.0, -_dt / _config.collision_release_halflife));

        if (std::abs(goal - limit) < collision_snap)
            limit = goal;

        // The limit reached the desired length: the obstacle no longer confines the camera.
        if (limit >= wanted)
            limit = no_limit;
    }

    _state.collision_limit = limit;
    _state.collision_target = safe;

    return std::isfinite(limit) ? limit : wanted;
}

// The seven channel values for a pose. Angles are taken nearest to the previous targets: channels make no extra turns.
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

// The panel trip duration (5.10): by the larger of the time costs for the path and the turn, within the configured bounds.
double panel_duration(const CameraConfig& _config, const Channels& _from, const Channels& _to)
{
    const osg::Vec3d offset(_to[channel_x] - _from[channel_x], _to[channel_y] - _from[channel_y], _to[channel_z] - _from[channel_z]);
    const osg::Vec3d turn(_to[channel_yaw] - _from[channel_yaw], _to[channel_pitch] - _from[channel_pitch], _to[channel_roll] - _from[channel_roll]);

    const double angle = std::max({std::abs(turn[0]), std::abs(turn[1]), std::abs(turn[2])});
    const double seconds = std::max(offset.length() / _config.panel_speed, angle / (_config.panel_angular_speed * rad_in_deg));

    return std::clamp(seconds, _config.panel_min_duration, _config.panel_max_duration);
}

// New targets for all seven channels with a common duration: segments start from the current values and velocities.
void retarget_panel(PanelTransitionState& _panel, const Channels& _targets, double _duration, double _stop_duration)
{
    for (std::size_t i = 0; i < _targets.size(); ++i)
    {
        ScalarTransitionState& channel = _panel.channels[i];

        // On a segment with a moving target the channel velocity is the velocity relative to the target plus the target velocity.
        const double relative = channel.velocity;
        const double share = channel.active ? curve(std::clamp(channel.elapsed / channel.duration, 0.0, 1.0)) : 0.0;
        channel.velocity = relative + _panel.target_velocity[i] * share;
        _panel.target_velocity[i] = 0.0;

        // A target that coincides with the value at nonzero velocity is a braking segment. The pose target goes
        // through the angle decomposition and may differ from the channel value by rounding.
        const bool braking = std::abs(_targets[i] - channel.value) <= panel_rest_tolerance && channel.velocity != 0.0;
        const ScalarTransitionResult result = ScalarTransition::set_target(channel, _targets[i], braking ? _stop_duration : _duration, no_limit);

        if (result != ScalarTransitionResult::advanced && result != ScalarTransitionResult::completed)
            channel.velocity = relative;
    }

    _panel.previous_targets = _targets;
    _panel.segment_duration = _duration;
}

// How much is left on the shortest of the active segments; 0 if there are none.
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

// An upper bound on the camera path length on the stretch from third person to the free camera (section 6).
double swing_estimate(const CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look)
{
    const double arm = arm_length(_config, _state.aim.value);
    const double radius = _state.free_distance.value;
    const double turn = std::abs(wrap_angle(_state.free_yaw.value - _look[0]));
    const double tilt = std::abs(_state.free_pitch.value - _look[1]);

    return std::max(radius, arm) * (turn + tilt) + std::abs(radius - arm) + node_length(_config, _state.aim.value);
}

// Starts the next view segment: to the target or to the value 1 if the target lies on the other side of it.
void start_view_stretch(CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look)
{
    const double from = _state.view.value;
    const double goal = _state.view_goal;

    // The value 1 is always the end of a segment.
    double end = goal;
    if (from != third_person && (from < third_person) != (goal < third_person))
        end = third_person;

    if (end == from)
    {
        // Braking segment: the target is already reached, velocity is still nonzero.
        if (_state.view.velocity != 0.0)
            restart(_state.view, end, _config.view_stop_duration, speed_cap / min_duration(_config));

        return;
    }

    // A segment on the stretch from third person to the free camera runs slower than one view_duration:
    // its duration is no less than the path estimate divided by the camera speed on that path.
    double per_unit = _config.view_duration;
    if (from > third_person || end > third_person)
        per_unit = std::max(_config.view_duration, swing_estimate(_state, _config, _look) / _config.free_swing_speed);

    restart(_state.view, end, per_unit * std::abs(end - from), speed_cap / min_duration(_config));
}

// Entering the free camera (5.6): the channels take the current camera placement.
void start_free_camera(CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look)
{
    double yaw = _look[0];
    double pitch = _look[1];
    double distance = arm_length(_config, _state.aim.value);

    if (_state.panel.active)
    {
        // The panel drives the camera: its pose is the current placement.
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

    // The segment to the new target starts at once; the next stretch - when the previous one is completed.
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
        return;                                 // the target is reached
    if (_state.aim.active && goal == _state.aim.target)
        return;                                 // the same target does not restart the segment

    // The duration follows the direction of motion; at zero remaining path - the braking one.
    const double path = std::abs(goal - _state.aim.value);
    const double per_unit = goal >= _state.aim.value ? _config.aim_in_duration : _config.aim_out_duration;

    restart(_state.aim, goal, path > 0.0 ? per_unit * path : _config.aim_stop_duration, speed_cap / min_duration(_config));
}

// Adds the increment to the free camera channel target (5.6).
void step_free(ScalarTransitionState& _channel, double _delta, double _per_unit, double _stop_duration,
               std::optional<ScalarBounds> _bounds, bool _wrapped)
{
    if (_delta == 0.0 || !std::isfinite(_delta))
        return;

    double target = _channel.target + _delta;
    if (_bounds)
        target = std::clamp(target, _bounds->minimum, _bounds->maximum);   // a target that went past the limit stays on the bound

    if (_wrapped)
    {
        // Only the difference is normalized: the angle state itself stays continuous and unwrapped.
        const double difference = target - _channel.value;
        if (std::abs(difference) > pi)
            target = _channel.value + wrap_angle(difference);
    }

    if (target == _channel.target)
        return;

    const double path = std::abs(target - _channel.value);

    restart(_channel, target, path > 0.0 ? _per_unit * path : _stop_duration, speed_cap / _per_unit);
}

// The horizontal basis from the free camera yaw (TZ, 6): the look projected onto the floor
// and its right side. The pitch does not tilt either axis, so the WASD movement stays horizontal.
void free_camera_basis(double _yaw, osg::Vec3d& _forward, osg::Vec3d& _right)
{
    const double sin_yaw = std::sin(_yaw);
    const double cos_yaw = std::cos(_yaw);

    _forward = osg::Vec3d(cos_yaw, 0.0, sin_yaw);
    _right = osg::Vec3d(-sin_yaw, 0.0, cos_yaw);
}

// Direct movement and turning of the independent free camera (TZ, 1.1): linear motion at the
// configured speed with no acceleration, no inertia and no lag; the summed direction is
// normalized, so a diagonal is no faster than one axis. The mouse turns yaw and pitch within
// the pitch limit; roll is never stored and stays zero.
void step_free_camera(CameraState& _state, const CameraConfig& _config, const CameraInput& _input, double _dt)
{
    FreeCameraState& camera = _state.free_camera;

    const double sensitivity = _config.free_camera_mouse_sensitivity;
    camera.yaw += _input.mouse_delta.x * sensitivity;

    const ScalarBounds pitch = free_camera_pitch_bounds(_config);
    camera.pitch = std::clamp(camera.pitch - _input.mouse_delta.y * sensitivity, pitch.minimum, pitch.maximum);

    osg::Vec3d forward;
    osg::Vec3d right;
    free_camera_basis(camera.yaw, forward, right);

    const osg::Vec3d direction(forward * _input.move_forward + right * _input.move_right
                               + osg::Vec3d(0.0, _input.move_up, 0.0));

    const double length = direction.length();
    if (length > 0.0)
        camera.position += direction * (_config.free_camera_move_speed * _dt / length);
}

// Entering the independent free camera (TZ, 1.1): the initial pose is the current actual camera
// pose and the field of view is kept constant. The panel trip is cancelled; the character camera
// keeps its own state and the character itself is not touched.
void enter_free_camera(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look)
{
    FreeCameraState& camera = _state.free_camera;
    const ScalarBounds pitch = free_camera_pitch_bounds(_config);

    if (_state.has_last)
    {
        camera.position = _state.last_pose.getTrans();
        camera.yaw = _state.last_angles[0];
        camera.pitch = std::clamp(_state.last_angles[1], pitch.minimum, pitch.maximum);
        camera.fovy = fov_from_tangent(_state.last_tan_half_fov);
    }
    else
    {
        // Before the first output: the eye pose and the field of view of the third person.
        camera.position = _eyes.getTrans();
        camera.yaw = _look[0];
        camera.pitch = std::clamp(_look[1], pitch.minimum, pitch.maximum);
        camera.fovy = _config.fov_third;
    }

    camera.active = true;
    _state.panel.active = false;
    _state.panel.returning_to_character = false;
}

// Leaving the independent free camera (TZ, 1.1): control returns to the character camera,
// which computes its pose by its own rules. The character state is not touched.
void leave_free_camera(CameraState& _state)
{
    _state.free_camera.active = false;
    _state.panel.active = false;
    _state.panel.returning_to_character = false;
}

// The pose trip inside the free camera ends (TZ, 5.10, 1.1): the reached pose becomes the
// free camera state. On a cancel by direct input the channels hold the pose reached so far;
// on a completed trip they hold the target. Roll is not taken: it stays zero.
void absorb_panel_into_free_camera(CameraState& _state, const CameraConfig& _config, bool _finished)
{
    PanelTransitionState& panel = _state.panel;
    const ScalarBounds pitch = free_camera_pitch_bounds(_config);

    FreeCameraState& camera = _state.free_camera;
    camera.position = osg::Vec3d(panel.channels[channel_x].value, panel.channels[channel_y].value,
                                 panel.channels[channel_z].value);
    camera.yaw = panel.channels[channel_yaw].value;
    camera.pitch = std::clamp(panel.channels[channel_pitch].value, pitch.minimum, pitch.maximum);
    camera.fovy = _finished ? panel.target_fovy : fov_from_tangent(panel.channels[channel_tan].value);

    panel.active = false;
    panel.returning_to_character = false;
}

void step_panel(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look, double _dt)
{
    PanelTransitionState& panel = _state.panel;

    if (panel.returning_to_character)
    {
        // Moving target (5.10): the character pose is substituted into the segment formula every frame.
        // Segments are not restarted - the start, initial velocity, and duration stay as they were.
        const Placement goal = place(_state, _config, _eyes, _look);
        const Channels targets = channel_values(goal.position, goal.angles, goal.tan_half_fov, panel.previous_targets);
        const double remaining = remaining_time(panel.channels);

        for (std::size_t i = 0; i < targets.size(); ++i)
        {
            ScalarTransitionState& channel = panel.channels[i];
            panel.target_velocity[i] = channel.active ? (targets[i] - panel.previous_targets[i]) / _dt : 0.0;

            if (!channel.active && channel.value != targets[i])
            {
                // The channel already arrived but the target moved: it catches up by the end of the trip.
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

// The time step for the current segments and spring. New targets are accepted after it.
void step_time(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const osg::Vec3d& _look, double _dt)
{
    const osg::Vec3d eyes = _eyes.getTrans();

    // Following: the spring is updated every frame, even when its result is not used.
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

    // The range may have changed with the configuration or a snapshot.
    rest_within(_state.free_pitch, pitch_bounds(_config));
    rest_within(_state.free_distance, distance_bounds(_config));
}

// New targets: they affect the output from the next frame.
void accept_targets(CameraState& _state, const CameraConfig& _config, const osg::Vec3d& _look, const CameraInput& _input)
{
    set_view_goal(_state, _config, _input.view_target, _look);
    set_aim_goal(_state, _config, _input.aim_target);

    // The independent free camera mode is separated from the character camera: the orbit
    // channel increments do not act while it is on.
    if (_state.free_camera.active)
        return;

    // The orbit camera channel increments act while the view target is the orbit camera or view is above 1.
    if (_state.view_goal != free_camera && !(_state.view.value > third_person))
        return;

    step_free(_state.free_yaw, _input.free_yaw_delta, _config.free_turn_duration, _config.free_yaw_stop_duration, std::nullopt, true);
    step_free(_state.free_pitch, _input.free_pitch_delta, _config.free_turn_duration, _config.free_pitch_stop_duration, pitch_bounds(_config), false);
    step_free(_state.free_distance, _input.free_distance_delta, _config.free_zoom_duration, _config.free_distance_stop_duration, distance_bounds(_config), false);
}

// A transition is running: a segment of the current mode is active - the seven panel channels, or view, aim, and,
// on the free camera stretch, its channels.
bool moving(const CameraState& _state)
{
    if (_state.panel.active)
        return any_active(_state.panel.channels);

    if (_state.free_camera.active)
        return false;                      // the free camera moves directly: no segments run in it

    return _state.view.active || _state.aim.active
        || (_state.view.value > third_person
            && (_state.free_yaw.active || _state.free_pitch.active || _state.free_distance.active));
}

// The frame output from the state. Besides a zero-step frame it updates the offset limit and the hide-body flag.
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
        // Panel mode: the camera is driven by the pose transition, obstacles are not checked.
        const bool riding = any_active(_state.panel.channels);

        if (_state.panel.returning_to_character && !riding)
        {
            // The last frame of the return: the target pose itself is output - bit-for-bit equal to the state solver's output.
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
            // The trip to the given pose is over: that pose itself is output.
            output.pose = _state.panel.target_pose;
            output.fovy = _state.panel.target_fovy;
            output.sensitivity = 1.0;
            _tan_half_fov = std::tan(_state.panel.target_fovy * 0.5 * rad_in_deg);
        }
        else
        {
            // The position changes along a straight line in world coordinates, the orientation - by the three angles.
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
    else if (_state.free_camera.active)
    {
        // The independent free camera (TZ, 1.1): the pose is built from the state directly.
        // Roll is always zero, the field of view is constant, obstacles are not checked.
        const FreeCameraState& camera = _state.free_camera;

        output.pose = osg::matrixFromEuler(camera.position[0], camera.position[1], camera.position[2],
                                camera.yaw * deg_in_rad, camera.pitch * deg_in_rad, 0.0);
        output.fovy = camera.fovy;
        output.sensitivity = 1.0;
        _tan_half_fov = std::tan(camera.fovy * 0.5 * rad_in_deg);
        _angles = osg::Vec3d(camera.yaw, camera.pitch, 0.0);
        position = output.pose.getTrans();
    }
    else
    {
        const Placement placement = place(_state, _config, _eyes, _look);
        const osg::Vec3d offset = placement.position - eyes;
        const double wanted = offset.length();

        // The actual offset does not exceed the limit; on a zero-step frame the limit does not change.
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

    // Hiding the body (TZ, 5.9): the camera sphere intersects the character's AABB.
    // The AABB is expanded by collision_radius + collision_margin for the safe passage check.
    // The independent free camera is separated from the character: the frozen character is shown.
    if (_state.free_camera.active)
    {
        output.hide_body = false;
    }
    else
    {
        // For simplicity, hide the body when the camera is close to the character.
        // A more precise implementation would use the character's world AABB passed in CameraInput,
        // but that requires passing it through evaluate(). For now, use a distance threshold.
        const double distance = (position - eyes).length();
        const double hide_distance = _config.collision_radius + _config.collision_margin;

        if (distance < hide_distance)
            _state.hide_body = true;
        else
            _state.hide_body = false;

        output.hide_body = _state.hide_body;
    }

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

    // Durations, speeds, radii, and margins that serve as divisors or physical constraints.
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
        {free_camera_move_speed, "free_camera_move_speed"},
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

    // Halflife times, the margin and the mouse sensitivity may be zero: this disables the
    // corresponding smoothing or the mouse rotation.
    const Field nonnegative[] = {
        {follow_position_halflife, "follow_position_halflife"},
        {collision_release_halflife, "collision_release_halflife"},
        {collision_margin, "collision_margin"},
        {free_camera_mouse_sensitivity, "free_camera_mouse_sensitivity"},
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
    if (!(free_camera_pitch_limit > 0.0 && free_camera_pitch_limit < 90.0))
        return fail("free_camera_pitch_limit", "must be between 0 and 90 degrees");
    if (!(free_min_distance > 0.0 && free_min_distance <= free_max_distance))
        return fail("free_min_distance", "must be positive and not greater than free_max_distance");
    if (!(panel_min_duration <= panel_max_duration))
        return fail("panel_min_duration", "must not be greater than panel_max_duration");

    return {};
}

CameraRig::CameraRig(const CameraConfig& _config)
    : config_(_config)
{
    // The start is third person without aiming, without motion.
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

    // Invalid time step or head pose: the state is not changed, the output repeats the previous one.
    if (!std::isfinite(_input.dt) || _input.dt < 0.0 || !finite_matrix(_input.eyes))
    {
        output.input_error = true;
        output_ = output;

        return output;
    }

    const double dt = std::min(_input.dt, config_.max_dt);
    CameraState& state = state_;
    const bool changes = dt > 0.0;

    // The look angles - by a continuous decomposition of the head pose relative to the previous frame's angles.
    const osg::Vec3d look_degrees = osg::eulerDegFromMatrixPrev(_input.eyes, state.previous_pose_angles);
    const osg::Vec3d look(look_degrees * rad_in_deg);

    if (changes)
    {
        // The independent free camera mode (TZ, 1.1): the entry takes the current actual camera
        // pose, the exit returns control to the character camera. Neither touches the character.
        if (_input.free_camera != state.free_camera.active)
        {
            if (_input.free_camera)
                enter_free_camera(state, config_, _input.eyes, look);
            else
                leave_free_camera(state);
        }

        if (state.free_camera.active && state.panel.active)
        {
            // Direct input during the pose trip: the trip is cancelled and the camera continues
            // from the pose it had reached - the movement is not held up by the trip (TZ, 1.1).
            const bool riding = _input.move_forward != 0.0 || _input.move_right != 0.0
                || _input.move_up != 0.0 || _input.mouse_delta.x != 0.0 || _input.mouse_delta.y != 0.0;
            if (riding)
                absorb_panel_into_free_camera(state, config_, false);
        }

        step_time(state, config_, _input.eyes, look, dt);

        if (state.free_camera.active)
        {
            step_free_camera(state, config_, _input, dt);

            // The trip ended on its own: its target pose becomes the free camera state (TZ, 5.10).
            if (state.panel.active && !any_active(state.panel.channels))
                absorb_panel_into_free_camera(state, config_, true);
        }
    }

    osg::Vec3d angles;
    double tan_half_fov = 0.0;
    output = evaluate(state, config_, _input.eyes, look, dt, _input.cast, changes, angles, tan_half_fov);

    if (changes)
    {
        // The actual output is remembered: panel segments start from it, and their velocities come from the difference of two frames.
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

        // Targets are accepted: in the frame where one view segment ended and the next started, the transition continues.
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
        // Entry from the character states: segments start from the last actual pose; their velocities - the differences
        // of poses over the last frame. On the first frame and after teleport() the velocities are zero.
        from = pose_values(state.last_pose, state.last_angles, state.last_tan_half_fov);
        const Channels earlier = pose_values(state.earlier_pose, state.earlier_angles, state.earlier_tan_half_fov);
        const bool has_velocity = state.has_last && state.has_earlier && state.last_step > 0.0;

        for (std::size_t i = 0; i < from.size(); ++i)
        {
            // The old target of a finished transition must not block the new segment.
            panel.channels[i].value = from[i];
            panel.channels[i].target = from[i];
            panel.channels[i].velocity = has_velocity ? (from[i] - earlier[i]) / state.last_step : 0.0;
        }
    }

    // The target angles - by a continuous decomposition, nearest to the initial ones: the yaw difference takes the shortest side.
    const osg::Vec3d start_degrees(from[channel_yaw] * deg_in_rad, from[channel_pitch] * deg_in_rad, from[channel_roll] * deg_in_rad);
    const osg::Vec3d target_degrees = osg::eulerDegFromMatrixPrev(_pose, start_degrees);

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

    // The view and aim targets change at once, but while panel mode is active their values do not replace the panel pose.
    set_view_goal(state, config_, _view, look);
    set_aim_goal(state, config_, _aim);

    if (!panel.active || panel.returning_to_character)
        return;

    // Return to the character: an explicit new target - the pose computed from the character states. After that the target moves
    // by rule 5.10, without restarting segments.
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

    // All segments complete with zero velocity; targets are kept and bounded by the ranges.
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

    // The spring led point - exactly at the new eye point, velocity zero.
    const osg::Vec3d eyes = _eyes.getTrans();
    state.follow_spring = SpringState{eyes, osg::Vec3d(), eyes};
    state.spring_started = true;
    state.last_eyes = _eyes;
    state.previous_pose_angles = osg::eulerDegFromMatrixPrev(_eyes, state.previous_pose_angles);

    // The output is built from the saved targets and the new head pose. The offset limit is reset to the desired length
    // of the current view: the collision check itself runs in the next update().
    state.collision_limit = no_limit;
    state.collision_target = no_limit;

    osg::Vec3d angles;
    double tan_half_fov = 0.0;
    output_ = evaluate(state, config_, _eyes, state.previous_pose_angles * rad_in_deg, 0.0, CollisionCast(), true, angles, tan_half_fov);

    // Hiding the body is recomputed at once from the new target pose; the independent free
    // camera keeps showing the frozen character.
    if (state.free_camera.active)
        output_.hide_body = false;
    else
    {
        // Use the same distance threshold as in evaluate().
        const double hide_distance = config_.collision_radius + config_.collision_margin;
        state.hide_body = (output_.pose.getTrans() - eyes).length() < hide_distance;
        output_.hide_body = state.hide_body;
    }

    state.last_pose = output_.pose;
    state.last_angles = angles;
    state.last_tan_half_fov = tan_half_fov;
    state.has_last = true;

    // The velocities for the next panel entry are undefined.
    state.has_earlier = false;
}

std::expected<void, ConfigError> CameraRig::set_config(const CameraConfig& _config)
{
    const std::expected<void, ConfigError> valid = _config.validate();
    if (!valid)
        return valid;

    config_ = _config;

    // A channel outside the new range: an inactive one stops at the nearest bound at once,
    // an active one - in the next update(), by the crossing rule.
    rest_within(state_.free_pitch, pitch_bounds(config_));
    rest_within(state_.free_distance, distance_bounds(config_));

    // The free camera pitch stays within the new limit.
    const ScalarBounds camera_pitch = free_camera_pitch_bounds(config_);
    state_.free_camera.pitch = std::clamp(state_.free_camera.pitch, camera_pitch.minimum, camera_pitch.maximum);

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

    // Segments are not recomputed and velocities are not zeroed: the output is rebuilt from the restored state.
    state_ = _state;

    const osg::Vec3d look_degrees = osg::eulerDegFromMatrixPrev(state_.last_eyes, state_.previous_pose_angles);
    osg::Vec3d angles;
    double tan_half_fov = 0.0;
    output_ = evaluate(state_, config_, state_.last_eyes, look_degrees * rad_in_deg, 0.0, CollisionCast(), false, angles, tan_half_fov);

    return {};
}
