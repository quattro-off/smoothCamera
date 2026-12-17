#ifndef CAMERA_RIG__H_
#define CAMERA_RIG__H_

#include <array>
#include <cstdint>
#include <expected>
#include <functional>
#include <limits>
#include <optional>

#include <osg/Matrixd>
#include <osg/Vec3d>

#include "mathCompat.h"
#include "ScalarTransition.h"

// Collision check: a sphere of radius _radius travels from point _from to point _to.
// Returns the distance travelled up to contact; if there are no obstacles - the distance to _to.
// The result must be finite and lie in [0, length(_to - _from)]; any other value -
// an error (5.8): the camera stays at the eye point, and collision_error is raised in the frame output.
using CollisionCast = std::function<double(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius)>;

// Detour arc side from the azimuth rule (TZ, 5.3). The arc between first person
// and third person bends around the character instead of through it.
// A_t is the eyes pose's look direction projected onto the horizontal plane
// (its forward row with Y zeroed); A_d is the direction from the camera's
// current position to the eye point, projected the same way - the way the
// camera is heading. Zero the Y components of both before comparing azimuths:
// the dot gate below is sensitive to them, the cross product's Y component is not.
//
// The arc is used while the look agrees with that heading (A_t * A_d > 0);
// otherwise the camera pulls straight back with no bulge. The side is the sign
// of the Y component of A_t ^ A_d and scales the bulge along the camera's
// horizontal right axis: +1 bulges toward the camera's right, -1 toward its
// left. Parallel directions carry no lateral signal and keep the stable side
// (+1). The clearance tie-break of TZ 5.3 (comparing the two mirror candidates
// against the character AABB and obstacles) is deferred until the character
// AABB is wired in.
// Returns -1 or +1.
int select_arc_side(const osg::Vec3d& _look_dir, const osg::Vec3d& _path_dir);

// Which setting is wrong.
struct ConfigError
{
    const char*     field;              // the parameter name
    const char*     reason;             // what is wrong
};

// A snapshot of another version is not restored.
enum class RestoreError
{
    version
};

// All mechanism parameters (TZ, section 8). Default values are starting points for tuning.
struct CameraConfig
{
    // Transition times, seconds.
    double          view_duration = 0.30;               // first person <-> third person; the shortest duration of the path to the free camera and back
    double          view_stop_duration = 0.30;          // view braking when the new target coincides with the current value at nonzero speed
    double          aim_in_duration = 0.18;             // entering the aim
    double          aim_out_duration = 0.22;            // leaving the aim
    double          aim_stop_duration = 0.22;           // aim braking at zero remaining path

    // Third person: node and offset. Character frame: X - forward, Y - up, Z - right.
    double          arm_length = 3.0;                   // m
    double          arm_length_aim = 1.6;               // m, when aiming
    osg::Vec3d      shoulder {0.0, 0.2, 0.5};           // m, third-person node
    osg::Vec3d      shoulder_aim {0.0, 0.0, 0.6};       // m, node when aiming
    osg::Vec3d      view_arc {0.0, 1.0, 0.0};           // the direction toward which the offset turns on the path to first person

    // Fields of view, degrees (vertical).
    double          fov_third = 60.0;
    double          fov_third_aim = 45.0;
    double          fov_first = 70.0;
    double          fov_first_aim = 40.0;
    double          fov_free = 60.0;
    double          weapon_fov = 55.0;                  // separate weapon FOV

    // Orbit camera around the character (TZ, 5.6). The independent free camera
    // (TZ, 1.1) is a separate mode below; these channels belong to the orbit camera.
    double          free_pitch_limit = 85.0;            // degrees; below 90
    double          free_min_distance = 1.0;            // m
    double          free_max_distance = 8.0;            // m
    double          free_turn_duration = 0.03;          // s/rad
    double          free_zoom_duration = 0.20;          // s/m
    double          free_yaw_stop_duration = 0.03;      // s, duration of the path per 1 rad
    double          free_pitch_stop_duration = 0.03;    // s, duration of the path per 1 rad
    double          free_distance_stop_duration = 0.20; // s, duration of the path per 1 m
    double          free_swing_speed = 9.0;             // m/s, camera speed on the path between third person and the orbit camera

    // Independent free camera (TZ, 1.1, 14.2): separated from the character, moves and
    // turns directly by input - no acceleration, no inertia, no smoothing lag.
    double          free_camera_move_speed = 6.0;           // m/s, linear speed of the WASD/QE movement
    double          free_camera_mouse_sensitivity = 0.0025; // rad per 1 px of the relative mouse movement
    double          free_camera_pitch_limit = 85.0;         // degrees; below 90

    // Following, obstacles, hiding the body.
    double          follow_position_halflife = 0.10;    // s; 0 - no lag
    double          collision_radius = 0.25;            // m
    double          collision_margin = 0.02;            // m
    double          collision_release_halflife = 0.15;  // s; 0 - immediate offset return
    double          hide_body_on_distance = 0.35;       // m
    double          hide_body_off_distance = 0.50;      // m

    // Panel mode.
    double          panel_speed = 4.0;                  // m/s
    double          panel_angular_speed = 90.0;         // degrees/s
    double          panel_min_duration = 0.30;          // s
    double          panel_max_duration = 3.0;           // s
    double          panel_stop_duration = 0.30;         // s, panel channel braking at zero remaining path

    // Time step.
    double          max_dt = 0.1;                       // s

    // Error - which field failed the check. An invalid configuration is rejected as a whole.
    std::expected<void, ConfigError>    validate() const;
};

// From the game, every frame.
struct CameraInput
{
    CameraInput() = default;
    CameraInput(const osg::Matrixd& _pose) : eyes(_pose) {}
    CameraInput(const osg::Matrixd& _pose, CollisionCast&& _cast) : eyes(_pose), cast(std::move(_cast)) {}
    CameraInput(const osg::Matrixf& _pose) : eyes(_pose) {}

    osg::Matrixd    eyes;                   // head pose: translation - eye point, rows 0-2 - forward, up, right
    double          view_target = 1.0;      // 0 - first person, 1 - third person, 2 - orbit camera
    double          aim_target = 0.0;       // from 0 to 1
    double          free_yaw_delta = 0.0;   // orbit camera: per-frame direction increment, rad
    double          free_pitch_delta = 0.0; // orbit camera: per-frame pitch increment, rad
    double          free_distance_delta = 0.0;  // orbit camera: per-frame distance increment, m
    CollisionCast   cast;                   // collision check; empty - no obstacles

    // Independent free camera (TZ, 1.1): the mode flag and the direct input.
    bool            free_camera = false;    // the mode is on; the character camera keeps its own state
    double          move_forward = 0.0;     // W(+1)/S(-1): along the look projected onto the floor
    double          move_right = 0.0;       // D(+1)/A(-1): along the horizontal right axis
    double          move_up = 0.0;          // E(+1)/Q(-1): along the world Y axis
    osg::Vec3d      mouse_delta;            // relative mouse movement per frame, px (x right, y down)

    double          dt = 0.02;              // time step, seconds
};

// Frame result, before effects are applied.
struct CameraOutput
{
    osg::Matrixd    pose;
    double          fovy = 0.0;            // degrees
    double          sensitivity = 1.0;     // mouse sensitivity multiplier
    double          weapon_fov = 0.0;      // degrees, for the separate weapon pass
    bool            hide_body = false;     // hide body parts in this frame
    bool            collision_error = false;  // incorrect CollisionCast result in this frame
    bool            input_error = false;   // incorrect time step in this frame: state was not changed
    bool            moving = false;        // a transition is running: view, aim, free camera channels, or panel pose
};

// Critically damped spring of the led point.
struct SpringState
{
    osg::Vec3d      position;              // led point
    osg::Vec3d      velocity;              // led point velocity
    osg::Vec3d      last_target;           // previous target, for computing target velocity
};

// A trip to the panel-mode pose: seven scalar segments with a common duration.
struct PanelTransitionState
{
    static constexpr std::size_t   channel_count = 7;

    std::array<ScalarTransitionState, channel_count>   channels;   // x, y, z, yaw, pitch, roll, tan(fov/2); angles in rad
    osg::Matrixd    target_pose;
    double          target_fovy = 0.0;    // degrees
    double          segment_duration = 0.0;
    bool            active = false;               // panel mode is on: the camera is driven by the pose transition
    bool            returning_to_character = false;
    std::array<double, channel_count>   previous_targets;   // previous frame target: for the moving-target velocity
    std::array<double, channel_count>   target_velocity;    // per-frame target velocity, in channel units per second
};

// Independent free camera state (TZ, 1.1): the world pose moved and turned directly
// by input. Roll is not stored and is always zero; the FOV is taken on entry and kept
// constant in the mode.
struct FreeCameraState
{
    bool            active = false;    // the mode is on
    osg::Vec3d      position;          // m, world coordinates
    double          yaw = 0.0;         // rad, continuous
    double          pitch = 0.0;       // rad, within +-free_camera_pitch_limit
    double          fovy = 60.0;       // degrees, constant in the free mode
};

// Camera state: a plain data structure, it can be saved and restored as a whole.
struct CameraState
{
    // 2: the independent free camera state was added (TZ, 1.1); snapshots of version 1 are not restored.
    static constexpr std::uint32_t   current_version = 2;

    std::uint32_t       version = current_version;
    ScalarTransitionState view;
    ScalarTransitionState aim;
    ScalarTransitionState free_yaw;       // rad, continuous unwrapped angle
    ScalarTransitionState free_pitch;     // rad
    ScalarTransitionState free_distance;  // m
    double              view_goal = 1.0;  // final view goal: the segment to it runs through stretches passing 1
    SpringState         follow_spring;
    bool                spring_started = false;
    double              collision_limit = std::numeric_limits<double>::infinity();   // offset limit lowered by contact; inf - no obstacle confines the camera
    double              collision_target = std::numeric_limits<double>::infinity(); // the length the limit returns to
    PanelTransitionState panel;
    FreeCameraState     free_camera;    // the independent free camera (TZ, 1.1)
    bool                hide_body = false;
    osg::Vec3d          previous_pose_angles;   // degrees; previous frame look angles for a stable pose_angles()
    osg::Matrixd        last_eyes;              // previous frame head pose
    osg::Matrixd        last_pose;              // previous frame output: panel segment starts are taken from it
    osg::Vec3d          last_angles;            // rad
    double              last_tan_half_fov = 0.0;
    bool                has_last = false;
    osg::Matrixd        earlier_pose;           // output one frame earlier: for velocities when entering the panel
    osg::Vec3d          earlier_angles;
    double              earlier_tan_half_fov = 0.0;
    bool                has_earlier = false;
    double              last_step = 0.0;        // previous frame time step, seconds
};

// Camera movement mechanism (TZ, sections 5-7): first- and third-person views with aiming,
// free camera around the character, panel mode. Knows nothing about raylib or the input method.
class CameraRig
{
public:
    // Create the rig in third person. Otherwise - which setting is wrong.
    static std::expected<CameraRig, ConfigError>  create(const CameraConfig& _config);

    CameraOutput    update(const CameraInput& _input);                         // the time step is applied to current segments, then new targets are accepted
    void            set_panel_target(const osg::Matrixd& _pose, double _fovy); // panel mode: a trip to the pose
    void            follow(double _view, double _aim);                         // request to leave the panel without a jump
    void            teleport(const osg::Matrixd& _eyes);                       // atomic reset of dynamics to the new head pose
    std::expected<void, ConfigError> set_config(const CameraConfig& _config);  // an invalid configuration is not applied
    CameraOutput    state() const;
    CameraState     save() const;
    std::expected<void, RestoreError> restore(const CameraState& _state);      // a snapshot of another version is not applied

private:

    explicit CameraRig(const CameraConfig& _config);

    CameraConfig        config_;
    CameraState         state_;
    CameraOutput        output_;
};

#endif
