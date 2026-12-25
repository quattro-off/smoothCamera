#include <algorithm>
#include <numbers>
#include <random>

#include "raylib.h"

#include "CameraPose.h"
#include "CameraRig.h"
#include "CameraStatus.h"
#include "Character.h"
#include "PosePanel.h"
#include "Scene.h"
#include "WeaponModel.h"


namespace
{

constexpr int         window_width = 1280;
constexpr int         window_height = 720;
constexpr const char* window_title = "SmoothCamera";

// Значения вида и прицела - как у CameraInput.
constexpr double      first_person = 0.0;
constexpr double      third_person = 1.0;
constexpr double      orbit_camera = 2.0;
constexpr double      aim_on = 1.0;

// Поворот мышью с нажатой правой кнопкой: радиан на пиксель. С прицелом умножается
// на чувствительность камеры (у неё уже поле зрения).
constexpr double      look_sensitivity = 0.0025;

// Орбитальная камера: изменение расстояния на щелчок колеса, м (колесо от себя - камера ближе).
constexpr double      zoom_step = 0.5;

// Что игрок требует от камеры за кадр.
struct CameraCommand
{
    double          aim = 0.0;               // прицел: 0 или aim_on
    double          yaw_delta = 0.0;         // орбитальная камера: приращения каналов за кадр, рад
    double          pitch_delta = 0.0;
    double          distance_delta = 0.0;    // орбитальная камера: колесо за кадр, м
    osg::Vec3d      mouse_delta;             // свободная камера: сырое движение мыши за кадр, px
    double          move_forward = 0.0;      // свободная камера: W(+1)/S(-1)
    double          move_right = 0.0;        // свободная камера: D(+1)/A(-1)
    double          move_up = 0.0;           // свободная камера: E(+1)/Q(-1)
};

// Клавиши и мышь. _view - цель вида: она остаётся, пока игрок не выберет другой вид.
// _free - режим независимой свободной камеры (клавиша 4): персонаж заморожен,
// WASD/QE двигают камеру, мышь при зажатой RMB вращает её.
CameraCommand read_command(double& _view, bool& _free)
{
    CameraCommand command;
    command.aim = IsKeyDown(KEY_LEFT_SHIFT) ? aim_on : 0.0;

    // Цифры выбирают вид; четвёрка - свободная камера.
    if (IsKeyPressed(KEY_ONE))
    {
        _view = first_person;
        _free = false;
    }

    if (IsKeyPressed(KEY_TWO))
    {
        _view = third_person;
        _free = false;
    }

    if (IsKeyPressed(KEY_THREE))
    {
        _view = orbit_camera;
        _free = false;
    }

    if (IsKeyPressed(KEY_FOUR))
        _free = true;

    const Vector2 move = GetMouseDelta();
    const bool rmb = IsMouseButtonDown(MOUSE_BUTTON_RIGHT);

    // Мышь. В свободной камере сырое движение уходит решателю (чувствительность - в его
    // конфигурации), но только при зажатой RMB. В остальных режимах RMB вращает голову
    // персонажа или орбиту.
    if (_free)
    {
        if (rmb)
            command.mouse_delta = osg::Vec3d(move.x, move.y, 0.0);
    }
    else
    {
        if (rmb)
        {
            command.yaw_delta = move.x * look_sensitivity;
            command.pitch_delta = -move.y * look_sensitivity;
        }

        command.distance_delta = -GetMouseWheelMove() * zoom_step;
    }

    // WASD/QE - движение камеры в свободной камере.
    if (_free)
    {
        command.move_forward = double(int(IsKeyDown(KEY_W)) - int(IsKeyDown(KEY_S)));
        command.move_right = double(int(IsKeyDown(KEY_D)) - int(IsKeyDown(KEY_A)));
        command.move_up = double(int(IsKeyDown(KEY_E)) - int(IsKeyDown(KEY_Q)));
    }

    return command;
}

// Поза свободной камеры в пределах: наклон - в пределах наклона камеры (ТЗ, 1.1). У камеры только
// два угла: из позы берутся Yaw и Pitch, крена нет; поза собирается двухугловым конструктором.
// Положение ограничивает limit_pose пределами сцены.
osg::Matrixd clamp_free_pose(const osg::Matrixd& _pose, double _pitch_limit_deg)
{
    constexpr double rad_in_deg = std::numbers::pi / 180.0;

    const osg::Vec3d position = _pose.getTrans();
    const YawPitch look = yawPitchFromLook(_pose, 0.0);

    const double limit = _pitch_limit_deg * rad_in_deg;
    return cameraPoseFromYawPitch(position, look[yaw_index], std::clamp(look[pitch_index], -limit, limit));
}

// Мышь поворачивает голову персонажа, а на орбите свободной камеры - саму орбиту.
// _sensitivity - множитель из предыдущего кадра (CameraOutput::sensitivity).
void turn_by_mouse(Character& _character, CameraCommand& _command, bool _orbit, double _sensitivity)
{
    const double yaw = _command.yaw_delta * _sensitivity;
    const double pitch = _command.pitch_delta * _sensitivity;

    if (_orbit)
    {
        _command.yaw_delta = yaw;
        _command.pitch_delta = pitch;
    }
    else
    {
        _command.yaw_delta = 0.0;
        _command.pitch_delta = 0.0;
        _character.turn_head(yaw, pitch);
    }
}

void run()
{
    // Scene владеет ресурсами OpenGL, поэтому живёт, пока открыто окно.
    Scene scene(std::random_device{}());

    PosePanel panel;
    std::mt19937 rng(std::random_device{}());

    // Персонаж стоит в центре пола, лицом вдоль +X; пол - на случайной высоте сцены (ТЗ, 1.2).
    Character character;
    character.floor_height = scene.floor_height();
    character.position = osg::Vec3d(0.0, character.floor_height, 0.0);

    // Оружие от первого лица: ружьё и правая рука в осях взгляда персонажа, рисуются отдельным проходом,
    // пока тело скрыто.
    const WeaponModel weapon;

    // Камера прикреплена к персонажу: решатель состояний с параметрами по умолчанию,
    // старт - третий вид за спиной. Препятствия - пол и боксы сцены.
    // В прицеле первого вида ружьё остаётся на месте, а камера уходит от глаз к его прицелу (ТЗ, Ф-5).
    CameraConfig config;
    config.eye_offset_aim = weapon.sight_offset();
    std::expected<CameraRig, ConfigError> created = CameraRig::create(config);
    if (!created)
    {
        TraceLog(LOG_ERROR, "Camera configuration rejected: %s %s", created.error().field, created.error().reason);
        return;
    }

    CameraRig& rig = *created;
    const auto cast = [&scene](const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius)
        { return scene.cast(_from, _to, _radius); };

    // Выход первого кадра нужен до цикла: персонаж ходит относительно камеры.
    CameraInput input;
    input.eyes = character.head();
    input.cast = cast;
    CameraOutput output = rig.update(input);

    // Поля панели показывают позу, где камера стоит: Apply без правки полей ничего не меняет.
    panel.set_pose(output.pose);

    double view = third_person;
    bool free_mode = false;

    while (!WindowShouldClose())
    {
        BeginDrawing();

        ClearBackground(RAYWHITE);

        const double dt = GetFrameTime();

        const bool was_free = free_mode;
        CameraCommand command = read_command(view, free_mode);

        // При входе в свободную камеру поля панели показывают текущую позу камеры.
        if (free_mode && !was_free)
            panel.set_pose(output.pose);

        // Выход из свободной камеры (ТЗ, 5.10): камера возвращается к позе и полю зрения связанного
        // режима поездкой, без скачка. С этого момента свободная камера закрыта для ввода: WASD и мышь
        // её больше не двигают.
        if (was_free && !free_mode)
            rig.follow(view, command.aim);

        // Мышь поворачивает голову персонажа, а на орбите - саму орбиту. В свободной
        // камере мышью управляет решатель свободной камеры.
        if (!free_mode)
            turn_by_mouse(character, command, rig.save().view_goal == orbit_camera, output.sensitivity);

        // Телепорт в противоположную точку пола: переходы завершаются на месте,
        // камера сразу встаёт относительно новой позы головы. В свободной камере персонаж
        // неподвижен (ТЗ, 1.1) - клавиша не действует.
        if (!free_mode && IsKeyPressed(KEY_T))
        {
            character.position = osg::Vec3d(-character.position[0], character.floor_height, -character.position[2]);
            rig.teleport(character.head());
        }

        // Ружьё - за спиной или у плеча, по клавише R; переносится сразу, без анимации. В свободной
        // камере персонаж неподвижен (ТЗ, 1.1) - клавиша не действует.
        if (!free_mode && IsKeyPressed(KEY_R))
            character.toggle_rifle();

        // В свободной камере персонаж полностью неподвижен (ТЗ, 1.1): WASD двигает камеру.
        // Иначе WASD двигает персонажа относительно камеры: W и S - от неё и к ней,
        // A и D - влево и вправо. Пройдённый путь зависит от времени кадра, а не от их числа.
        if (!free_mode)
            character.update(dt
                           , move_direction(output.pose
                                          , IsKeyDown(KEY_W), IsKeyDown(KEY_S)
                                          , IsKeyDown(KEY_A), IsKeyDown(KEY_D)));

        // Шаг решателя: голова персонажа после его движения, цели - из ввода.
        input.eyes = character.head();
        input.view_target = view;
        input.aim_target = command.aim;
        input.free_yaw_delta = command.yaw_delta;
        input.free_pitch_delta = command.pitch_delta;
        input.free_distance_delta = command.distance_delta;
        input.free_camera = free_mode;
        input.move_forward = command.move_forward;
        input.move_right = command.move_right;
        input.move_up = command.move_up;
        input.mouse_delta = command.mouse_delta;
        input.dt = dt;

        output = rig.update(input);

        BeginMode3D(make_camera(output.pose, output.fovy));
        scene.draw();

        // В первом виде камера в голове: тело скрыто.
        if (!output.hide_body)
            character.draw();

        EndMode3D();

        // Оружие от первого лица (ТЗ, Ф-5, Р-11) - отдельным проходом, пока тело скрыто и ружьё
        // у плеча; за спиной его не видно. Ружьё закреплено за персонажем: в прицеле камера сама пришла к его прицелу.
        if (output.hide_body && character.rifle == RifleMode::at_shoulder)
            weapon.draw(output.weapon_fov, output.pose, input.eyes);

        // Панель управления - только в режиме свободной камеры (ТЗ, 1.1). Поза из полей -
        // цель поездки внутри свободной камеры: наклон в пределах наклона камеры, положение
        // в пределах сцены. Поля показывают значения, с которыми камера реально поедет.
        if (free_mode)
        {
            switch (panel.draw())
            {
            case PosePanel::Action::apply:
            {
                const auto target_pose = clamp_free_pose(limit_pose(panel.pose(), scene.floor_height())
                                                        , config.free_camera_pitch_limit);
                panel.set_pose(target_pose);
                rig.set_panel_target(target_pose);
                break;
            }

            case PosePanel::Action::random:
            {
                const auto target_pose = clamp_free_pose(limit_pose(random_pose(rng, scene.floor_height()), scene.floor_height())
                                                        , config.free_camera_pitch_limit);
                panel.set_pose(target_pose);
                rig.set_panel_target(target_pose);
                break;
            }

            case PosePanel::Action::none:
                break;
            }
        }

        draw_camera_status(rig.save(), output);

        EndDrawing();
    }

}

}


int main()
{
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(window_width, window_height, window_title);
    SetTargetFPS(60);

    run();

    CloseWindow();

    return 0;

}
