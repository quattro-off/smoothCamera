#include <random>

#include "raylib.h"

#include "CameraPose.h"
#include "CameraRig.h"
#include "CameraStatus.h"
#include "Character.h"
#include "PosePanel.h"
#include "Scene.h"


namespace
{

constexpr int         window_width = 1280;
constexpr int         window_height = 720;
constexpr const char* window_title = "SmoothCamera";

// Значения вида и прицела - как у CameraInput.
constexpr double      first_person = 0.0;
constexpr double      third_person = 1.0;
constexpr double      free_camera = 2.0;
constexpr double      aim_on = 1.0;

// Поворот мышью с нажатой правой кнопкой: радиан на пиксель. С прицелом умножается
// на чувствительность камеры (у неё уже поле зрения).
constexpr double      look_sensitivity = 0.0025;

// Свободная камера: изменение расстояния на щелчок колеса, м (колесо от себя - отъезд).
constexpr double      zoom_step = 0.5;

// Что игрок требует от камеры за кадр.
struct CameraCommand
{
    double          aim = 0.0;               // прицел: 0 или aim_on
    double          yaw_delta = 0.0;         // свободная камера: приращения каналов за кадр
    double          pitch_delta = 0.0;
    double          distance_delta = 0.0;
    bool            follow = false;          // вернуться от позы панели к персонажу
};

// Клавиши и мышь. _view - цель вида: она остаётся, пока игрок не выберет другой вид.
CameraCommand read_command(double& _view)
{
    CameraCommand command;
    command.aim = IsKeyDown(KEY_LEFT_SHIFT) ? aim_on : 0.0;

    // Цифры выбирают вид. Из режима панели это ещё и возврат к персонажу.
    if (IsKeyPressed(KEY_ONE))
    {
        _view = first_person;
        command.follow = true;
    }

    if (IsKeyPressed(KEY_TWO))
    {
        _view = third_person;
        command.follow = true;
    }

    if (IsKeyPressed(KEY_THREE))
    {
        _view = free_camera;
        command.follow = true;
    }

    // Мышь: вправо и вверх - взгляд вправо и вверх. В свободной камере те же приращения
    // поворачивают орбиту, поэтому камера обходит персонажа так же, как в третьем виде.
    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
    {
        const Vector2 move = GetMouseDelta();

        command.yaw_delta = move.x * look_sensitivity;
        command.pitch_delta = -move.y * look_sensitivity;
    }

    command.distance_delta = -GetMouseWheelMove() * zoom_step;
    return command;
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

    // Персонаж стоит в центре пола, лицом вдоль +X.
    Character character;

    // Камера прикреплена к персонажу: решатель состояний с параметрами по умолчанию,
    // старт - третий вид за спиной. Препятствия - пол и конусы сцены.
    std::expected<CameraRig, ConfigError> created = CameraRig::create(CameraConfig{});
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
    panel.set_pose(CameraPose(output.pose));

    double view = third_person;

    while (!WindowShouldClose())
    {
        BeginDrawing();

        ClearBackground(RAYWHITE);

        const double dt = GetFrameTime();

        CameraCommand command = read_command(view);
        turn_by_mouse(character, command, rig.save().view_goal == free_camera, output.sensitivity);

        if (IsKeyPressed(KEY_T))
        {
            // Телепорт в противоположную точку пола: переходы завершаются на месте,
            // камера сразу встаёт относительно новой позы головы.
            character.position = osg::Vec3d(-character.position[0], 0.0, -character.position[2]);
            rig.teleport(character.head());
        }

        // Клавиши WASD двигают персонажа относительно камеры: W и S - от неё и к ней,
        // A и D - влево и вправо. Пройдённый путь зависит от времени кадра, а не от их числа.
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
        input.dt = dt;

        if (command.follow)
            rig.follow(view, command.aim);

        output = rig.update(input);

        BeginMode3D(make_camera(CameraPose(output.pose), output.fovy));
        scene.draw();

        // В первом виде камера в голове: тело скрыто.
        if (!output.hide_body)
            character.draw();

        EndMode3D();

        switch (panel.draw())
        {
            case PosePanel::Action::apply:
            {
                // Поза из полей - цель поездки режима панели. Поля показывают значения,
                // с которыми камера реально поехала.
                const CameraPose target = limit_pose(panel.pose());
                panel.set_pose(target);
                rig.set_panel_target(target.pose, camera_fovy);
                break;
            }

            case PosePanel::Action::random:
                // Поля заполняются случайной позой: камера едет к тем же значениям, что показаны в полях.
                panel.set_pose(random_pose(rng));
                rig.set_panel_target(limit_pose(panel.pose()).pose, camera_fovy);
                break;

            case PosePanel::Action::follow:
                rig.follow(third_person, command.aim);
                break;

            case PosePanel::Action::none:
                break;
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
