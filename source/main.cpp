#include <algorithm>
#include <numbers>
#include <random>

#include "raylib.h"

#include "CameraPose.h"
#include "CameraStatus.h"
#include "CharacterDraw.h"
#include "CharacterModule.h"
#include "PosePanel.h"
#include "Scene.h"
#include "WeaponModelDraw.h"


namespace
{

constexpr int         window_width = 1280;
constexpr int         window_height = 720;
constexpr const char* window_title = "SmoothCamera";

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

// Клавиши и мыши за кадр - в ввод игрока (PlayerInput): решатель камеры и персонаж сами решают,
// что с ним делать.
// _free - свободная камера была включена в прошлом кадре: тогда WASD/QE и мышь двигают камеру,
// а иначе - персонажа и его голову.
PlayerInput read_command(bool _free, const osg::Vec3d& _position)
{
    PlayerInput input;
    input.aim = IsKeyDown(KEY_LEFT_SHIFT);

    // Цифры выбирают вид; четвёрка - свободная камера.
    if (IsKeyPressed(KEY_ONE))
        input.view = ViewMode::first_person;

    if (IsKeyPressed(KEY_TWO))
        input.view = ViewMode::third_person;

    if (IsKeyPressed(KEY_THREE))
        input.view = ViewMode::orbit;

    if (IsKeyPressed(KEY_FOUR))
        input.free_camera = true;

    const Vector2 move = GetMouseDelta();
    const bool rmb = IsMouseButtonDown(MOUSE_BUTTON_RIGHT);

    // Мышь. В свободной камере сырое движение уходит решателю (чувствительность - в его
    // конфигурации), но только при зажатой RMB. В остальных режимах RMB вращает голову
    // персонажа или орбиту.
    if (_free)
    {
        if (rmb)
        {
            input.mouse_dx = move.x;
            input.mouse_dy = move.y;
        }
    }
    else
    {
        if (rmb)
        {
            input.look_dx = move.x;
            input.look_dy = move.y;
        }

        input.wheel = GetMouseWheelMove();
    }

    // WASD. В свободной камере (плюс QE) двигают камеру, иначе - персонажа.
    const bool forward = IsKeyDown(KEY_W);
    const bool back = IsKeyDown(KEY_S);
    const bool left = IsKeyDown(KEY_A);
    const bool right = IsKeyDown(KEY_D);

    if (_free)
    {
        input.move_forward = forward;
        input.move_back = back;
        input.move_left = left;
        input.move_right = right;
        input.move_up = double(int(IsKeyDown(KEY_E)) - int(IsKeyDown(KEY_Q)));
        return input;
    }

    // Походка: с Space - бег, с левого Ctrl - спринт (если нажаты обе, спринт). Скорость при
    // этом меняется плавно - в Character::locomotion.
    if (IsKeyDown(KEY_LEFT_CONTROL))
        input.gait = Gait::sprint;
    else if (IsKeyDown(KEY_SPACE))
        input.gait = Gait::run;

    // Положения: C - пригнуться, X - лечь (удержание); отпущено - стоять. Переход гасит
    // скорость до нуля за время из LocomotionConfig, затем возвращает её к походке положения.
    input.action = IsKeyDown(KEY_C) ? EUnitMovementStatus:: move_crouch : IsKeyDown(KEY_X) ? EUnitMovementStatus::move_prone : EUnitMovementStatus::move_stand;

    // Телепорт в противоположную точку пола (клавиша T): персонаж сразу встаёт туда.
    if (IsKeyPressed(KEY_T))
        input.teleport_to = osg::Vec3d(-_position[0], _position[1], -_position[2]);

    // Ружьё - за спиной или у плеча, по клавише R.
    input.toggle_rifle = IsKeyPressed(KEY_R);

    input.move_forward = forward;
    input.move_back = back;
    input.move_left = left;
    input.move_right = right;

    return input;
}

void run()
{
    // Scene владеет ресурсами OpenGL, поэтому живёт, пока открыто окно.
    Scene scene(std::random_device{}());

    PosePanel panel;
    std::mt19937 rng(std::random_device{}());

    // Игрок: персонаж с ружьём и прикреплённая к нему камера (модуль character). Решатель состояний
    // с параметрами по умолчанию, старт - третий вид за спиной. Препятствия - пол и боксы сцены.
    // В прицеле первого вида ружьё остаётся на месте, а камера уходит от глаз к его прицелу (ТЗ, Ф-5).
    PlayerConfig config;
    config.floor_height = scene.floor_height();
    std::expected<Player, ConfigError> created = Player::create(config);
    if (!created)
    {
        TraceLog(LOG_ERROR, "Camera configuration rejected: %s %s", created.error().field, created.error().reason);
        return;
    }

    Player& player = *created;

    // Персонаж стоит в центре пола, лицом вдоль +X; пол - на случайной высоте сцены (ТЗ, 1.2),
    // и персонаж с него не сходит.
    player.character().floor_half_size = Scene::floor_size * 0.5;

    const Character& character = player.character();

    const auto cast = [&scene](const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius)
        { return scene.cast(_from, _to, _radius); };

    // Выход первого кадра получен при создании игрока: персонаж ходит относительно камеры.
    // Поля панели показывают позу, где камера стоит: Apply без правки полей ничего не меняет.
    PlayerOutput output = player.output();
    panel.set_pose(output.pose);

    bool was_free = false;

    while (!WindowShouldClose())
    {
        BeginDrawing();

        ClearBackground(RAYWHITE);

        const double dt = GetFrameTime();

        PlayerInput input = read_command(was_free, character.position);
        input.dt = dt;
        input.cast = cast;

        // Отладочный вывод Locomotion: вход кадра - направление относительно камеры и походка;
        // позиция до кадра - чтобы измерить перемещение после него.
        const osg::Vec3d direction = move_direction(output.pose, input.move_forward
                                                  , input.move_back, input.move_left, input.move_right);
        const osg::Vec3d before = character.position;

        // При входе в свободную камеру поля панели показывают текущую позу камеры.
        if (player.free_camera() && !was_free)
            panel.set_pose(output.pose);

        // Кадр игрока: вид, свободная камера, голова, ружьё, ходьба и шаг решателя камеры.
        output = player.update(input);
        was_free = player.free_camera();

        const osg::Vec3d moved = character.position - before;

        BeginMode3D(make_camera(output.pose, output.fovy));
        scene.draw();

        // В первом виде камера в голове: тело скрыто.
        if (!output.hide_body)
            draw_character(character);

        EndMode3D();

        // Оружие от первого лица (ТЗ, Ф-5, Р-11) - отдельным проходом, пока тело скрыто и ружьё
        // у плеча; за спиной его не видно. Ружьё закреплено за персонажем: в прицеле камера сама пришла к его прицелу.
        if (output.hide_body && character.rifle == RifleMode::at_shoulder)
            draw_weapon(player.weapon(), output.weapon_fov, output.pose, character.head());

        // Панель управления - только в режиме свободной камеры (ТЗ, 1.1). Поза из полей -
        // цель поездки внутри свободной камеры: наклон в пределах наклона камеры, положение
        // в пределах сцены. Поля показывают значения, с которыми камера реально поедет.
        if (was_free)
        {
            switch (panel.draw())
            {
            case PosePanel::Action::apply:
            {
                const auto target_pose = clamp_free_pose(limit_pose(panel.pose(), scene.floor_height())
                                                        , config.camera.free_camera_pitch_limit);
                panel.set_pose(target_pose);
                player.rig().set_panel_target(target_pose);
                break;
            }

            case PosePanel::Action::random:
            {
                const auto target_pose = clamp_free_pose(limit_pose(random_pose(rng, scene.floor_height()), scene.floor_height())
                                                        , config.camera.free_camera_pitch_limit);
                panel.set_pose(target_pose);
                player.rig().set_panel_target(target_pose);
                break;
            }

            case PosePanel::Action::none:
                break;
            }
        }

        draw_camera_status(player.rig().save(), output);
        draw_locomotion_debug(character, direction, input.gait, input.action, moved);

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
