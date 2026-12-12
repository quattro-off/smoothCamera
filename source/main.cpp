#include <limits>
#include <random>

#include "raylib.h"

#include "CameraPose.h"
#include "Character.h"
#include "LerpPosition.h"
#include "PosePanel.h"
#include "Scene.h"


namespace
{

constexpr int         window_width = 1280;
constexpr int         window_height = 720;
constexpr const char* window_title = "SmoothCamera";

// Скорость камеры при переезде к новой позе.
constexpr double      move_speed = 4.0;         // м/с
constexpr double      rotate_speed = 1.5707963267949;    // рад/с (90 град/с)

// Начинает переезд камеры: из матрицы _from она последовательно доезжает до цели,
// задаваемой позже в PositionLerpChase::current_position().
void start_move(PositionLerpChase& _chase, const osg::Matrixd& _from)
{
    // Камера всегда доезжает, а не перепрыгивает, если цель дальше 10 м (max_dist по умолчанию).
    _chase.reset_max_dist(std::numeric_limits<double>::infinity());

    _chase.set(_from, move_speed, rotate_speed);

    // set() не задаёт скорость движения: пока она равна нулю, переезд считается завершённым.
    _chase.speed_temp(move_speed);
}

void run()
{
    // Scene владеет ресурсами OpenGL, поэтому живёт, пока открыто окно.
    Scene scene(std::random_device{}());

    PosePanel panel;
    std::mt19937 rng(std::random_device{}());

    // Персонаж стоит в центре пола, лицом вдоль +X.
    Character character;

    // Стартовая поза в разрешённых пределах: максимальная высота 5 м и дальний угол пола.
    // Ось X - вперёд, Z - вправо, поэтому камера смотрит влево назад, к центру пола.
    // С высоты 5 м весь пол в кадр не помещается, взгляд направлен так, чтобы конусы были видны целиком.
    CameraPose pose = make_pose(10.f, 5.f, 10.f, -135.f, -15.f, 0.f);
    panel.set_pose(pose);

    // Поза, к которой камера едет, и плавный переезд из текущей позы в неё.
    CameraPose target = pose;
    PositionLerpChase chase;
    bool moving = false;

    while (!WindowShouldClose())
    {
        BeginDrawing();

        ClearBackground(RAYWHITE);

        // Клавиши WASD двигают персонажа относительно камеры: W и S - от неё и к ней,
        // A и D - влево и вправо. Пройдённый путь зависит от времени кадра, а не от их числа.
        character.update(GetFrameTime()
                       , move_direction(pose.pose
                                      , IsKeyDown(KEY_W), IsKeyDown(KEY_S)
                                      , IsKeyDown(KEY_A), IsKeyDown(KEY_D)));

        BeginMode3D(make_camera(pose));
        scene.draw();
        character.draw();
        EndMode3D();

        switch (panel.draw())
        {
            case PosePanel::Action::apply:
                target = limit_pose(panel.pose());
                panel.set_pose(target);      // поля показывают значения, с которыми камера реально встала
                start_move(chase, pose.pose);
                moving = true;
                break;

            case PosePanel::Action::random:
                panel.set_pose(random_pose(rng));
                target = panel.pose();      // камера едет к тем же значениям, что показаны в полях
                start_move(chase, pose.pose);
                moving = true;
                break;

            case PosePanel::Action::none:
                break;
        }

        if (moving)
        {
            // Положение камеры зависит от времени, а не от числа кадров.
            pose.pose = chase.current_position(target.pose, GetTime());
            moving = !chase.is_catch();
        }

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
