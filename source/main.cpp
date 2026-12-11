#include <random>

#include "raylib.h"

#include "CameraPose.h"
#include "PosePanel.h"
#include "Scene.h"


namespace
{

constexpr int         window_width = 1280;
constexpr int         window_height = 720;
constexpr const char* window_title = "SmoothCamera";

void run()
{
    // Scene владеет ресурсами OpenGL, поэтому живёт, пока открыто окно.
    Scene scene(std::random_device{}());

    PosePanel panel;
    std::mt19937 rng(std::random_device{}());

    // Стартовая поза в разрешённых пределах: максимальная высота 5 м и дальний угол пола.
    // Ось X - вперёд, Z - вправо, поэтому камера смотрит влево назад, к центру пола.
    // С высоты 5 м весь пол в кадр не помещается, взгляд направлен так, чтобы конусы были видны целиком.
    CameraPose pose = make_pose(10.f, 5.f, 10.f, -135.f, -15.f, 0.f);
    panel.set_pose(pose);

    while (!WindowShouldClose())
    {
        BeginDrawing();

        ClearBackground(RAYWHITE);

        BeginMode3D(make_camera(pose));
        scene.draw();
        EndMode3D();

        switch (panel.draw())
        {
            case PosePanel::Action::apply:
                pose = limit_pose(panel.pose());
                panel.set_pose(pose);      // поля показывают значения, с которыми камера реально встала
                break;

            case PosePanel::Action::random:
                panel.set_pose(random_pose(rng));
                pose = panel.pose();      // камера получает те же значения, что показаны в полях
                break;

            case PosePanel::Action::none:
                break;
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
