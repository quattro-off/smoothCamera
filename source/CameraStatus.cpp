#include "CameraStatus.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <string>

#include "raylib.h"


namespace
{

constexpr int         text_size = 20;        // как у панели
constexpr int         line_step = text_size + 4;
constexpr int         status_x = 10;
constexpr int         status_margin = 10;    // от нижнего края окна

constexpr Color       text_color {70, 74, 82, 255};

// Значения вида и прицела - как у CameraInput.
constexpr double      first_person = 0.0;
constexpr double      orbit_camera = 2.0;

// Название режима по состоянию рига. Режим панели - не режим камеры (ТЗ, 1.1, 5.10): поездка
// к позе из GUI идёт внутри свободной камеры, а поездка к персонажу - выход из неё.
const char* mode_name(const CameraState& _state)
{
    if (_state.free_camera.active)
        return _state.panel.active ? "free camera, pose ride" : "free camera";

    if (_state.panel.active)
        return _state.panel.returning_to_character ? "returning to the character" : "pose ride";

    if (_state.view_goal == first_person)
        return "first person";

    if (_state.view_goal == orbit_camera)
        return "orbit camera";

    return "third person";
}

}

void draw_camera_status(const CameraState& _state, const CameraOutput& _output)
{
    // Aim - значение канала прицела: 0 без прицела, 1 с прицелом, между ними - переход.
    // Подсказки зависят от режима: в свободной камере другие клавиши.
    const bool free = _state.free_camera.active;

    const std::array<std::string, 4> lines {
        std::format("Camera: {}{}", mode_name(_state), _output.moving ? " (moving)" : ""),
        std::format("Aim: {:.2f}   FOV: {:.1f}   Body: {}", _state.aim.value, _output.fovy,
                    _output.hide_body ? "hidden" : "shown"),
        "1 first person, 2 third person, 3 orbit camera, 4 free camera, hold Shift to aim, T teleport, R rifle",
        free ? "WASD/QE move the camera, hold the right mouse button to look; panel: Apply/Random; 1, 2, 3 return to the character"
             : "Hold the right mouse button to look; wheel: zoom; WASD: walk, Space: run, Ctrl: sprint",
    };

    const int top = GetScreenHeight() - status_margin - int(lines.size()) * line_step + (line_step - text_size);

    // Подложка под строками: тёмный текст читается и на тёмном полу, и на светлом фоне.
    int width = 0;
    for (const std::string& line : lines)
        width = std::max(width, MeasureText(line.c_str(), text_size));

    constexpr int     pad = 6;          // отступ текста от краёв подложки
    const int height = (int(lines.size()) - 1) * line_step + text_size + 2 * pad;
    DrawRectangle(status_x - pad, top - pad, width + 2 * pad, height, Fade(RAYWHITE, 0.8f));

    for (std::size_t i = 0; i < lines.size(); ++i)
        DrawText(lines[i].c_str(), status_x, top + int(i) * line_step, text_size, text_color);
}
