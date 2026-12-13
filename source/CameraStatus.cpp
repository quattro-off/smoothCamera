#include "CameraStatus.h"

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
constexpr double      free_camera = 2.0;

// Название режима по состоянию рига.
const char* mode_name(const CameraState& _state)
{
    if (_state.panel.active)
        return _state.panel.returning_to_character ? "panel, returning to the character" : "panel, pose ride";

    if (_state.view_goal == first_person)
        return "first person";

    if (_state.view_goal == free_camera)
        return "free camera";

    return "third person";
}

}

void draw_camera_status(const CameraState& _state, const CameraOutput& _output)
{
    // Aim - значение канала прицела: 0 без прицела, 1 с прицелом, между ними - переход.
    const std::array<std::string, 4> lines {
        std::format("Camera: {}{}", mode_name(_state), _output.moving ? " (moving)" : ""),
        std::format("Aim: {:.2f}   FOV: {:.1f}   Body: {}", _state.aim.value, _output.fovy,
                    _output.hide_body ? "hidden" : "shown"),
        "1 first person, 2 third person, 3 free camera, hold Shift to aim, T teleport",
        "Hold the right mouse button to look; wheel: zoom; WASD: walk",
    };

    const int top = GetScreenHeight() - status_margin - int(lines.size()) * line_step + (line_step - text_size);
    for (std::size_t i = 0; i < lines.size(); ++i)
        DrawText(lines[i].c_str(), status_x, top + int(i) * line_step, text_size, text_color);
}
