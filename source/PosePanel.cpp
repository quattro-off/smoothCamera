#include "PosePanel.h"
#include "CharacterModule.h"
#include "CameraPose.h"


#include <cmath>
#include <format>
#include <iterator>
#include <numbers>

#include "raygui.h"


namespace
{

constexpr int         text_size = 20;        // стандартный шрифт raylib, увеличенный в два раза

constexpr float       margin = 10.f;         // отступы внутри панели
constexpr float       header_height = 24.f;  // заголовок панели, высота RAYGUI_WINDOWBOX_STATUSBAR_HEIGHT в raygui
constexpr float       label_gap = 4.f;       // между подписью и полем

constexpr float       panel_x = 10.f;
constexpr float       panel_y = 10.f;

constexpr float       field_width = 110.f;
constexpr float       field_height = 30.f;
constexpr float       button_height = 34.f;

constexpr float       content_width = 3.f * field_width + 2.f * margin;
constexpr float       panel_width = content_width + 2.f * margin;

constexpr float       group_top = text_size + margin;    // место под заголовок группы и отступ до подписей
constexpr float       group_height = group_top + text_size + label_gap + field_height + margin;
constexpr float       panel_height = header_height + margin + 2.f * (group_height + margin) + button_height + margin;

constexpr const char* panel_title = "Camera";
constexpr const char* position_title = "Position, m";
constexpr const char* angles_title = "Angles, deg";
constexpr const char* apply_title = "Apply";
constexpr const char* random_title = "Random";

constexpr std::array<const char*, PosePanel::field_count> field_labels {"X", "Y", "Z", "Yaw", "Pitch"};

struct Layout
{
    Rectangle                                       panel;
    Rectangle                                       position_group;
    Rectangle                                       angles_group;
    std::array<Rectangle, PosePanel::field_count>   fields;
    Rectangle                                       apply;
    Rectangle                                       random;
};

Layout make_layout()
{
    const float content_x = panel_x + margin;
    const float button_width = (content_width - margin) / 2.f;           // две кнопки
    const float field_step = field_width + margin;

    Layout layout {};
    layout.panel = {panel_x, panel_y, panel_width, panel_height};

    float y = panel_y + header_height + margin;
    layout.position_group = {content_x, y, content_width, group_height};
    y += group_height + margin;
    layout.angles_group = {content_x, y, content_width, group_height};
    y += group_height + margin;

    layout.apply = {content_x, y, button_width, button_height};
    layout.random = {content_x + button_width + margin, y, button_width, button_height};

    const std::array<Rectangle*, 2> groups {&layout.position_group, &layout.angles_group};
    for (std::size_t i = 0; i < PosePanel::field_count; ++i)
    {
        const Rectangle& group = *groups[i / 3];
        layout.fields[i] = {group.x + float(i % 3) * field_step
                          , group.y + group_height - margin - field_height
                          , field_width
                          , field_height};
    }

    return layout;
}

// Рисует рамку группы и её заголовок на верхней линии. У GuiGroupBox заголовок рисуется
// цветом линии и получается бледным, поэтому заголовок рисуется здесь обычной подписью.
void draw_group(const Rectangle& _bounds, const char* _title)
{
    GuiGroupBox(_bounds, nullptr);

    // GuiGetTextWidth() для стандартного шрифта даёт меньше реальной ширины, поэтому берётся с запасом.
    const Rectangle title {_bounds.x + margin, _bounds.y - text_size * 0.5f, float(GuiGetTextWidth(_title)) * 1.5f, float(text_size)};

    // Подложка цвета панели закрывает линию рамки под заголовком.
    DrawRectangleRec(title, GetColor(GuiGetStyle(DEFAULT, BACKGROUND_COLOR)));
    GuiLabel(title, _title);
}

}


void PosePanel::set_pose(const osg::Matrixd& _pose)
{
    constexpr double deg_in_rad = 180.0 / std::numbers::pi;

    // У камеры два угла: Yaw и Pitch читаются из строки «вперёд» позы (ТЗ, 5.7).
    const osg::Vec3d position = _pose.getTrans();
    const YawPitch look = yawPitchFromLook(_pose, 0.0);

    const std::array<float, field_count> values {float(position[0]), float(position[1]), float(position[2])
                                                , float(look[yaw_index] * deg_in_rad), float(look[pitch_index] * deg_in_rad)};

    for (std::size_t i = 0; i < field_count; ++i)
    {
        // Один знак после запятой: длиннее поля текст всё равно не влезет. Прибавление 0 убирает -0.
        const float shortened = std::round(values[i] * 10.f) / 10.f + 0.f;

        fields[i].value = shortened;
        *std::format_to_n(fields[i].text, std::size(fields[i].text) - 1, "{:.1f}", shortened).out = '\0';
    }

    active_field = -1;
}

osg::Matrixd PosePanel::pose() const
{
    // Крена нет (ТЗ, 1.1, 5.7): поза свободной камеры собирается двухугловым конструктором из Yaw и Pitch.
    constexpr double rad_in_deg = std::numbers::pi / 180.0;

    return cameraPoseFromYawPitch(osg::Vec3d(fields[0].value, fields[1].value, fields[2].value)
                                  , fields[3].value * rad_in_deg, fields[4].value * rad_in_deg);
}

PosePanel::Action PosePanel::draw()
{
    static const Layout layout = make_layout();
    static const bool text_size_set = []
        {
            GuiSetStyle(DEFAULT, TEXT_SIZE, text_size);
            GuiSetStyle(DEFAULT, LINE_COLOR, 0x7A808AFF);
            return true;
        }();

    GuiPanel(layout.panel, panel_title);
    draw_group(layout.position_group, position_title);
    draw_group(layout.angles_group, angles_title);

    for (std::size_t i = 0; i < field_count; ++i)
    {
        const Rectangle field = layout.fields[i];

        GuiLabel({field.x, field.y - text_size - label_gap, field.width, float(text_size)}, field_labels[i]);

        const bool pressed = GuiValueBoxFloat(field, nullptr, fields[i].text, &fields[i].value, active_field == int(i)) != 0;

        // Поле входит в режим ввода по щелчку по нему, а выходит по Enter или по щелчку вне его.
        if (pressed)
            active_field = (active_field == int(i)) ? -1 : int(i);
    }

    if (GuiButton(layout.apply, apply_title))
        return Action::apply;

    if (GuiButton(layout.random, random_title))
        return Action::random;

    return Action::none;
}
