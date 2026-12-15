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

// Проверка препятствий: сфера радиуса _radius идёт от точки _from к точке _to.
// Возвращает пройденный путь до контакта; если препятствий нет - расстояние до _to.
// Результат обязан быть конечным и принадлежать [0, length(_to - _from)]; иное значение -
// ошибка (5.8): камера остаётся в точке глаз, в выходе кадра поднимается collision_error.
using CollisionCast = std::function<double(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius)>;

// Какая настройка неверна.
struct ConfigError
{
    const char*     field;              // имя параметра
    const char*     reason;             // что не так
};

// Снимок другой версии не восстанавливается.
enum class RestoreError
{
    version
};

// Все параметры механизма (ТЗ, раздел 8). Значения по умолчанию - отправные точки для настройки.
struct CameraConfig
{
    // Времена переходов, с.
    double          view_duration = 0.30;               // первый вид <-> третий вид; наименьшая длительность пути в свободную камеру и обратно
    double          view_stop_duration = 0.30;          // торможение view, если новая цель совпала с текущим значением при ненулевой скорости
    double          aim_in_duration = 0.18;             // вход в прицел
    double          aim_out_duration = 0.22;            // выход из прицела
    double          aim_stop_duration = 0.22;           // торможение aim при нулевом остаточном пути

    // Третий вид: узел и вынос. Система персонажа: X - вперёд, Y - вверх, Z - вправо.
    double          arm_length = 3.0;                   // м
    double          arm_length_aim = 1.6;               // м, при прицеливании
    osg::Vec3d      shoulder {0.0, 0.2, 0.5};           // м, узел третьего вида
    osg::Vec3d      shoulder_aim {0.0, 0.0, 0.6};       // м, узел при прицеливании
    osg::Vec3d      view_arc {0.0, 1.0, 0.0};           // направление, к которому вынос поворачивается на пути в первый вид

    // Поля зрения, град (вертикальные).
    double          fov_third = 60.0;
    double          fov_third_aim = 45.0;
    double          fov_first = 70.0;
    double          fov_first_aim = 40.0;
    double          fov_free = 60.0;
    double          weapon_fov = 55.0;                  // отдельное FOV оружия

    // Свободная камера вокруг персонажа.
    double          free_pitch_limit = 85.0;            // град; меньше 90
    double          free_min_distance = 1.0;            // м
    double          free_max_distance = 8.0;            // м
    double          free_turn_duration = 0.03;          // с/рад
    double          free_zoom_duration = 0.20;          // с/м
    double          free_yaw_stop_duration = 0.03;      // с, длительность пути в 1 рад
    double          free_pitch_stop_duration = 0.03;    // с, длительность пути в 1 рад
    double          free_distance_stop_duration = 0.20; // с, длительность пути в 1 м
    double          free_swing_speed = 9.0;             // м/с, скорость камеры на пути между третьим видом и свободной камерой

    // Слежение, препятствия, скрытие тела.
    double          follow_position_halflife = 0.10;    // с; 0 - без запаздывания
    double          collision_radius = 0.25;            // м
    double          collision_margin = 0.02;            // м
    double          collision_release_halflife = 0.15;  // с; 0 - мгновенный возврат выноса
    double          hide_body_on_distance = 0.35;       // м
    double          hide_body_off_distance = 0.50;      // м

    // Режим панели.
    double          panel_speed = 4.0;                  // м/с
    double          panel_angular_speed = 90.0;         // град/с
    double          panel_min_duration = 0.30;          // с
    double          panel_max_duration = 3.0;           // с
    double          panel_stop_duration = 0.30;         // с, торможение канала панели при нулевом остаточном пути

    // Шаг времени.
    double          max_dt = 0.1;                       // с

    // Ошибка - какое поле не прошло проверку. Невалидная конфигурация отвергается целиком.
    std::expected<void, ConfigError>    validate() const;
};

// От игры, каждый кадр.
struct CameraInput
{
    CameraInput() = default;
    CameraInput(const osg::Matrixd& _pose) : eyes(_pose) {}
    CameraInput(const osg::Matrixd& _pose, CollisionCast&& _cast) : eyes(_pose), cast(std::move(_cast)) {}
    CameraInput(const osg::Matrixf& _pose) : eyes(_pose) {}

    osg::Matrixd    eyes;                   // поза головы: перенос - точка глаз, строки 0-2 - вперёд, вверх, вправо
    double          view_target = 1.0;      // 0 - первый вид, 1 - третий вид, 2 - свободная камера
    double          aim_target = 0.0;       // от 0 до 1
    double          free_yaw_delta = 0.0;   // свободная камера: приращение направления за кадр, рад
    double          free_pitch_delta = 0.0; // свободная камера: приращение наклона за кадр, рад
    double          free_distance_delta = 0.0;  // свободная камера: приращение расстояния за кадр, м
    CollisionCast   cast;                   // проверка препятствий; пустая - препятствий нет
    double          dt = 0.02;              // шаг времени, с
};

// Результат кадра, до наложения эффектов.
struct CameraOutput
{
    osg::Matrixd    pose;
    double          fovy = 0.0;            // градусы
    double          sensitivity = 1.0;     // множитель для мыши
    double          weapon_fov = 0.0;      // градусы, для отдельного прохода оружия
    bool            hide_body = false;     // скрыть части тела в кадре
    bool            collision_error = false;  // некорректный результат CollisionCast в этом кадре
    bool            input_error = false;   // некорректный шаг времени в этом кадре: состояние не менялось
    bool            moving = false;        // идёт переход: view, aim, каналы свободной камеры или поза панели
};

// Критически демпфированная пружина ведомой точки.
struct SpringState
{
    osg::Vec3d      position;              // ведомая точка
    osg::Vec3d      velocity;              // скорость ведомой точки
    osg::Vec3d      last_target;           // предыдущая цель для вычисления скорости цели
};

// Поездка в позу режима панели: семь скалярных отрезков с общей длительностью.
struct PanelTransitionState
{
    static constexpr std::size_t   channel_count = 7;

    std::array<ScalarTransitionState, channel_count>   channels;   // x, y, z, yaw, pitch, roll, tan(fov/2); углы в рад
    osg::Matrixd    target_pose;
    double          target_fovy = 0.0;    // градусы
    double          segment_duration = 0.0;
    bool            active = false;               // режим панели включён: камеру ведёт переход позы
    bool            returning_to_character = false;
    std::array<double, channel_count>   previous_targets;   // цель предыдущего кадра: для скорости движущейся цели
    std::array<double, channel_count>   target_velocity;    // скорость цели за кадр, в единицах канала в секунду
};

// Состояние камеры: обычная структура данных, её можно сохранить и восстановить целиком.
struct CameraState
{
    static constexpr std::uint32_t   current_version = 1;

    std::uint32_t       version = current_version;
    ScalarTransitionState view;
    ScalarTransitionState aim;
    ScalarTransitionState free_yaw;       // рад, непрерывный развёрнутый угол
    ScalarTransitionState free_pitch;     // рад
    ScalarTransitionState free_distance;  // м
    double              view_goal = 1.0;  // конечная цель view: отрезок к ней идёт по участкам через 1
    SpringState         follow_spring;
    bool                spring_started = false;
    double              collision_limit = std::numeric_limits<double>::infinity();   // предел выноса, заниженный контактом; inf - препятствие камеру не сковывает
    double              collision_target = std::numeric_limits<double>::infinity(); // длина, к которой предел возвращается
    PanelTransitionState panel;
    bool                hide_body = false;
    osg::Vec3d          previous_pose_angles;   // град; углы взгляда предыдущего кадра для устойчивого pose_angles()
    osg::Matrixd        last_eyes;              // поза головы предыдущего кадра
    osg::Matrixd        last_pose;              // выход предыдущего кадра: из него берутся начала отрезков панели
    osg::Vec3d          last_angles;            // рад
    double              last_tan_half_fov = 0.0;
    bool                has_last = false;
    osg::Matrixd        earlier_pose;           // выход кадром раньше: для скоростей при входе в панель
    osg::Vec3d          earlier_angles;
    double              earlier_tan_half_fov = 0.0;
    bool                has_earlier = false;
    double              last_step = 0.0;        // шаг времени предыдущего кадра, с
};

// Механизм перемещения камеры (ТЗ, разделы 5-7): виды от первого и третьего лица с прицеливанием,
// свободная камера вокруг персонажа, режим панели. Не знает о raylib и о способе ввода.
class CameraRig
{
public:
    // Создать риг в третьем виде. Иначе - какая настройка неверна.
    static std::expected<CameraRig, ConfigError>  create(const CameraConfig& _config);

    CameraOutput    update(const CameraInput& _input);                         // шаг времени применяется к текущим отрезкам, затем принимаются новые цели
    void            set_panel_target(const osg::Matrixd& _pose, double _fovy); // режим панели: поездка в позу
    void            follow(double _view, double _aim);                         // запрос выхода из панели без скачка
    void            teleport(const osg::Matrixd& _eyes);                       // атомарный сброс динамики к новой позе головы
    std::expected<void, ConfigError> set_config(const CameraConfig& _config);  // неверная конфигурация не применяется
    CameraOutput    state() const;
    CameraState     save() const;
    std::expected<void, RestoreError> restore(const CameraState& _state);      // снимок другой версии не применяется

private:

    explicit CameraRig(const CameraConfig& _config);

    CameraConfig        config_;
    CameraState         state_;
    CameraOutput        output_;
};

#endif
