// Независимая свободная камера (ТЗ, 1.1, 14.1): режим, отделённый от персонажа.
// Движение WASD/QE линейное и нормализованное, мышь вращает Yaw/Pitch в пределах,
// Roll всегда ноль, FOV постоянен. Критерии приёмки 14.1, пункты 1-12.

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>

namespace
{

// Значения по умолчанию параметров CameraConfig - отправные точки настройки (ТЗ, раздел 8).
// CameraConfig{} не выражение constant expression (содержит osg::Vec3d), поэтому значения
// зафиксированы здесь; сверка с конфигурацией - в тесте NewParametersAreValidated.
constexpr double    kSpeed = 6.0;                                   // м/с
constexpr double    kSensitivity = 0.0025;                          // рад/px
constexpr double    kPitchLimitDeg = 85.0;                          // град
constexpr double    kDt = 1.0 / 60.0;

// Голова с взглядом yaw _yaw_deg и наклоном _pitch_deg, глаза на высоте 1.6 м.
inline osg::Matrixd look_head(double _yaw_deg, double _pitch_deg)
{
    return test::makePose(0.0, 1.6, 0.0, _yaw_deg, _pitch_deg, 0.0);
}

// Кадр свободной камеры: режим включён, прямой ввод нулевой. Цель вида - как у
// садящегося стенда: связанный режим рига продолжается фоном, без лишних переходов.
inline CameraInput free_input(const osg::Matrixd& _eyes, double _dt = kDt, double _view = 1.0)
{
    CameraInput input;
    input.eyes = _eyes;
    input.dt = _dt;
    input.view_target = _view;
    input.free_camera = true;
    return input;
}

// Стенд, вошедший в свободную камеру: сначала садит камеру персонажа на голову,
// затем включает режим свободной камеры. entry_pose - фактическая поза на момент входа.
struct FreeStand
{
    test::Stand  stand;
    osg::Matrixd entry_pose;

    explicit FreeStand(const osg::Matrixd& _eyes, double _view = 1.0)
    {
        const test::Run settled = stand.settle(_eyes, kDt, _view);
        entry_pose = settled.last.output.pose;
        stand.step(free_input(_eyes, kDt, _view));    // кадр входа: поза берётся из предыдущего вывода
    }
};

}  // namespace

// Пункт 2 (открепление): перемещение и поворот персонажа не влияют на камеру.
// Пункт 1 (неподвижность персонажа) - логирика приложения, проверяется визуальным прогоном.
TEST(FreeCameraMode, DetachesFromCharacter)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes);

    for (int frame = 0; frame < 120; ++frame)
    {
        // Персонаж «ходит» и «поворачивает голову»: глаза меняются каждый кадр.
        const osg::Matrixd moved = test::makePose(double(frame) * 0.1, 1.6, double(frame % 5) * 0.2
                                          , 20.0 + double(frame) * 3.0, -10.0, 0.0);

        const test::Step step = free.stand.step(free_input(moved));
        EXPECT_LE(test::matrixDifference(step.output.pose, free.entry_pose), 1e-12) << "frame " << frame;
    }
}

// Пункт 3: WASD горизонтально - вдоль проекции взгляда на пол и её правой стороны;
// наклон не добавляет вертикальную составляющую и не влияет на направление.
TEST(FreeCameraMode, MovesAlongHorizontalLook)
{
    const double yaw = 30.0;

    for (const double pitch : {-20.0, 0.0, 20.0})
    {
        SCOPED_TRACE(std::format("pitch {} deg", pitch));

        // W - вперёд: вдоль проекции взгляда на пол (cos(yaw), 0, sin(yaw)).
        FreeStand forward(look_head(yaw, pitch), 0.0);
        const osg::Vec3d before = forward.stand.rig().state().pose.getTrans();

        CameraInput move = free_input(look_head(yaw, pitch));
        move.move_forward = 1.0;
        const osg::Vec3d after = forward.stand.step(move).output.pose.getTrans();
        const osg::Vec3d delta = after - before;

        EXPECT_NEAR(delta[1], 0.0, 1e-12);
        EXPECT_NEAR(delta[0], std::cos(yaw * test::kDeg) * kSpeed * kDt, 1e-12);
        EXPECT_NEAR(delta[2], std::sin(yaw * test::kDeg) * kSpeed * kDt, 1e-12);

        // D - вправо: вдоль горизонтальной правой оси (-sin(yaw), 0, cos(yaw)).
        FreeStand rightward(look_head(yaw, pitch), 0.0);
        const osg::Vec3d before_right = rightward.stand.rig().state().pose.getTrans();

        CameraInput move_right = free_input(look_head(yaw, pitch));
        move_right.move_right = 1.0;
        const osg::Vec3d after_right = rightward.stand.step(move_right).output.pose.getTrans();
        const osg::Vec3d delta_right = after_right - before_right;

        EXPECT_NEAR(delta_right[1], 0.0, 1e-12);
        EXPECT_NEAR(delta_right[0], -std::sin(yaw * test::kDeg) * kSpeed * kDt, 1e-12);
        EXPECT_NEAR(delta_right[2], std::cos(yaw * test::kDeg) * kSpeed * kDt, 1e-12);
    }
}

// Пункт 4: E/Q двигают только по мировой оси Y, независимо от Yaw/Pitch.
TEST(FreeCameraMode, MovesVerticallyAlongWorldY)
{
    const osg::Matrixd eyes = look_head(45.0, 15.0);

    // E - вверх.
    FreeStand rise(eyes, 0.0);
    const osg::Vec3d before = rise.stand.rig().state().pose.getTrans();

    CameraInput up = free_input(eyes);
    up.move_up = 1.0;
    const osg::Vec3d after = rise.stand.step(up).output.pose.getTrans();

    EXPECT_NEAR(after[0], before[0], 1e-12);
    EXPECT_NEAR(after[2], before[2], 1e-12);
    EXPECT_NEAR(after[1] - before[1], kSpeed * kDt, 1e-12);

    // Q - вниз.
    FreeStand fall(eyes, 0.0);
    const osg::Vec3d before_down = fall.stand.rig().state().pose.getTrans();

    CameraInput down = free_input(eyes);
    down.move_up = -1.0;
    const osg::Vec3d after_down = fall.stand.step(down).output.pose.getTrans();

    EXPECT_NEAR(after_down[0], before_down[0], 1e-12);
    EXPECT_NEAR(after_down[2], before_down[2], 1e-12);
    EXPECT_NEAR(after_down[1] - before_down[1], -kSpeed * kDt, 1e-12);
}

// Пункты 5 и 11: нормализация - все комбинации WASD/Q/E за кадр проходят ровно
// speed*dt; диагональные и трёхосевые не быстрее. Прямое движение не включает moving.
TEST(FreeCameraMode, NormalizesAllKeyCombinations)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);

    // Одиночные оси при yaw = 0: взгляд +X, право +Z, вверх +Y - точные базисные направления.
    {
        FreeStand forward(eyes, 0.0);
        const osg::Vec3d start = forward.stand.rig().state().pose.getTrans();

        CameraInput input = free_input(eyes);
        input.move_forward = 1.0;
        const osg::Vec3d after = forward.stand.step(input).output.pose.getTrans();

        EXPECT_NEAR(after[0] - start[0], kSpeed * kDt, 1e-12);
        EXPECT_NEAR(after[1] - start[1], 0.0, 1e-12);
        EXPECT_NEAR(after[2] - start[2], 0.0, 1e-12);
    }
    {
        FreeStand rightward(eyes, 0.0);
        const osg::Vec3d start = rightward.stand.rig().state().pose.getTrans();

        CameraInput input = free_input(eyes);
        input.move_right = 1.0;
        const osg::Vec3d after = rightward.stand.step(input).output.pose.getTrans();

        EXPECT_NEAR(after[0] - start[0], 0.0, 1e-12);
        EXPECT_NEAR(after[1] - start[1], 0.0, 1e-12);
        EXPECT_NEAR(after[2] - start[2], kSpeed * kDt, 1e-12);
    }
    {
        FreeStand upward(eyes, 0.0);
        const osg::Vec3d start = upward.stand.rig().state().pose.getTrans();

        CameraInput input = free_input(eyes);
        input.move_up = 1.0;
        const osg::Vec3d after = upward.stand.step(input).output.pose.getTrans();

        EXPECT_NEAR(after[0] - start[0], 0.0, 1e-12);
        EXPECT_NEAR(after[1] - start[1], kSpeed * kDt, 1e-12);
        EXPECT_NEAR(after[2] - start[2], 0.0, 1e-12);
    }

    // Все 26 комбинаций: путь за кадр ровно speed*dt, moving не включается.
    FreeStand combo(eyes, 0.0);
    for (int forward = -1; forward <= 1; ++forward)
        for (int right = -1; right <= 1; ++right)
            for (int up = -1; up <= 1; ++up)
            {
                if (forward == 0 && right == 0 && up == 0)
                    continue;

                const osg::Vec3d before = combo.stand.rig().state().pose.getTrans();

                CameraInput input = free_input(eyes);
                input.move_forward = double(forward);
                input.move_right = double(right);
                input.move_up = double(up);

                const test::Step step = combo.stand.step(input);
                const osg::Vec3d after = step.output.pose.getTrans();

                EXPECT_FALSE(step.output.moving) << "прямое движение - не переход";
                EXPECT_NEAR((after - before).length(), kSpeed * kDt, 1e-12)
                    << "fwd " << forward << " right " << right << " up " << up;
            }
}

// Пункт 6: независимость от частоты кадров - удержание W одинаковое время на
// 30, 60 и 144 кадрах/с даёт одинаковое смещение.
TEST(FreeCameraMode, MovementIsFrameRateIndependent)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    constexpr double   seconds = 1.0;

    osg::Vec3d starts[3];
    osg::Vec3d ends[3];
    int run = 0;

    for (const int fps : {30, 60, 144})
    {
        const double dt = 1.0 / double(fps);

        test::Stand stand;
        const test::Run settled = stand.settle(eyes, dt, 0.0);
        starts[run] = settled.last.output.pose.getTrans();

        stand.step(free_input(eyes, dt));          // вход, без движения

        CameraInput input = free_input(eyes, dt);
        input.move_forward = 1.0;
        for (int frame = 0; frame < fps; ++frame)  // fps кадров - это секунда
            stand.step(input);

        ends[run++] = stand.rig().state().pose.getTrans();
    }

    // Каждый прогон совпадает с аналитикой, и прогон совпадает с прогоном.
    const osg::Vec3d analytic(kSpeed * seconds, 0.0, 0.0);   // взгляд вдоль +X
    const osg::Vec3d first_delta = ends[0] - starts[0];

    for (int i = 0; i < 3; ++i)
    {
        const osg::Vec3d delta = ends[i] - starts[i];

        EXPECT_TRUE(test::VecNear("delta", "analytic", "1e-9", delta, analytic, 1e-9)) << "run " << i;
        EXPECT_TRUE(test::VecNear("delta", "first delta", "1e-9", delta, first_delta, 1e-9)) << "run " << i;
    }
}

// Пункт 7: мышь вращает только Yaw/Pitch; без движения взгляд не меняется
// (удержание и отпускание RMB - логика приложения, проверяется визуальным прогоном).
TEST(FreeCameraMode, MouseTurnsOnlyYawAndPitch)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    // Без движения мыши взгляд не меняется.
    const test::Step quiet = free.stand.step(free_input(eyes));
    const osg::Vec3d quiet_angles = test::anglesOf(quiet.output.pose);
    EXPECT_NEAR(quiet_angles.x, 0.0, 1e-9);
    EXPECT_NEAR(quiet_angles.y, 0.0, 1e-9);
    EXPECT_NEAR(quiet_angles.z, 0.0, 1e-12);

    // Вправо - yaw вправо (100 px * чувствительность), мышь вверх - pitch вверх.
    CameraInput input = free_input(eyes);
    input.mouse_delta = osg::Vec3d(100.0, -50.0, 0.0);
    const test::Step turned = free.stand.step(input);
    const osg::Vec3d angles = test::anglesOf(turned.output.pose);

    EXPECT_NEAR(angles.x, 100.0 * kSensitivity * test::kRad, 1e-9);
    EXPECT_NEAR(angles.y, 50.0 * kSensitivity * test::kRad, 1e-9);
    EXPECT_NEAR(angles.z, 0.0, 1e-12);
}

// Пункт 8: Pitch останавливается на пределе (предел строго меньше 90), Roll ноль
// во всех выходных позах.
TEST(FreeCameraMode, PitchStopsAtLimitAndRollIsZero)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    // Огромное движение мыши вверх: pitch встаёт точно на +85 градусов.
    CameraInput up = free_input(eyes);
    up.mouse_delta = osg::Vec3d(0.0, -1e6, 0.0);
    const osg::Vec3d up_angles = test::anglesOf(free.stand.step(up).output.pose);
    EXPECT_NEAR(up_angles.y, kPitchLimitDeg, 1e-9);
    EXPECT_NEAR(up_angles.z, 0.0, 1e-12);

    // Вниз - на -85 градусов; продолжение движения в ту же сторону предел не превышает.
    CameraInput down = free_input(eyes);
    down.mouse_delta = osg::Vec3d(0.0, 1e6, 0.0);
    const osg::Vec3d down_angles = test::anglesOf(free.stand.step(down).output.pose);
    EXPECT_NEAR(down_angles.y, -kPitchLimitDeg, 1e-9);

    CameraInput more = free_input(eyes);
    more.mouse_delta = osg::Vec3d(0.0, -1e6, 0.0);
    const osg::Vec3d more_angles = test::anglesOf(free.stand.step(more).output.pose);
    EXPECT_NEAR(more_angles.y, kPitchLimitDeg, 1e-9);
}

// Пункт 10 (Apply): поездка в позу, заданную GUI; во время поездки Roll ноль, FOV
// постоянен, moving включён. Random - логика приложения.
TEST(FreeCameraMode, ApplyPoseTripsWithoutRoll)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes, 1.0);
    const double fovy = free.stand.rig().state().fovy;

    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);
    free.stand.rig().set_panel_target(target, fovy);

    bool    saw_moving = false;
    osg::Matrixd final_pose;

    for (int frame = 0; frame < 2000; ++frame)
    {
        const test::Step step = free.stand.step(free_input(eyes));
        final_pose = step.output.pose;
        saw_moving = saw_moving || step.output.moving;

        // Во время поездки нет Roll: в позе GUI его нет.
        EXPECT_NEAR(test::anglesOf(step.output.pose).z, 0.0, 1e-9) << "frame " << frame;

        if (!step.output.moving)
            break;
    }

    EXPECT_TRUE(saw_moving) << "поездка должна была идти";
    EXPECT_LE(test::matrixDifference(final_pose, target), 1e-9);
    EXPECT_NEAR(test::anglesOf(final_pose).x, 90.0, 1e-9);
    EXPECT_NEAR(test::anglesOf(final_pose).y, 30.0, 1e-9);
    EXPECT_NEAR(free.stand.rig().state().fovy, fovy, 1e-12);   // FOV не изменился
}

// Пункт 10 (движение не задерживается): WASD во время поездки - поездка отменяется,
// камера продолжает с достигнутой позы: смещение за кадр ровно speed*dt, без скачка.
TEST(FreeCameraMode, DirectInputCancelsPoseTrip)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes, 1.0);

    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);
    free.stand.rig().set_panel_target(target, free.stand.rig().state().fovy);

    // Кадры полёта - камера уже на пути.
    test::Step last_flight;
    for (int frame = 0; frame < 20; ++frame)
        last_flight = free.stand.step(free_input(eyes));
    EXPECT_TRUE(last_flight.output.moving);

    // WASD во время поездки: поездка отменяется; смещение за кадр - ровно speed*dt.
    CameraInput input = free_input(eyes);
    input.move_forward = 1.0;
    const test::Step cancelled = free.stand.step(input);

    const osg::Vec3d delta = cancelled.output.pose.getTrans() - last_flight.output.pose.getTrans();
    EXPECT_NEAR(delta.length(), kSpeed * kDt, 1e-12);
    EXPECT_FALSE(cancelled.output.moving);

    // Следующий кадр - то же движение: камера продолжает с достигнутой позы.
    const test::Step after = free.stand.step(input);
    const osg::Vec3d delta_after = after.output.pose.getTrans() - cancelled.output.pose.getTrans();
    EXPECT_NEAR(delta_after.length(), kSpeed * kDt, 1e-12);
}

// Пункт 12: вход сохраняет текущую фактическую позу как начальную; выход не изменяет
// состояние персонажа, связанный режим вычисляет свою позу по собственным правилам.
TEST(FreeCameraMode, EntryKeepsPoseAndExitRestoresCharacterCamera)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);

    test::Stand stand;
    const test::Run settled = stand.settle(eyes, kDt, 1.0);
    const osg::Matrixd p1 = settled.last.output.pose;

    // Вход: начальная поза - текущая фактическая поза камеры.
    const test::Step entry = stand.step(free_input(eyes));
    EXPECT_LE(test::matrixDifference(entry.output.pose, p1), 1e-12);

    // Уводим камеру в свободной камере.
    CameraInput move = free_input(eyes);
    move.move_forward = 1.0;
    stand.step(move);
    const osg::Matrixd moved = stand.rig().state().pose;

    // Выход: камера персонажа возобновляет свои правила - возвращается в свою позу.
    const test::Step resumed = stand.step(test::makeInput(eyes, kDt, 1.0, 0.0));
    EXPECT_LE(test::matrixDifference(resumed.output.pose, p1), 1e-12);

    // Движение свободной камеры не унеслось в камеру персонажа.
    EXPECT_GT(test::matrixDifference(resumed.output.pose, moved), 0.01);
}

// ТЗ, 1.1 (разделение орбитальных и свободных каналов): приращения каналов
// орбитальной камеры не действуют в свободной камере.
TEST(FreeCameraMode, OrbitChannelsDoNotActInFreeCamera)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    const osg::Matrixd pose0 = free.stand.rig().state().pose;

    CameraInput input = free_input(eyes);
    input.free_yaw_delta = 1.0;
    input.free_pitch_delta = 0.5;
    input.free_distance_delta = 2.0;

    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step step = free.stand.step(input);
        EXPECT_LE(test::matrixDifference(step.output.pose, pose0), 1e-12) << "frame " << frame;
    }
}

// ТЗ, 1.1: FOV принимается при входе и остаётся постоянным в свободной камере -
// движение, вращение и поездка позы его не меняют.
TEST(FreeCameraMode, FieldOfViewIsConstant)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 1.0);          // третий вид: FOV 60 градусов
    const double fovy = free.stand.rig().state().fovy;
    EXPECT_NEAR(fovy, CameraConfig{}.fov_third, 1e-12);

    // Движение и вращение FOV не меняют.
    CameraInput input = free_input(eyes);
    input.move_forward = 1.0;
    input.mouse_delta = osg::Vec3d(100.0, -50.0, 0.0);
    const test::Step moved = free.stand.step(input);
    EXPECT_NEAR(moved.output.fovy, fovy, 1e-12);

    // Поездка позы: целевой FOV - текущий, поэтому FOV постоянен на всём пути.
    const osg::Matrixd target = test::makePose(3.0, 2.0, 0.0, 45.0, 10.0, 0.0);
    free.stand.rig().set_panel_target(target, fovy);

    for (int frame = 0; frame < 2000; ++frame)
    {
        const test::Step step = free.stand.step(free_input(eyes));
        EXPECT_NEAR(step.output.fovy, fovy, 1e-12) << "frame " << frame;
        if (!step.output.moving)
            break;
    }
}

// Вход до первого вывода камеры: поза берётся из точки глаз, FOV - третьего вида.
TEST(FreeCameraMode, EntryBeforeFirstOutputTakesEyePose)
{
    const osg::Matrixd eyes = test::kLevelHead;      // взгляд вдоль +X, глаза на 1.6 м
    CameraRig rig = test::makeRig();                 // третий вид, кадров ещё не было

    CameraInput input;
    input.eyes = eyes;
    input.dt = kDt;
    input.free_camera = true;

    const CameraOutput out = rig.update(input);

    EXPECT_NEAR(out.pose.getTrans()[1], 1.6, 1e-12);
    const osg::Vec3d angles = test::anglesOf(out.pose);
    EXPECT_NEAR(angles.x, 0.0, 1e-9);
    EXPECT_NEAR(angles.y, 0.0, 1e-9);
    EXPECT_NEAR(angles.z, 0.0, 1e-12);
    EXPECT_NEAR(out.fovy, CameraConfig{}.fov_third, 1e-12);
    EXPECT_FALSE(out.hide_body);
}

// ТЗ, 7 (контракт teleport): телепорт персонажа не влияет на независимую свободную
// камеру; персонаж при этом всегда показан.
TEST(FreeCameraMode, TeleportKeepsFreeCamera)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes, 0.0);       // первый вид

    const osg::Matrixd pose0 = free.stand.rig().state().pose;

    // Телепорт персонажа в противоположную точку сцены.
    free.stand.rig().teleport(look_head(90.0, 0.0));
    const test::Step after = free.stand.step(free_input(look_head(90.0, 0.0)));

    EXPECT_LE(test::matrixDifference(after.output.pose, pose0), 1e-12);
    EXPECT_FALSE(after.output.hide_body);
}

// ТЗ, критерий 22: снимок, сделанный посреди свободной камеры (движение и поездка
// позы), восстанавливается и продолжает вывод побитово так же.
TEST(FreeCameraMode, SnapshotMidFreeCameraContinuesIdentically)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);

    CameraInput move = free_input(eyes);
    move.move_forward = 1.0;
    move.mouse_delta = osg::Vec3d(10.0, -5.0, 0.0);

    const auto prefix = [&eyes, &target, &move](test::Stand& _stand)
    {
        const test::Run settled = _stand.settle(eyes, kDt, 0.0);
        _stand.step(free_input(eyes));                    // вход
        for (int frame = 0; frame < 10; ++frame)
            _stand.step(move);                            // движение и вращение
        _stand.rig().set_panel_target(target, _stand.rig().state().fovy);
        for (int frame = 0; frame < 30; ++frame)
            _stand.step(free_input(eyes));                // середина поездки
    };

    test::Stand a;
    prefix(a);
    const CameraState state_a = a.rig().save();

    test::Stand b;
    prefix(b);
    EXPECT_PRED_FORMAT2(test::StateIs, b.rig().save(), state_a) << "prefixes must agree";

    b.restore(a.rig().save());
    EXPECT_PRED_FORMAT2(test::StateIs, b.rig().save(), state_a) << "restore must be exact";

    const test::Step last_a = a.step(move);               // отмена поездки движением
    const test::Step last_b = b.step(move);

    EXPECT_PRED_FORMAT2(test::OutputIs, last_b.output, last_a.output);

    // Дальнейшие кадры тоже совпадают побитово.
    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step sa = a.step(free_input(eyes));
        const test::Step sb = b.step(free_input(eyes));
        EXPECT_PRED_FORMAT2(test::OutputIs, sb.output, sa.output) << "frame " << frame;
    }
}

// ТЗ, 14.2: новые параметры валидируются; невалидная конфигурация отклоняется.
TEST(FreeCameraConfig, NewParametersAreValidated)
{
    // Значения по умолчанию проходят проверку; зафиксированные вверху файла константы
    // совпадают с конфигурацией.
    const CameraConfig defaults;
    EXPECT_DOUBLE_EQ(defaults.free_camera_move_speed, kSpeed);
    EXPECT_DOUBLE_EQ(defaults.free_camera_mouse_sensitivity, kSensitivity);
    EXPECT_DOUBLE_EQ(defaults.free_camera_pitch_limit, kPitchLimitDeg);

    EXPECT_TRUE(CameraRig::create(defaults).has_value());

    const auto rejected = [](const CameraConfig& _config, const char* _field)
    {
        const std::expected<CameraRig, ConfigError> created = CameraRig::create(_config);
        EXPECT_FALSE(created.has_value());
        if (created.has_value())
            return;
        EXPECT_STREQ(created.error().field, _field);
    };

    // Предел наклона: строго меньше 90 градусов, положителен, конечен.
    {
        CameraConfig config;
        config.free_camera_pitch_limit = 90.0;
        rejected(config, "free_camera_pitch_limit");
    }
    {
        CameraConfig config;
        config.free_camera_pitch_limit = 0.0;
        rejected(config, "free_camera_pitch_limit");
    }
    {
        CameraConfig config;
        config.free_camera_pitch_limit = std::nan("");
        rejected(config, "free_camera_pitch_limit");
    }

    // Скорость движения: строго положительна, конечна.
    {
        CameraConfig config;
        config.free_camera_move_speed = 0.0;
        rejected(config, "free_camera_move_speed");
    }
    {
        CameraConfig config;
        config.free_camera_move_speed = -1.0;
        rejected(config, "free_camera_move_speed");
    }

    // Чувствительность мыши: конечна, неотрицательна (ноль - вращение отключено).
    {
        CameraConfig config;
        config.free_camera_mouse_sensitivity = -0.1;
        rejected(config, "free_camera_mouse_sensitivity");
    }
    {
        CameraConfig config;
        config.free_camera_mouse_sensitivity = std::nan("");
        rejected(config, "free_camera_mouse_sensitivity");
    }

    // Граничные допустимые значения принимаются.
    {
        CameraConfig config;
        config.free_camera_pitch_limit = 89.999;
        config.free_camera_mouse_sensitivity = 0.0;
        EXPECT_TRUE(CameraRig::create(config).has_value());
    }
}
