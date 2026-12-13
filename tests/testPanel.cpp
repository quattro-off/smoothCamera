// Режим панели (ТЗ, 5.10): переход позы по семи каналам, скорости, выход к персонажу - неподвижному
// и движущемуся. Критерии 7, 13 и торможение каналов панели (20).

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

namespace
{
    double pick(std::mt19937_64& _rng, double _from, double _to)
    {
        return std::uniform_real_distribution<double>(_from, _to)(_rng);
    }

    // Каналы перехода позы: x, y, z, yaw, pitch, roll, tan(fov/2).
    constexpr std::size_t     kChannels = PanelTransitionState::channel_count;

    // Поза панели, до которой камера едет из третьего вида заметное время.
    const osg::Matrixd kPanelPose = test::makePose(4.0, 3.0, -2.0, 120.0, 20.0, -15.0).pose;
}

// Ориентация (ТЗ, 5.7): для 1000 случайных пар поз (yaw и roll ±180°, pitch ±89°) в переходе позы каждый
// угол в середине пути лежит между начальным и конечным значениями; если крен на концах нулевой, он нулевой
// и в середине; в конце ориентация побитово равна целевой.   // ТЗ, критерий 7
TEST(Panel, AnglesStayBetweenEndsAndRollIsPreserved)
{
    std::mt19937_64 rng(7);
    const double step = 1.0 / 60.0;

    for (int sample = 0; sample < 1000; ++sample)
    {
        SCOPED_TRACE(sample);

        const bool level = sample % 2 == 0;                  // крен на концах нулевой

        const auto pose = [&](const osg::Vec3d& _position)
            {
                return test::makePose(_position[0], _position[1], _position[2], pick(rng, -180.0, 180.0),
                                      pick(rng, -89.0, 89.0), level ? 0.0 : pick(rng, -180.0, 180.0)).pose;
            };

        // Путь не короче 12 м задаёт поездке наибольшую длительность 3 с: середина - ровно 90 кадров.
        const osg::Vec3d first_position(pick(rng, -5.0, 5.0), pick(rng, 0.5, 5.0), pick(rng, -5.0, 5.0));
        osg::Vec3d across(pick(rng, -1.0, 1.0), pick(rng, -1.0, 1.0), pick(rng, -1.0, 1.0));
        across.normalize();
        const osg::Vec3d second_position = first_position + across * pick(rng, 12.0, 20.0);

        const osg::Matrixd first_pose = pose(first_position);
        const osg::Matrixd second_pose = pose(second_position);

        test::Stand stand;
        stand.rig().set_panel_target(first_pose, 45.0);
        test::runUntilStill(stand, test::kHead, step);
        ASSERT_PRED_FORMAT2(test::PoseIs, stand.rig().state().pose, first_pose);

        stand.rig().set_panel_target(second_pose, 45.0);
        const CameraState start = stand.rig().save();
        ASSERT_DOUBLE_EQ(start.panel.segment_duration, 3.0);

        for (int frame = 0; frame < 90; ++frame)
            stand.step(test::kHead, step);

        const CameraState middle = stand.rig().save();
        for (std::size_t i = test::channel_yaw; i <= test::channel_roll; ++i)
        {
            const ScalarTransitionState& channel = middle.panel.channels[i];
            const double low = std::min(start.panel.channels[i].value, channel.target);
            const double high = std::max(start.panel.channels[i].value, channel.target);

            EXPECT_GE(channel.value, low - 1e-12) << "channel " << i;
            EXPECT_LE(channel.value, high + 1e-12) << "channel " << i;
        }

        // Крен цели получен разложением позы и отличается от нуля на округление.
        if (level)
            EXPECT_NEAR(middle.panel.channels[test::channel_roll].value, 0.0, 1e-9);

        test::runUntilStill(stand, test::kHead, step);
        ASSERT_PRED_FORMAT2(test::PoseIs, stand.rig().state().pose, second_pose);
        EXPECT_EQ(stand.rig().state().fovy, 45.0);
    }
}

// Поездка в позу заканчивается не позже τ плюс один кадр; поза и FOV побитово равны заданным.   // ТЗ, критерий 13
TEST(Panel, RideEndsExactlyAtTarget)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    stand.settle(test::kHead, step);
    stand.rig().set_panel_target(kPanelPose, 50.0);

    const double tau = stand.rig().save().panel.segment_duration;
    const int frames = test::runUntilStill(stand, test::kHead, step);

    EXPECT_LE(double(frames) * step, tau + step + 1e-9);
    EXPECT_GE(double(frames) * step, tau - step - 1e-9);

    const CameraOutput output = stand.rig().state();
    ASSERT_PRED_FORMAT2(test::PoseIs, output.pose, kPanelPose);
    EXPECT_EQ(output.fovy, 50.0);
    EXPECT_TRUE(stand.rig().save().panel.active);            // режим панели держится до follow()
}

// Вход в режим панели из состояний персонажа: отрезки выходят из последней фактической позы, их скорости -
// разности поз за последний кадр; после teleport() скорости нулевые.   // ТЗ, 5.10
TEST(Panel, EntryCarriesCameraVelocity)
{
    const double step = 1.0 / 60.0;
    const auto walking_head = [step](int _frame)
        {
            return test::makePose(1.4 * step * double(_frame), 1.6, 0.0, 0.0, 0.0, 0.0).pose;
        };

    test::Stand stand;
    stand.settle(walking_head(0), step);
    for (int frame = 1; frame <= 30; ++frame)
        stand.step(walking_head(frame), step);               // персонаж идёт, камера следует с запаздыванием

    const CameraState moving = stand.rig().save();
    stand.rig().set_panel_target(kPanelPose, 50.0);
    const CameraState entered = stand.rig().save();

    const osg::Vec3d velocity = (moving.last_pose.getTrans() - moving.earlier_pose.getTrans()) / step;
    for (int axis = 0; axis < 3; ++axis)
    {
        EXPECT_EQ(entered.panel.channels[axis].start_velocity, velocity[axis]);
        EXPECT_EQ(entered.panel.channels[test::channel_yaw + axis].start_velocity,
                  (moving.last_angles[axis] - moving.earlier_angles[axis]) / step);
    }

    EXPECT_EQ(entered.panel.channels[test::channel_tan].start_velocity,
              (moving.last_tan_half_fov - moving.earlier_tan_half_fov) / step);

    // После телепорта скорости нулевые.
    stand.watch(false);
    stand.rig().teleport(walking_head(30));
    stand.rig().set_panel_target(kPanelPose, 50.0);
    const CameraState after_teleport = stand.rig().save();

    for (const ScalarTransitionState& channel : after_teleport.panel.channels)
        EXPECT_EQ(channel.start_velocity, 0.0);
}

// Новая цель посреди поездки: у каждого канала с новой целью скорость до и после совпадает точно и не
// превышает 2,25 наибольшей средней скорости отрезка; канал с прежней целью продолжает тот же отрезок.   // ТЗ, критерий 13
TEST(Panel, NewTargetMidRideKeepsVelocities)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd first = test::makePose(0.0, 2.0, 0.0, 0.0, 0.0, 0.0).pose;
    const osg::Matrixd second = test::makePose(14.0, 3.0, 0.0, 90.0, 10.0, 0.0).pose;
    const osg::Matrixd third = test::makePose(14.0, 3.0, -13.0, -60.0, -20.0, 30.0).pose;

    test::Stand stand;
    stand.settle(test::kHead, step);
    stand.rig().set_panel_target(first, 50.0);
    test::runUntilStill(stand, test::kHead, step);

    stand.rig().set_panel_target(second, 50.0);              // 14 м: τ = 3 с
    const CameraState ride = stand.rig().save();
    const double ride_tau = ride.panel.segment_duration;
    for (int frame = 0; frame < 45; ++frame)
        stand.step(test::kHead, step);

    const CameraState before = stand.rig().save();
    stand.rig().set_panel_target(third, 50.0);
    const CameraState after = stand.rig().save();

    double worst_speed = 0.0;
    double largest_average = 0.0;
    for (std::size_t i = 0; i < kChannels; ++i)
    {
        const ScalarTransitionState& was = before.panel.channels[i];
        const ScalarTransitionState& now = after.panel.channels[i];

        EXPECT_EQ(now.value, was.value) << "channel " << i;
        if (now.target == was.target)
        {
            EXPECT_TRUE(test::sameChannel(now, was)) << "channel " << i;
            continue;
        }

        EXPECT_EQ(now.start_value, was.value) << "channel " << i;
        EXPECT_EQ(now.start_velocity, was.velocity) << "channel " << i;

        worst_speed = std::max(worst_speed, std::abs(was.velocity));
        largest_average = std::max({largest_average,
                                    std::abs(ride.panel.channels[i].target - ride.panel.channels[i].value) / ride_tau,
                                    std::abs(now.target - now.value) / after.panel.segment_duration});
    }

    test::note(std::format("panel: new target mid-ride, channel speed at most {:.3f}, largest average segment speed {:.3f} (limit 2.25x)",
                           worst_speed, largest_average));
    EXPECT_LE(worst_speed, 2.25 * largest_average + 1e-9);
}

// Выход к персонажу: поездка заканчивается не позже τ плюс один кадр, в конце поза побитово равна позе
// из 5.3 и 5.6 - выходу рига в третьем виде.   // ТЗ, критерий 13
TEST(Panel, ReturnEndsAtCharacterPose)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    stand.settle(test::kHead, step);
    stand.rig().set_panel_target(kPanelPose, 50.0);
    test::runUntilStill(stand, test::kHead, step);

    stand.rig().follow(1.0, 0.0);
    const CameraState leaving = stand.rig().save();
    ASSERT_TRUE(leaving.panel.active);
    ASSERT_TRUE(leaving.panel.returning_to_character);

    const double tau = leaving.panel.segment_duration;
    const int frames = test::runUntilStill(stand, test::kHead, step, 1.0, 0.0);

    EXPECT_LE(double(frames) * step, tau + step + 1e-9);
    EXPECT_GE(double(frames) * step, tau - step - 1e-9);
    EXPECT_FALSE(stand.rig().save().panel.active);

    test::Stand reference;
    reference.settle(test::kHead, step);
    const CameraOutput output = stand.rig().state();
    ASSERT_PRED_FORMAT2(test::PoseIs, output.pose, reference.rig().state().pose);
    EXPECT_EQ(output.fovy, reference.rig().state().fovy);
}

// Выход к движущемуся персонажу (ТЗ, 5.10): поездка идёт к позе, вычисленной из персонажа, по правилу
// движущейся цели - без перезапуска отрезков - и заканчивается ровно за τ плюс один кадр; в её конце поза
// побитово равна выходу решателя состояний в том же кадре. Персонаж идёт по прямой с 1,4 и 5 м/с или
// поворачивается на месте.   // ТЗ, критерий 13
TEST(Panel, ReturnToMovingCharacter)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd start = test::makePose(0.0, 1.6, 0.0, 0.0, 0.0, 0.0).pose;

    struct Motion
    {
        const char*             name;
        osg::Matrixd (*at)(double _t);
    };

    const Motion motions[] = {
        {"walking 1.4 m/s", [](double _t) { return test::makePose(1.4 * _t, 1.6, 0.0, 0.0, 0.0, 0.0).pose; }},
        {"walking 5 m/s", [](double _t) { return test::makePose(5.0 * _t, 1.6, 0.0, 0.0, 0.0, 0.0).pose; }},
        {"turning 90 deg/s", [](double _t) { return test::makePose(0.0, 1.6, 0.0, 90.0 * _t, 0.0, 0.0).pose; }},
    };

    for (const Motion& motion : motions)
    {
        SCOPED_TRACE(motion.name);

        // Эталон - решатель состояний персонажа с теми же входами; оба рига одинаковы до входа в панель.
        test::Stand solver;
        solver.settle(start, step);
        const CameraState rest = solver.rig().save();

        test::Stand panel;
        panel.restore(rest);

        // 60 кадров камера в панели, персонаж неподвижен.
        panel.rig().set_panel_target(kPanelPose, 50.0);
        for (int frame = 0; frame < 60; ++frame)
        {
            panel.step(start, step);
            solver.step(start, step);
        }

        panel.rig().follow(1.0, 0.0);
        const double tau = panel.rig().save().panel.segment_duration;

        bool ended = false;
        int frames = 0;
        osg::Vec3d previous_panel = panel.rig().state().pose.getTrans();
        osg::Vec3d previous_solver = solver.rig().state().pose.getTrans();
        for (; frames < 2000; ++frames)
        {
            const osg::Matrixd head = motion.at(double(frames) * step);
            const test::Step a = panel.step(head, step, 1.0, 0.0);
            const test::Step b = solver.step(head, step, 1.0, 0.0);

            if (a.state.panel.active)
            {
                previous_panel = a.output.pose.getTrans();
                previous_solver = b.output.pose.getTrans();
                continue;
            }

            // Последний кадр поездки: сама целевая поза. Скорость камеры - скорость этой позы.
            const osg::Vec3d panel_velocity = (a.output.pose.getTrans() - previous_panel) * (1.0 / step);
            const osg::Vec3d solver_velocity = (b.output.pose.getTrans() - previous_solver) * (1.0 / step);

            EXPECT_PRED_FORMAT2(test::PoseIs, a.output.pose, b.output.pose);
            EXPECT_EQ(a.output.fovy, b.output.fovy);
            EXPECT_LE((panel_velocity - solver_velocity).length(), 0.1 * solver_velocity.length() + 1e-9);
            ended = true;
            break;
        }

        // Поездка закончилась в кадре frames: к этому моменту прошло frames + 1 шагов.
        const double elapsed = double(frames + 1) * step;

        test::note(std::format("panel return to a character {} ahead: {:.4f} s, tau {:.4f} s", motion.name, elapsed, tau));
        EXPECT_TRUE(ended);
        EXPECT_LE(elapsed, tau + step + 1e-9);
        EXPECT_GE(elapsed, tau - step - 1e-9);
    }
}

// Каналы панели при совпадении новой цели с текущим значением посреди поездки (ТЗ, 5.4.1): каналы
// с ненулевой скоростью плавно тормозят за panel_stop_duration - той же формулой, без скачка скорости;
// вылет не больше 4/27·v0·tau. При нулевой скорости поездка завершается сразу.   // ТЗ, критерий 20
TEST(Panel, ZeroRemainingPathBrakes)
{
    CameraConfig config;
    config.panel_stop_duration = 0.2;                        // отличается от panel_min_duration: торможение узнаётся по длительности
    ASSERT_TRUE(config.validate().has_value());

    const double step = 1.0 / 60.0;

    test::Stand stand(config);
    stand.settle(test::kHead, step);
    stand.rig().set_panel_target(test::makePose(14.0, 3.0, 0.0, 90.0, 10.0, 0.0).pose, 45.0);
    for (int frame = 0; frame < 45; ++frame)
        stand.step(test::kHead, step);                       // 0,75 с поездки

    // Новая цель - поза, в которой камера стоит сейчас.
    const CameraOutput current = stand.rig().state();
    stand.rig().set_panel_target(current.pose, current.fovy);
    const CameraState after = stand.rig().save();

    double worst_ratio = 0.0;
    bool braked = false;
    for (const ScalarTransitionState& channel : after.panel.channels)
    {
        if (channel.velocity == 0.0)
            continue;                                         // канал уже стоит: поездка для него закончилась сразу

        EXPECT_EQ(channel.start_value, channel.value);
        EXPECT_EQ(channel.start_velocity, channel.velocity);
        EXPECT_EQ(channel.duration, config.panel_stop_duration);
        EXPECT_TRUE(channel.active);
        braked = true;
    }

    EXPECT_TRUE(braked);
    EXPECT_GT(after.panel.channels[test::channel_x].velocity, 0.0);   // поездка шла вдоль +X

    // Торможение: та же формула с нулевым путём.
    int frames = 0;
    for (; frames < 120; ++frames)
    {
        const test::Step s = stand.step(test::kHead, step);

        for (const ScalarTransitionState& channel : s.state.panel.channels)
        {
            if (channel.active)
            {
                const double share = channel.elapsed / channel.duration;
                const double left = 1.0 - share;

                EXPECT_NEAR(channel.value, channel.start_value + channel.duration * channel.start_velocity * (share * left * left), 1e-12);
                EXPECT_LE(std::abs(channel.value - channel.start_value),
                          4.0 / 27.0 * std::abs(channel.start_velocity) * channel.duration + 1e-12);
                // Каналы с неотличимой от нуля скоростью (крен) в отношении не участвуют.
                if (std::abs(channel.start_velocity) > 1e-9)
                    worst_ratio = std::max(worst_ratio, std::abs(channel.velocity) / std::abs(channel.start_velocity));
            }
        }

        if (!s.output.moving)
            break;
    }

    EXPECT_LT(frames, 120);
    EXPECT_GE(double(frames) * step, config.panel_stop_duration - step - 1e-9);
    EXPECT_LE(double(frames) * step, config.panel_stop_duration + step + 1e-9);
    EXPECT_LE(worst_ratio, 1.0 + 1e-9);

    const CameraState finished = stand.rig().save();
    for (const ScalarTransitionState& channel : finished.panel.channels)
        EXPECT_FALSE(channel.active);

    // Та же цель при нулевой скорости: каналы завершены немедленно, камера стоит на месте.
    const CameraOutput resting = stand.rig().state();
    stand.rig().set_panel_target(resting.pose, resting.fovy);
    EXPECT_FALSE(stand.step(test::kHead, step).output.moving);
    EXPECT_PRED_FORMAT2(test::PoseIs, stand.rig().state().pose, resting.pose);
}
