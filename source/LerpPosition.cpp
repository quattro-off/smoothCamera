
#include "LerpPosition.h"


void PositionLerpBetween::set(const osg::Matrixd& _start_pos, const osg::Matrixd& _end_pos, double _start_time, double _dt)
{
    final_point = _end_pos.getTrans();
    final_rot = _end_pos.getRotate();
    start_point = _start_pos.getTrans();
    start_rot = _start_pos.getRotate();
    start_time = _start_time;
    lerp_time = _dt;
}

osg::Matrixd PositionLerpBetween::current_position(double current_time) const
{
    double dt = start_time - current_time;
    dt = osg::clampTo(lerp_time - dt, 0., lerp_time);
    osg::Quatd spline_rot;
    spline_rot.slerp(dt, start_rot, final_rot);
    auto spline_pos = start_point + dt * (final_point - start_point);
    osg::Matrixd result(spline_rot);
    result.setTrans(spline_pos);
    return result;
}

double PositionLerpBetween::get_cos() const
{
    return final_rot.x() * start_rot.x()
        + final_rot.y() * start_rot.y()
        + final_rot.z() * start_rot.z()
        + final_rot.w() * start_rot.w();
}

void PositionLerpBetween::set_lerp_time(double dt)
{
    lerp_time = dt;
}

bool PositionLerpBetween::complete(double time) const
{
    return time > start_time + lerp_time;
}

void PositionLerpChase::set(const osg::Matrixd& _start_pos, double _start_time)
{
    current_point = _start_pos.getTrans();
    current_rot = _start_pos.getRotate();
    time = _start_time;
    b_catch = false;
}

void PositionLerpChase::set(const osg::Matrixd& _start_pos, double _speed, double _angle_speed, double _start_time)
{
    current_point = _start_pos.getTrans();
    current_rot = _start_pos.getRotate();
    time = _start_time;
    speed = _speed;
    a_speed = _angle_speed;
    b_catch = false;
}

osg::Matrixd PositionLerpChase::current_position(const osg::Matrixd& _end_pos, double _model_time)
{
    osg::Matrixd result;
    bool b_move_complete{false}, b_rotate_complete{false};
    if (osg::equivalent(time, 0.))
        time = _model_time;

    double timestep = osg::maximum(_model_time - time, 0.);
    time = _model_time;
    if (timestep > 0.)
    {
        osg::Vec3d final_point = _end_pos.getTrans();
        osg::Quatd final_rot = _end_pos.getRotate();

        auto dist = final_point.distance(current_point);
        auto step_dist = speed_by_catch * timestep;
        if (   max_dist < dist
            || osg::equivalent(step_dist, 0.)
            || dist < step_dist)
        {
            current_point = final_point;
            b_move_complete = true;
        }
        else
        {
            current_point = current_point + (step_dist / dist) * (final_point - current_point);
        }

        auto get_cos = [&]()
            {
                // Кватернионы поворота и цели могут иметь противоположные знаки и задавать
                // один поворот, поэтому угол берётся по модулю скалярного произведения.
                auto ang_cos = final_rot.x() * current_rot.x()
                    + final_rot.y() * current_rot.y()
                    + final_rot.z() * current_rot.z()
                    + final_rot.w() * current_rot.w();
                return osg::clampTo(std::fabs(ang_cos), -1., 1.);
            };

        auto d_angle = acos(get_cos());
        auto max_angle = (d_angle > osg::PI_2 ? 5 : 1) * a_speed * timestep;
        if (osg::equivalent(max_angle, 0.)
            || d_angle < max_angle)
        {
            current_rot = final_rot;
            b_rotate_complete = true;
        }
        else
        {
            current_rot.slerp(max_angle / d_angle, current_rot, final_rot);
        }
    }

    b_catch = b_move_complete && b_rotate_complete;
    if (b_catch)
    {
        speed_by_catch = speed;
    }
    result.makeRotate(current_rot);
    result.setTrans(current_point);
    return result;
}
