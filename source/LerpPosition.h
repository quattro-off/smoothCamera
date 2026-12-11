#ifndef POSITION_LERP__H_
#define POSITION_LERP__H_

#include <osg/Matrixd>

struct PositionLerpBetween
{

    void            set(const osg::Matrixd& _start_pos, const osg::Matrixd& _end_pos, double _start_time, double _dt);
    void            set_lerp_time(double dt);
    osg::Matrixd     current_position(double current_time) const;
    double          get_cos() const;
    bool            complete(double time) const;

private:

    double start_time = 0;
    double lerp_time = 0;
    osg::Vec3d start_point;
    osg::Vec3d final_point;
    osg::Quatd start_rot;
    osg::Quatd final_rot;

};

struct PositionLerpChase
{
    PositionLerpChase() = default;
    PositionLerpChase(double _speed, double _angle_speed)
	    : speed(_speed)
		, a_speed(_angle_speed)
	{}
    void set(const osg::Matrixd& _start_pos, double _start_time = 0.);
    void set(const osg::Matrixd& _start_pos, double _speed, double _angle_speed, double _start_time = 0.);
    osg::Matrixd current_position(const osg::Matrixd& _end_pos, double _model_time);
    void reset_speed(double _speed)
    {
        speed = _speed;
    }
    void speed_temp(double _speed)
    {
        speed_by_catch = _speed;
    }
    void reset_angle_speed(double _angle_speed)
    {
        a_speed = _angle_speed;
    }
    // Расстояние, с которого камера не едет, а сразу встаёт в цель.
    void reset_max_dist(double _max_dist)
    {
        max_dist = _max_dist;
    }

    bool is_catch() const
    {
        return b_catch;
    }

protected:

    double          time = 0;        // s
    double          speed = 0;       // m/s
    double          speed_by_catch = 0;
    double          a_speed = 0;     // r/s
    osg::Vec3d      current_point;
    osg::Quatd      current_rot;
    bool            b_catch = false;
    double          max_dist = 10;

};


#endif