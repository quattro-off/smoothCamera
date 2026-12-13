#ifndef POSE_MATH__H_
#define POSE_MATH__H_

#include <osg/Matrixd>
#include <osg/Vec3d>

// Поза камеры в системе координат проекта:
// X - вперёд, Y - вверх, Z - вправо.
// В матрице хранятся положение и ориентация камеры (перенос - в последней строке).
// Заголовок не зависит от raylib: его подключают и решатель камеры, и адаптер к raylib.
struct CameraPose
{
    osg::Matrixd pose;

    CameraPose() = default;
    CameraPose(const CameraPose& _pose) : pose(_pose.pose)
    {
    }
    CameraPose& operator=(const CameraPose& _pose)
    {
        pose = _pose.pose;
        return *this;
    }
    CameraPose(const osg::Matrixd& _m) : pose(_m)
    {
    }
    CameraPose& operator=(const osg::Matrixd& _m)
    {
        pose = _m;
        return *this;
    }

    // Поза по положению (м) и углам Эйлера (градусы). Углы применяются по порядку:
    // yaw, затем pitch, затем roll. Ноль - камера смотрит вдоль +X, вверх камеры - +Y.
    //   yaw   - вокруг Y: положительный - поворот вправо
    //   pitch - вокруг Z: положительный - нос вверх
    //   roll  - вокруг X: положительный - крен вправо
    CameraPose&  make_pose(double _x, double _y, double _z, double _yaw, double _pitch, double _roll);

    // Положение камеры из матрицы, м.
    osg::Vec3d  pose_position() const;

    // Углы Эйлера из матрицы, градусы: (yaw, pitch, roll) в компонентах (x, y, z).
    // Диапазоны: yaw и roll от -180 до 180, pitch от -90 до 90.
    osg::Vec3d  pose_angles() const;

    // То же разложение, непрерывное от кадра к кадру: каждый угол берётся ближайшим к _previous
    // (тоже в градусах), отличающимся на целое число оборотов. В сингулярной области
    // |cos(pitch)| < 2e-6 pitch равен ±90 точно, yaw удерживается прежним, а roll берётся так,
    // чтобы сохранилась определённая на полюсе величина: yaw - roll при +90, yaw + roll при -90.
    osg::Vec3d  pose_angles(const osg::Vec3d& _previous);
};

#endif
