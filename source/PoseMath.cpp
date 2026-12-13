#include "PoseMath.h"

#include <algorithm>
#include <cmath>
#include <numbers>

// Заголовки osgMath, которые подключает mathCompat.h, дают C4189 (неиспользуемые
// локальные переменные в Matrixf). Предупреждение подавляется только для них.
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4189)
#endif

#include "mathCompat.h"

#if defined(_MSC_VER)
#pragma warning(pop)
#endif


namespace
{

constexpr double    deg_in_rad = 180.0 / std::numbers::pi;
constexpr double    rad_in_deg = std::numbers::pi / 180.0;

// Сингулярная область углов: |cos(pitch)| меньше этой величины. Она шире зоны блокировки
// eulerFromQuat() (1.4e-6): иначе между ними остаётся полоса, где yaw и roll скачут.
constexpr double    singular_zone = 2e-6;

double deg_to_rad(double _degrees)
{
    return _degrees * rad_in_deg;
}

double rad_to_deg(double _radians)
{
    return _radians * deg_in_rad;
}

}

CameraPose& CameraPose::make_pose(double _x, double _y, double _z, double _yaw, double _pitch, double _roll)
{
    // osg::quatFromEuler() считает углы в другой системе осей: у неё
    // X - вперёд, Y - вправо, Z - вверх (yaw вокруг Z, pitch вокруг Y, roll вокруг X).
    // Оси с нашей системой совпадают только наполовину, поэтому в неё передаются
    // (yaw, -pitch, -roll), а результат пересчитывается в наши оси.
    const osg::Quatd rotation = osg::quatFromEuler(deg_to_rad(_yaw), deg_to_rad(-_pitch), deg_to_rad(-_roll));
    const osg::Matrixd turned(rotation);

    // В строках матрицы поворота лежат оси камеры (в osgMath вектор умножается на
    // матрицу справа), а столбцы - это компоненты в осях системы координат.
    // В системе quatFromEuler оси камеры: (вперёд, вправо, вверх), оси координат: X, Y, Z.
    // Оси quatFromEuler и оси проекта различаются порядком Y и Z, поэтому переставляются и строки, и столбцы.
    constexpr int column_of_axis[3] = {0, 2, 1};

    auto& matrix = pose;
    for (int column = 0; column < 3; ++column)
    {
        matrix(0, column) = turned(0, column_of_axis[column]);      // вперёд
        matrix(1, column) = turned(2, column_of_axis[column]);      // вверх
        matrix(2, column) = turned(1, column_of_axis[column]);      // вправо
    }

    matrix(3, 0) = matrix(0, 3) = matrix(1, 3) = matrix(2, 3) = 0.0;
    matrix(3, 3) = 1.0;
    matrix.setTrans(osg::Vec3d(_x, _y, _z));

    return *this;
}

osg::Vec3d CameraPose::pose_position() const
{
    return pose.getTrans();
}

osg::Vec3d CameraPose::pose_angles() const
{
    // Обратное преобразование к make_pose(): матрица переводится в систему осей
    // osg::quatFromEuler() перестановкой строк и столбцов (Y <-> Z).
    constexpr int project_axis_of_axis[3] = {0, 2, 1};

    osg::Matrixd turned;
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            turned(row, column) = pose(project_axis_of_axis[row], project_axis_of_axis[column]);

    // Углы читаются в системе осей osg::quatFromEuler(), см. make_pose(): (yaw, -pitch, -roll).
    const osg::Vec3d angles = osg::eulerFromQuat(osg::quatFromMatrix(turned));

    return {rad_to_deg(angles[0]), rad_to_deg(-angles[1]), rad_to_deg(-angles[2])};
}

osg::Vec3d CameraPose::pose_angles(const osg::Vec3d& _previous)
{
    const osg::Matrixd matrix = pose;

    // Первая строка - ось «вперёд»: (cos(pitch)·cos(yaw), sin(pitch), cos(pitch)·sin(yaw)).
    const double sin_pitch = std::clamp(matrix(0, 1), -1.0, 1.0);
    const double cos_pitch = std::sqrt(std::max(0.0, 1.0 - sin_pitch * sin_pitch));

    if (cos_pitch < singular_zone)
    {
        const bool top = sin_pitch >= 0.0;

        // Величина, определённая на полюсе, читается из осей «вверх» (строка 1) и «вправо» (строка 2):
        // yaw - roll при +90, yaw + roll при -90.
        const double sum = top ? rad_to_deg(std::atan2(-matrix(2, 0) - matrix(1, 2), matrix(2, 2) - matrix(1, 0)))
                               : rad_to_deg(std::atan2(matrix(1, 2), matrix(1, 0)));
        const double yaw = _previous[0];

        return {yaw, top ? 90.0 : -90.0, top ? yaw - sum : sum - yaw};
    }

    // Вне области представление единственно: каждый угол разворачивается к ближайшему прежнему.
    osg::Vec3d angles = pose_angles();
    for (int i = 0; i < 3; ++i)
        angles[i] -= 360.0 * std::round((angles[i] - _previous[i]) / 360.0);

    return angles;
}
