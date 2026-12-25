#include "WeaponModelDraw.h"

#include "raylib.h"
#include "rlgl.h"

#include "CameraPose.h"
#include "ModelColors.h"
#include "PartDraw.h"


namespace
{

// Проход оружия (ТЗ, Р-11) рисует модель в осях камеры: камера прохода стоит в начале координат.
// Ближняя и дальняя плоскости прохода: своя ближняя плоскость вместо стандартной в 5 см, из-за
// которой модель резалась бы. В масштабе модели это 5 мм и 10 м.
constexpr float       weapon_near = 0.005f;      // м
constexpr float       weapon_far = 10.0f;        // м

// Какую долю буфера глубины занимает оружие. Его глубина сжимается в начало диапазона, поэтому
// оружие всегда ближе геометрии мира - не режется о стены и не спорит с миром за глубину, -
// а внутри модели порядок деталей по глубине сохраняется. Мир начинается сразу за ближней
// плоскостью в 5 см, так что перекрыть оружие может только геометрия вплотную к ней.
constexpr float       depth_share = 0.01f;

}


void draw_weapon(const WeaponModel& _weapon, double _weapon_fov, const osg::Matrixd& _camera, const osg::Matrixd& _head)
{
    // Отдельный проход оружия: своё поле зрения - модель не растягивается при оптическом
    // приближении - и своя ближняя плоскость.
    rlSetClipPlanes(weapon_near, weapon_far);

    // Камера прохода - в начале координат: рамка модели пересчитана в её осях.
    BeginMode3D(make_camera(osg::Matrixd(), _weapon_fov));

    // Сжатие глубины: для точки на расстоянии d от камеры глубина в нормализованных координатах
    // z = -(f+n)/(f-n) + 2fn/((f-n)·d), она умножается на depth_share и сдвигается, чтобы ближняя
    // плоскость осталась на -1: z' = depth_share·z + (depth_share - 1). Отсюда новые элементы
    // матрицы проекции (rlgl, столбцы): [2][2] = depth_share·m10 + (1 - depth_share), [2][3] = depth_share·m14.
    const Matrix full = rlGetMatrixProjection();
    Matrix squeezed = full;
    squeezed.m10 = depth_share * full.m10 + (1.0f - depth_share);
    squeezed.m14 = depth_share * full.m14;
    rlSetMatrixProjection(squeezed);

    // Ружьё закреплено за персонажем: его рамка в осях камеры - как его видит камера прохода.
    // В прицеле камера стоит на прицельной линии ружья (ТЗ, Ф-5).
    const osg::Matrixd rifle = _weapon.rifle_frame(_camera, _head);

    for (const RiflePart& part : rifle_parts())
        draw_part(rifle, part.center, part.size, raylib_color(part_material(part.material)));

    // Рамка руки задана в осях ружья: сначала она, потом рамка ружья.
    const Part arm = weapon_arm_part();
    draw_part(_weapon.arm_frame() * rifle, arm.center, arm.size, raylib_color(arm.material));

    EndMode3D();

    // Плоскости мирового прохода возвращаются: следующий кадр рисует мир с ближней плоскостью в 5 см.
    rlSetClipPlanes(RL_CULL_DISTANCE_NEAR, RL_CULL_DISTANCE_FAR);
}
