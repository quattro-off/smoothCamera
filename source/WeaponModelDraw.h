#ifndef WEAPON_MODEL_DRAW__H_
#define WEAPON_MODEL_DRAW__H_

#include "CharacterModule.h"

// Отдельный проход оружия от первого лица (ТЗ, Р-11) бэкендом raylib: ружьё и правая рука - из
// данных модуля. Поле зрения _weapon_fov (градусы), своя ближняя плоскость, оружие всегда перед
// геометрией мира. Ружьё рисуется там, где оно стоит относительно персонажа (_head - поза взгляда),
// как её видит камера _camera. Вызывается после EndMode3D мировой сцены, до EndDrawing.
void        draw_weapon(const WeaponModel& _weapon, double _weapon_fov
                        , const osg::Matrixd& _camera, const osg::Matrixd& _head);

#endif
