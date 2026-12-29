#ifndef CAMERA_STATUS__H_
#define CAMERA_STATUS__H_

#include "CharacterModule.h"

// Строка состояния камеры в нижнем левом углу окна: режим, прицел, FOV, скрытие тела
// и подсказки управления. Вызывается между BeginDrawing и EndDrawing после EndMode3D.
void        draw_camera_status(const CameraState& _state, const CameraOutput& _output);

// Отладочные строки Locomotion в левом верхнем углу окна: вход кадра (направление и походка)
// и выход (скорость, азимут, рыскание корпуса, перемещение за кадр). Вызывается так же, как
// draw_camera_status, между BeginDrawing и EndDrawing.
void        draw_locomotion_debug(const Character& _character
                                , const osg::Vec3d& _direction, Gait _gait, EUnitMovementStatus _action
                                , const osg::Vec3d& _moved);

#endif
