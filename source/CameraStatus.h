#ifndef CAMERA_STATUS__H_
#define CAMERA_STATUS__H_

#include "CharacterModule.h"

// Строка состояния камеры в нижнем левом углу окна: режим, прицел, FOV, скрытие тела
// и подсказки управления. Вызывается между BeginDrawing и EndDrawing после EndMode3D.
void        draw_camera_status(const CameraState& _state, const CameraOutput& _output);

#endif
