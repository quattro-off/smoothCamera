#ifndef CHARACTER_DRAW__H_
#define CHARACTER_DRAW__H_

#include "CharacterModule.h"

// Отрисовка персонажа бэкендом raylib: тело, правая рука и ружьё - из данных модуля (ModelParts).
// Вызывается между BeginMode3D и EndMode3D.
void        draw_character(const Character& _character);

#endif
