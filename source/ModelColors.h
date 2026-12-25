#ifndef MODEL_COLORS__H_
#define MODEL_COLORS__H_

#include "raylib.h"

#include "CharacterModule.h"

// Цвета моделей - данные модуля (material_rgb); здесь - только тип raylib.
inline Color   raylib_color(PartMaterial _material)
{
    const std::array<unsigned char, 3> rgb = material_rgb(_material);
    return {rgb[0], rgb[1], rgb[2], 255};
}

#endif
