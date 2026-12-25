#ifndef MODEL_COLORS__H_
#define MODEL_COLORS__H_

#include <array>
#include <cstddef>

#include "raylib.h"

#include "Character.h"

// Цвета моделей - близкие к классическому скину Стива.
constexpr Color       skin          {169, 125, 100, 255};
constexpr Color       skin_shadow   {128,  93,  75, 255};     // нос
constexpr Color       mouth         { 95,  69,  55, 255};
constexpr Color       hair          { 49,  48,  43, 255};
constexpr Color       eye_white     {255, 255, 255, 255};
constexpr Color       eye_iris      { 82,  61, 137, 255};
constexpr Color       shirt         { 14, 174, 174, 255};
constexpr Color       trousers      { 73,  70, 151, 255};
constexpr Color       shoes         {107, 107, 107, 255};

// Цвет ружья по материалу: орех ложи, сталь, тёмная сталь.
constexpr Color       rifle_color(RifleMaterial _material)
{
    constexpr std::array<Color, 3> colors
    {{
        {139,  94,  60, 255},
        {138, 143, 150, 255},
        { 52,  55,  59, 255},
    }};

    return colors[static_cast<std::size_t>(_material)];
}

#endif
