#ifndef FLOOR_HEIGHT__H_
#define FLOOR_HEIGHT__H_

#include <cmath>
#include <cstdint>

#include "Random.h"

// Высота пола (ТЗ, 1.2 и Р-19): генерируется один раз при создании сцены,
// равномерно в диапазоне [-10.0, 10.0] метров, далее неизменна в течение
// жизни сцены. Повторная генерация при обновлении кадров и переключении
// режимов камеры запрещена. Модуль не зависит от raylib: доступен тестам.

// Границы диапазона, м.
inline constexpr float  floor_height_min = -10.0f;
inline constexpr float  floor_height_max =  10.0f;

// Случайная высота пола: равномерное распределение на [floor_height_min, floor_height_max].
// Один и тот же seed всегда даёт одно и то же значение - воспроизводимость.
inline float random_floor_height(std::uint32_t _seed)
{
    std::mt19937 rng(_seed);
    return random_float(rng, floor_height_min, floor_height_max);
}

// Проверка значения: конечное и в диапазоне [-10.0, 10.0] (ТЗ, раздел 7).
inline bool validate_floor_height(float _height)
{
    return std::isfinite(_height)
        && _height >= floor_height_min
        && _height <= floor_height_max;
}

// Конфигурация созданной сцены (ТЗ, 1.2 и раздел 7): высота пола, которую фабрика сцены
// генерирует один раз; в течение жизни сцены значение доступно для чтения и не изменяется.
struct SceneConfig
{
    float       floor_height = 0.0f;     // м, положение плоскости пола по Y

    // Верно, если высота пола конечна и лежит в диапазоне [-10.0, 10.0].
    bool        validate() const { return validate_floor_height(floor_height); }
};

#endif
