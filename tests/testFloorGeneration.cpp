// Генерация высоты пола сцены (отрицательная и положительная): сцена получает случайную высоту
// при создании, она воспроизводима по seed и проверяется (ТЗ, 1.2, критерий 27). Тесты самой высоты
// пола - в модуле character (там floor_contact и персонаж), здесь - только то, что принадлежит сцене.

#include "FloorHeight.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

// Генерация высоты пола (ТЗ, 1.2, критерий 27): равномерное распределение на
// [-10.0, 10.0] м, значение всегда конечно; штатный запуск сцены получает
// случайную высоту, а не константу.
TEST(FloorGeneration, RandomHeightIsInRange)
{
    bool    all_equal = true;
    float       lowest = floor_height_max;
    float      highest = floor_height_min;

    for (std::uint32_t seed = 0; seed < 1000; ++seed)
    {
        const float height = random_floor_height(seed);

        EXPECT_TRUE(std::isfinite(height)) << "seed " << seed;
        EXPECT_GE(height, floor_height_min) << "seed " << seed;
        EXPECT_LE(height, floor_height_max) << "seed " << seed;

        if (height != random_floor_height(0))
            all_equal = false;

        lowest = std::min(lowest, height);
        highest = std::max(highest, height);
    }

    // На 1000 семенах охват близок к границам диапазона (ожидание: край - 20/1001 м).
    EXPECT_LE(lowest, -9.0f);
    EXPECT_GE(highest, 9.0f);
    EXPECT_FALSE(all_equal);
}

// Воспроизводимость и валидация (ТЗ, 1.2): один seed - одно значение; проверка
// принимает значения внутри [-10.0, 10.0] и отклоняет всё остальное.
TEST(FloorGeneration, SameSeedAndValidation)
{
    for (const std::uint32_t seed : {0u, 1u, 42u, 123456u, 4294967295u})
    {
        const float height = random_floor_height(seed);
        EXPECT_EQ(height, random_floor_height(seed)) << "seed " << seed;
        EXPECT_TRUE(validate_floor_height(height));
    }

    // Разные семена дают разные высоты: генерация не вырожденная.
    EXPECT_NE(random_floor_height(0), random_floor_height(1));

    // Границы и ноль принимаются (ТЗ, критерий 27: фиксированные -10.0, 0.0, 10.0).
    EXPECT_TRUE(validate_floor_height(-10.0f));
    EXPECT_TRUE(validate_floor_height(0.0f));
    EXPECT_TRUE(validate_floor_height(10.0f));
    EXPECT_TRUE(validate_floor_height(2.5f));

    // За границами и вне конечных чисел - отклоняются.
    EXPECT_FALSE(validate_floor_height(-10.001f));
    EXPECT_FALSE(validate_floor_height(10.001f));
    EXPECT_FALSE(validate_floor_height(std::numeric_limits<float>::quiet_NaN()));
    EXPECT_FALSE(validate_floor_height(std::numeric_limits<float>::infinity()));
    EXPECT_FALSE(validate_floor_height(-std::numeric_limits<float>::infinity()));
}

// Конфигурация сцены (ТЗ, раздел 7): высота пола хранится в SceneConfig и проверяется
// validate() - конечна и в диапазоне [-10.0, 10.0]; по умолчанию это ноль.
TEST(FloorGeneration, SceneConfigValidatesFloorHeight)
{
    SceneConfig config;
    EXPECT_EQ(config.floor_height, 0.0f);
    EXPECT_TRUE(config.validate());

    for (const float height : {-10.0f, -3.75f, 0.0f, 7.25f, 10.0f})
    {
        config.floor_height = height;
        EXPECT_TRUE(config.validate()) << height;
    }

    for (const float height : {-10.001f, 10.001f, std::numeric_limits<float>::quiet_NaN(),
                                std::numeric_limits<float>::infinity()})
    {
        config.floor_height = height;
        EXPECT_FALSE(config.validate()) << height;
    }

    // Высота, сгенерированная фабрикой сцены, всегда даёт верную конфигурацию.
    config.floor_height = random_floor_height(777u);
    EXPECT_TRUE(config.validate());
}

