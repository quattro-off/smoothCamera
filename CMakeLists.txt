cmake_minimum_required(VERSION 3.20)

project(SmoothCamera LANGUAGES CXX)

# --- Опции ---------------------------------------------------------------------
# ON  - в Release линковка статической raylib.lib (exe не требует raylib.dll).
#       В Debug линкуется raylibdll.lib + raylib.dll: статическая библиотека
#       собрана с релизным runtime и конфликтует с /MDd (предупреждение LNK4098).
# OFF - линковка raylibdll.lib + копирование raylib.dll к exe во всех конфигурациях.
option(SMOOTHCAMERA_RAYLIB_STATIC "Link static raylib.lib (except Debug) instead of raylib.dll" ON)
# ON  - строить цель SmoothCamera_tests (Google Test) и регистрировать её в CTest.
# OFF - только приложение.
option(SMOOTHCAMERA_BUILD_TESTS "Build the SmoothCamera_tests console target" ON)


add_subdirectory(osgMath)


# Заголовки osgMath рассчитаны на /W3: безымянные объединения (C4201) и
# скрытие членов класса (C4458) в них штатны. Предупреждения подавляются
# только в единицах трансляции, подключающих <osg/...>, код проекта
# остаётся под полным /W4.
if(MSVC)
    set(OSGMATH_WARNING_FLAGS /wd4201 /wd4458)
endif()


# --- Модуль персонажа и камеры ------------------------------------------------
# Сабмодуль character (github.com/quattro-off/character): персонаж, оружие, решатель камеры
# и фасад Player, без raylib и ввода (ТЗ, 5.1 и А-2 - А-4). Оси проекта и углы Эйлера - из osgMath,
# поэтому добавляется после него. Цели: character_core и, вместе с тестами, character_tests.
add_subdirectory(character)


# --- Тесты ---------------------------------------------------------------------
if(SMOOTHCAMERA_BUILD_TESTS)
    enable_testing()

    # Google Test: релиз v1.18.0 скачивается при первой конфигурации и
    # кэшируется в build/_deps; после чистой сборки сеть нужна один раз.
    include(FetchContent)
    if(POLICY CMP0135)
        # Времена файлов распакованного архива - момент распаковки (иначе CMake 3.24+
        # предупреждает при каждой конфигурации).
        cmake_policy(SET CMP0135 NEW)
    endif()
    set(gtest_force_shared_crt ON CACHE INTERNAL "" FORCE)   # тот же рантайм, что у проекта (/MDd, /MD)
    set(BUILD_GMOCK OFF CACHE INTERNAL "" FORCE)
    set(INSTALL_GTEST OFF CACHE INTERNAL "" FORCE)
    FetchContent_Declare(googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
    )
    FetchContent_MakeAvailable(googletest)

    # Тесты приложения: то, что осталось вне модуля character (его тесты - цель character_tests).
    add_executable(SmoothCamera_tests
        tests/testMain.cpp
        # Генерация высоты пола сцены (ТЗ, 1.2).
        tests/testFloorGeneration.cpp
    )

    # FloorHeight.h лежит в source/.
    target_include_directories(SmoothCamera_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/source")
    target_link_libraries(SmoothCamera_tests PRIVATE GTest::gtest)

    if(MSVC)
        target_compile_options(SmoothCamera_tests PRIVATE /W4 /permissive- /utf-8 ${OSGMATH_WARNING_FLAGS})
    endif()

    add_test(NAME SmoothCamera_tests COMMAND SmoothCamera_tests)
endif()


# --- Приложение ----------------------------------------------------------------
add_executable(SmoothCamera
    source/main.cpp
    source/Scene.cpp
    source/CameraPose.cpp
    source/PartDraw.cpp
    source/CharacterDraw.cpp
    source/WeaponModelDraw.cpp
    source/PosePanel.cpp
    source/CameraStatus.cpp
	source/raygui.cpp
)


target_include_directories(SmoothCamera PRIVATE
                     "${CMAKE_CURRENT_SOURCE_DIR}"
                     "${CMAKE_CURRENT_SOURCE_DIR}/raylib/include")

if(MSVC)
    target_compile_options(SmoothCamera PRIVATE /W4 /permissive- /utf-8 ${OSGMATH_WARNING_FLAGS})
endif()

# Модуль персонажа и камеры: вместе с ним приходят osgMath (osg::Matrixd / osg::Vec3d / osg::Quatd)
# и пути к заголовкам <osg/...>.
target_link_libraries(SmoothCamera PRIVATE character_core)
target_compile_features(SmoothCamera PRIVATE cxx_std_23)

# --- raylib --------------------------------------------------------------------
# Библиотеки в raylib/lib собраны только под x64.
if(MSVC AND NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(FATAL_ERROR "raylib/lib содержит только x64-библиотеки: настройте сборку под x64 (пресет msvc-x64)")
endif()

if(SMOOTHCAMERA_RAYLIB_STATIC)
    target_link_libraries(SmoothCamera PRIVATE
        "$<IF:$<CONFIG:Debug>,${CMAKE_CURRENT_SOURCE_DIR}/raylib/lib/raylibdll.lib,${CMAKE_CURRENT_SOURCE_DIR}/raylib/lib/raylib.lib>"
        # системные библиотеки, которые требуются статической raylib
        # (в Debug, где линкуется DLL, не используются и игнорируются)
        winmm opengl32 gdi32 shell32 user32 imm32
    )
else()
    target_link_libraries(SmoothCamera PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/raylib/lib/raylibdll.lib"
    )
endif()

# raylib.dll нужна Debug-конфигурации при статическом варианте
# и всегда при динамическом.
add_custom_command(TARGET SmoothCamera POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/raylib/lib/raylib.dll"
            "$<TARGET_FILE_DIR:SmoothCamera>"
    COMMENT "Copying raylib.dll"
)
