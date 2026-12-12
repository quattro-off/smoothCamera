cmake_minimum_required(VERSION 3.20)

project(SmoothCamera LANGUAGES CXX)

# --- Опции ---------------------------------------------------------------------
# ON  - в Release линковка статической raylib.lib (exe не требует raylib.dll).
#       В Debug линкуется raylibdll.lib + raylib.dll: статическая библиотека
#       собрана с релизным runtime и конфликтует с /MDd (предупреждение LNK4098).
# OFF - линковка raylibdll.lib + копирование raylib.dll к exe во всех конфигурациях.
option(SMOOTHCAMERA_RAYLIB_STATIC "Link static raylib.lib (except Debug) instead of raylib.dll" ON)


add_subdirectory(osgMath)


# Заголовки osgMath рассчитаны на /W3: безымянные объединения (C4201) и
# скрытие членов класса (C4458) в них штатны. Предупреждения подавляются
# только в единицах трансляции, подключающих <osg/...>, код проекта
# остаётся под полным /W4.
if(MSVC)
    set(OSGMATH_WARNING_FLAGS /wd4201 /wd4458)
endif()


# --- Приложение ----------------------------------------------------------------
add_executable(SmoothCamera
    source/main.cpp
    source/LerpPosition.cpp
    source/Scene.cpp
    source/CameraPose.cpp
    source/Character.cpp
    source/PosePanel.cpp
	source/raygui.cpp
)


target_include_directories(SmoothCamera PRIVATE
                     "${CMAKE_CURRENT_SOURCE_DIR}"
                     "${CMAKE_CURRENT_SOURCE_DIR}/raylib/include")

if(MSVC)
    target_compile_options(SmoothCamera PRIVATE /W4 /permissive- /utf-8 ${OSGMATH_WARNING_FLAGS})
endif()

# Математика osg::Matrixd / osg::Vec3d / osg::Quatd, используемая в source/.
# Вместе с библиотекой подтягиваются пути к заголовкам <osg/...>.
target_link_libraries(SmoothCamera PRIVATE osgMath)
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
