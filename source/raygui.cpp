// Реализация RayGUI. Компилируется отдельно от собственного кода, чтобы
// предупреждения сторонней библиотеки не смешивались с предупреждениями
// проекта при сборке с /W4.
#define RAYGUI_IMPLEMENTATION

#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4100 4996 4505)
#endif

#include "raylib/include/raygui.h"

#if defined(_MSC_VER)
#pragma warning(pop)
#endif
