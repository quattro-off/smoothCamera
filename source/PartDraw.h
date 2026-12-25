#ifndef PART_DRAW__H_
#define PART_DRAW__H_

#include <osg/Matrixd>
#include <osg/Vec3d>

#include "raylib.h"

// Рисует часть модели - параллелепипед. Центр и размеры - в пикселях скина, в осях рамки
// (X - вперёд, Y - вверх, Z - вправо), _frame - матрица рамки в осях мира: в строках поворота -
// оси рамки, в переносе - её начало. Грани затенены как у моделей в Minecraft: верх светлый,
// низ тёмный, перед и зад светлее боков. Вызывается между BeginMode3D и EndMode3D.
void        draw_part(const osg::Matrixd& _frame, const osg::Vec3d& _center, const osg::Vec3d& _size, Color _color);

#endif
