#ifndef COLLISION__H_
#define COLLISION__H_

#include <osg/Vec3d>

// Проверка препятствий для камеры (ТЗ, 5.8) на простой геометрии: в осях проекта
// (X - вперёд, Y - вверх, Z - вправо), без raylib. Сфера радиуса _radius идёт по отрезку
// _from - _to. Каждая функция возвращает расстояние от _from до первого касания либо длину
// отрезка, если касания нет: результат всегда в [0, |_to - _from|].

double terrain_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _top, double _radius);

// Пол: плоскость y = 0 в квадрате со стороной _size вокруг начала координат.
double  floor_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius, double _size);

// Вертикальный цилиндр: ось проходит через _axis в плоскости пола, радиус _radius,
// от пола до высоты _height.
double  obstacles_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, const osg::Vec3d& _axis,
                         double _radius, double _height, double _sphere);

#endif
