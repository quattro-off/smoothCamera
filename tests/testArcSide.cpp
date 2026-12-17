// Выбор стороны дуги-обхода (ТЗ, 5.3) по правилу азимута: A_t - горизонтальное направление
// взгляда из позы глаз, A_d - горизонтальное направление от текущей позиции камеры к точке
// глаз (направление, куда едет камера). Сторона - знак Y векторного произведения A_t x A_d:
// +1 изгиб вдоль локальной правой оси камеры, -1 против неё. Для сонаправленных векторов
// бокового сигнала нет - выбрана стабильная сторона (+1). Сравнение зазоров до расширенного
// AABB отложено (задача на паузе) и здесь не проверяется.

#include "CameraRig.h"

#include <gtest/gtest.h>

TEST(ArcSide, SignOfCrossProductY)
{
    // A_t вдоль +X, A_d уходит в +Z: cross.y = a_t.z*a_d.x - a_t.x*a_d.z = -1, сторона -1.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(0.0, 0.0, 1.0)), -1);

    // A_d уходит в -Z: cross.y > 0, сторона +1.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(0.0, 0.0, -1.0)), 1);
}

TEST(ArcSide, BulgeTowardLookSide)
{
    // Камера позади персонажа и смотрит вдоль +X (правая ось - +Z). Персонаж смотрит в свою
    // правую сторону (+Z): дуга изгибается туда же (+1); в левую (-Z) - против (+Z), сторона -1.
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.0, 0.0, 1.0), osg::Vec3d(3.0, 0.0, 0.0)), 1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.0, 0.0, -1.0), osg::Vec3d(3.0, 0.0, 0.0)), -1);
}

TEST(ArcSide, ParallelKeepsStableSide)
{
    // Сонаправленные и антипараллельные векторы: cross.y == 0, бокового сигнала нет,
    // выбрана стабильная сторона (+1). Антипараллельный случай отсекается в place()
    // проверкой dot > 0, но функция на нём не падает.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(4.0, 0.0, 0.0)), 1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(-4.0, 0.0, 0.0)), 1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.0, 0.0, 1.0), osg::Vec3d(0.0, 0.0, -3.0)), 1);
}

TEST(ArcSide, SignIsScaleInvariant)
{
    // Знак зависит только от направления, не от длины: нормировка векторов не нужна.
    EXPECT_EQ(select_arc_side(osg::Vec3d(2.0, 0.0, 5.0), osg::Vec3d(0.0, 0.0, 7.0)), -1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.4, 0.0, 1.0), osg::Vec3d(0.0, 0.0, 1.4)), -1);
}

TEST(ArcSide, AntisymmetricForNonParallel)
{
    // Перестановка векторов меняет знак стороны.
    const osg::Vec3d a(1.0, 0.0, 2.0);
    const osg::Vec3d b(3.0, 0.0, -1.0);
    EXPECT_EQ(select_arc_side(a, b), -select_arc_side(b, a));
}

TEST(ArcSide, YComponentDoesNotAffectSide)
{
    // В cross.y составляющие Y не входят: сторона от них не зависит. Но для проверки
    // dot > 0 в place() оба вектора предварительно обнуляются по Y - там вертикальная
    // составляющая сбивает знак.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.7, 0.0), osg::Vec3d(0.0, 0.0, 1.0)),
              select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(0.0, 0.0, 1.0)));
}
