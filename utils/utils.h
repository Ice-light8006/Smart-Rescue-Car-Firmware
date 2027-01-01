#ifndef UTILS_H
#define UTILS_H
#include <stdio.h>

#define PI 3.1415926f

// 角度转弧度系数
#define DEG_TO_RAD 0.01745329252f

static int Imin(int a, int b)
{
    if (a > b)
    {
        return b;
    }
    else
    {
        return a;
    }
}

static int Imax(int a, int b)
{
    if (a > b)
    {
        return a;
    }
    else
    {
        return b;
    }
}

#endif
