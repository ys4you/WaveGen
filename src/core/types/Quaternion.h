#pragma once
#include "Vector3.h"

namespace WaveGen
{
    struct Quaternion
    {
        float x = 0.f, y = 0.f, z= 0.f;
        float w = 1.f;
    };

    inline Vector3 Rotate(const Quaternion& q, const Vector3& v)
    {
        const Vector3 u{q.x, q.y, q.z};
        const Vector3 t = Cross(u,v) * 2.f;
        return v + t * q.w + Cross(u, t);
    }
}

