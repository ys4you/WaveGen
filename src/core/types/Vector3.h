#pragma once
#include <cmath>

namespace WaveGen
{
    struct Vector3
    {
        float x, y, z;
    };

    inline Vector3 operator+(const Vector3& a, const Vector3& b)
    {
        return {a.x + b.x, a.y + b.y, a.z + b.z };
    }

    inline Vector3& operator+=(Vector3& a, const Vector3& b)
    {
        a.x += b.x;
        a.y += b.y;
        a.z += b.z;
        return a;
    }

    inline Vector3 operator-(const Vector3& a, const Vector3& b)
    {
        return {a.x - b.x, a.y - b.y, a.z - b.z };
    }

    inline Vector3 operator*(const Vector3& v, float s)
    {
        return {v.x * s, v.y * s, v.z * s};
    }

    inline Vector3 Cross(const Vector3& a, const Vector3& b)
    {
        return {a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x};
    }

    inline float Dot(const Vector3& a, const Vector3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    inline float Length(const Vector3& v)
    {
        return std::sqrt(Dot(v, v));
    }
}
