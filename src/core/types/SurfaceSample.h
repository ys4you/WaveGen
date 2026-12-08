#pragma once
#include "Vector3.h"

namespace WaveGen
{
    struct SurfaceSample
    {
        float height = 0.f;
        Vector3 normal{0.f, 1.f, 0.f};
    };
}
