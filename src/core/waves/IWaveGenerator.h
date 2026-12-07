#pragma once

#include "core/types/Vector3.h"

namespace WaveGen::Waves
{
    class IWaveGenerator
    {
    public:
        virtual ~IWaveGenerator() = default;

        virtual void Update(float dt) = 0;

        virtual float GetHeightAt(float x, float z) const = 0;

        virtual Vector3 GetNormalAt(float x, float z) const
        {
            return Vector3(0.f, 1.f, 0.f);
        }


    protected:
    };
}

