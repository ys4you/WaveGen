#pragma once

#include "../../src/core/types/Vector3.h"
#include "../../src/core/waves/IWaveGenerator.h"

namespace WaveGen::Tests
{
    class MockWaveGenerator final : public Waves::IWaveGenerator
    {
    public:
        explicit MockWaveGenerator(float waterHeight = 0.f)
            : waterHeight(waterHeight)
        {

        }

        void Update(float dt) override
        {

        }

        float GetHeightAt(float x, float z) const override
        {
            return waterHeight;
        }

        Vector3 GetNormalAt(float x, float z) const override
        {
            return Vector3(0.f, 1.f, 0.f);
        }

    private:
        float waterHeight = 0.f;
    };
}
