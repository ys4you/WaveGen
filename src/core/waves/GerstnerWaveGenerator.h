#pragma once
#include "IWaveGenerator.h"
#include "core/types/Vector3.h"


namespace WaveGen::Waves
{
    class GerstnerWaveGenerator : public IWaveGenerator
    {
        public:
        void Update(float dt) override;

        float GetHeightAt(float x, float z) const override;

        Vector3 GetNormalAt(float x, float z) const override;
    };
}

