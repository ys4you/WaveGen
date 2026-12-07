#pragma once
#include "IWaveGenerator.h"

namespace WaveGen::Waves
{
    struct SineSettings
    {
        float amplitude = 1.f;
        float wavelength = 10.f;
        float speed = 1.f;
        float dirX = 1.f;
        float dirZ = 0.f;
    };

    class SineWaveGenerator : public IWaveGenerator
    {
    public:
        explicit SineWaveGenerator(const SineSettings settings);

        void Update(float dt) override;

        float GetHeightAt(float x, float z) const override;

        Vector3 GetNormalAt(float x, float z) const override;

        size_t GetParamCount() const override;
        ParamInfo GetParamInfo(size_t index) const override;
        float GetParam(size_t index) const override;
        bool SetParam(size_t index, float value) override;

    private:

        float Phase(float x, float z) const;
        SineSettings settings_;
        float phase_ = 0.f;
    };
}

