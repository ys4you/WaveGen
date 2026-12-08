#pragma once

#include "IWaveGenerator.h"
#include "core/types/Vector3.h"

#include <cstddef>
#include <vector>

namespace WaveGen::Waves
{
    struct GerstnerWave
    {
        float amplitude = 0.5f; // m
        float wavelength = 10.0f; // m
        float dirX = 1.f;
        float dirZ = 0.f;

        float choppiness = 0.5f; // 0 = sine shape, 1 = sharpest crests
    };

    struct GerstnerSettings
    {
        std::vector<GerstnerWave> waves{GerstnerWave{}};
        float speedScale = 1.f;
    };

    class GerstnerWaveGenerator : public IWaveGenerator
    {
        public:
        void Update(float dt) override;

        float GetHeightAt(float x, float z) const override;

        Vector3 GetNormalAt(float x, float z) const override;

        explicit GerstnerWaveGenerator(const GerstnerSettings& settings);

        WaveGen::Vector3 DisplacePoint(float restX, float restZ) const;

        static constexpr std::size_t kMaxWaves = 8;

        static constexpr float kMaxSteepness = 0.9f;

    private:

        struct Wave
        {
            float amplitude = 0.f; // m
            float horizontal = 0.f; // sideways movement, m
            float k = 0.f; //wave number, 2Pi / wavelength
            float omega = 0.f; // angular speed, rad/s
            float dirX = 1.f;
            float dirZ = 0.f;
            float phase = 0.f; //advances in Update
        };

        std::vector<Wave> waves_;
        float speedScale_ = 1.f;
    };
}

