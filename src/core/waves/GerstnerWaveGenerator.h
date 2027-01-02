// Gerstner waves, based on:
// https://catlikecoding.com/unity/tutorials/flow/waves/ Yes I know its shaders but it helped quite a bit when I was stuck on visualiozation
// https://developer.nvidia.com/gpugems/gpugems/part-i-natural-effects/chapter-1-effective-water-simulation-physical-models
// https://jaynakum.github.io/blog/5/GerstnerWaves
// The height lookup (Solve) inverts the horizontal displacement with Newton's method.
// https://www.seas.ucla.edu/~vandenbe/133A/lectures/newton.pdf (slides 14.4, 14.31)
// These where profided by claude see chat: https://claude.ai/chat/19bb45b2-418a-4dfa-b0ad-567b11994e96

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

        size_t GetParamCount() const override;
        ParamInfo GetParamInfo(size_t) const override;
        float GetParam(size_t) const override;
        bool SetParam(size_t, float) override;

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
            float wavelength = 10.f; // m
            float choppiness = 0.f;
        };

        struct Evaluation
        {
            Vector3 pos;
            Vector3 tangentX; //change to pos per metre of restX
            Vector3 tangentZ; //change to pos per metre of restZ
        };

        Evaluation Evaluate(float restX, float restZ) const;

        Evaluation Solve(float x, float z) const;

        void Refresh();

        std::vector<Wave> waves_;
        float speedScale_ = 1.f;
        float choppinessScale_ = 1.f;
    };
}

