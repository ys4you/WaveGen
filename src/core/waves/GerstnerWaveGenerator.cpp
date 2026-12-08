#include "GerstnerWaveGenerator.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
    const float kTwoPi = 2.f * std::numbers::pi_v<float>;
    const float kGravity = 9.81f;
}

WaveGen::Waves::GerstnerWaveGenerator::GerstnerWaveGenerator(const GerstnerSettings& settings)
    : speedScale_(settings.speedScale)
{
    const std::size_t count = std::min(settings.waves.size(), kMaxWaves);
    float steepness = 0.f;

    for (std::size_t i = 0; i < count; ++i)
    {
        const GerstnerWave& in = settings.waves[i];

        Wave wave;
        wave.amplitude = std::max(in.amplitude,0.f);
        wave.k = kTwoPi / std::max(in.wavelength, 0.1f);
        wave.omega = std::sqrt(kGravity * wave.k);
        wave.horizontal = std::clamp(in.choppiness, 0.f, 1.f) * wave.amplitude;

        const float length = std::sqrt(in.dirX * in.dirX + in.dirZ * in.dirZ);
        if (length > 0.f)
        {
            wave.dirX = in.dirX / length;
            wave.dirZ = in.dirZ / length;
        }

        steepness += wave.horizontal * wave.k;
        waves_.push_back(wave);
    }

    //crest fold into loops
    if (steepness > kMaxSteepness)
    {
        const float scale = kMaxSteepness / steepness;

        for (Wave& wave : waves_)
            wave.horizontal *= scale;
    }
}

WaveGen::Vector3 WaveGen::Waves::GerstnerWaveGenerator::DisplacePoint(float restX, float restZ) const
{
    Vector3 pos {restX, 0.f, restZ};

    for (const Wave& wave : waves_)
    {
        const float theta = wave.k * (wave.dirX * restX + wave.dirZ * restZ) - wave.phase;

        pos.x += wave.horizontal * std::cos(theta) * wave.dirX;
        pos.y += wave.amplitude * std::sin(theta);
        pos.z += wave.horizontal * std::cos(theta) * wave.dirZ;
    }
    return pos;
}

void WaveGen::Waves::GerstnerWaveGenerator::Update(float dt)
{
    for (Wave& wave : waves_)
        wave.phase = std::fmod(wave.phase + wave.omega * speedScale_ * dt, kTwoPi);
}

float  WaveGen::Waves::GerstnerWaveGenerator::GetHeightAt(float x, float z) const
{
    return {};
}

WaveGen::Vector3 WaveGen::Waves::GerstnerWaveGenerator::GetNormalAt(float x, float z) const
{
    return {};
}


