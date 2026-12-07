
#include "SineWaveGenerator.h"

#include <cmath>
#include <numbers>

namespace
{
    constexpr float kTwoPi = 2.f * std::numbers::pi_v<float>;
}

WaveGen::Waves::SineWaveGenerator::SineWaveGenerator(const SineSettings settings)
    : settings_(settings)
{
    const float length = std::sqrt(settings_.dirX * settings_.dirX + settings_.dirZ * settings_.dirZ);

    if (length > 0.f)
    {
        settings_.dirX /= length;
        settings_.dirZ /= length;
    }
    else
    {
        settings_.dirX = 1.f;
        settings_.dirZ = 0.f;
    }
}

void WaveGen::Waves::SineWaveGenerator::Update(float dt)
{
    time_ += dt;
}

float WaveGen::Waves::SineWaveGenerator::GetHeightAt(float x, float z) const
{
    return settings_.amplitude * std::sin(Phase(x, z));
}

WaveGen::Vector3 WaveGen::Waves::SineWaveGenerator::GetNormalAt(float x, float z) const
{
    const float k = kTwoPi / settings_.wavelength;
    const float slope = settings_.amplitude * k * std::cos(Phase(x, z));

    const float nx = -slope * settings_.dirX;
    const float nz = -slope * settings_.dirZ;

    const float length = std::sqrt(nx * nx + 1.f + nz * nz);

    return {nx / length,1.f / length,nz / length};
}

float WaveGen::Waves::SineWaveGenerator::Phase(float x, float z) const
{
    const float k = kTwoPi / settings_.wavelength;
    const float along = settings_.dirX * x + settings_.dirZ * z;

    return k * (along - settings_.speed * time_);
}
