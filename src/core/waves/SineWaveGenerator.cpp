
#include "SineWaveGenerator.h"

#include <cmath>
#include <numbers>
#include <algorithm>
#include <iterator>

namespace
{
    constexpr float kTwoPi = 2.f * std::numbers::pi_v<float>;

    constexpr float kPi = std::numbers::pi_v<float>;

    constexpr WaveGen::Waves::ParamInfo kParams[]
    {
        {"Amplitude", WaveGen::Waves::ParamType::Float, 0.f, 10.f},
        {"Wavelength", WaveGen::Waves::ParamType::Float, 0.1f, 100.f},
        {"Speed", WaveGen::Waves::ParamType::Float, -20.0f, 20.f},
        {"Direction (deg)", WaveGen::Waves::ParamType::Float, 0.f, 360.f},
    };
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
    const float k = kTwoPi / settings_.wavelength;
    phase_ += std::fmod(phase_ + k * settings_.speed * dt, kTwoPi);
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

    return k * along - phase_;
}

size_t WaveGen::Waves::SineWaveGenerator::GetParamCount() const
{
    return std::size(kParams);
}

WaveGen::Waves::ParamInfo WaveGen::Waves::SineWaveGenerator::GetParamInfo(size_t index) const
{
    return index < std::size(kParams) ? kParams[index] : ParamInfo();
}

float WaveGen::Waves::SineWaveGenerator::GetParam(size_t index) const
{
    switch (index)
    {
        case 0: return settings_.amplitude;
        case 1: return settings_.wavelength;
        case 2: return settings_.speed;
        case 3:
        {
            const float deg = std::atan2(settings_.dirZ, settings_.dirX) * 180.f / kPi;
            return deg < 0.f ? deg + 360.f : deg;
        }
    default: return 0.f;
    }
}

bool WaveGen::Waves::SineWaveGenerator::SetParam(size_t index, float value)
{
    if (index >= std::size(kParams) || !std::isfinite(value))
        return false;

    value = std::clamp(value, kParams[index].min, kParams[index].max);

    switch (index)
    {
        case 0: settings_.amplitude = value; break;
        case 1: settings_.wavelength = value; break;
        case 2: settings_.speed = value; break;
    case 3:
        {
            const float rad = value * kPi / 180.f;
            settings_.dirX = std::cos(rad);
            settings_.dirZ = std::sin(rad);
            break;
        }
    }
    return true;
}



