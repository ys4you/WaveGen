#include "GerstnerWaveGenerator.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <iterator>

namespace
{
    const float kTwoPi = 2.f * std::numbers::pi_v<float>;
    const float kGravity = 9.81f;

    const int kMaxIterations = 16;
    const float kTolerance = 0.0001f; // m

    const float kPi = std::numbers::pi_v<float>;

    using WaveGen::Waves::ParamInfo;
    using WaveGen::Waves::ParamType;

    enum WaveParam : std::size_t
    {
        kAmplitude,
        kWavelength,
        kDirection,
        kChoppiness,
        kParamsPerWave
    };

    constexpr ParamInfo kSpeedParam {"Speed scale", ParamType::Float, -5.f, 5.f};

    // min and max for each setting, same order as WaveParam
    constexpr ParamInfo kWaveRanges[kParamsPerWave]
    {
        {"", ParamType::Float, 0.f, 5.f},    // amplitude
        {"", ParamType::Float, 1.f, 100.f},  // wavelength
        {"", ParamType::Float, 0.f, 360.f},  // direction
        {"", ParamType::Float, 0.f, 1.f},    // choppiness
    };

    constexpr const char* kWaveNames[WaveGen::Waves::GerstnerWaveGenerator::kMaxWaves][kParamsPerWave]
    {
        {"Wave 1 Amplitude", "Wave 1 Wavelength", "Wave 1 Direction (deg)", "Wave 1 Choppiness"},
        {"Wave 2 Amplitude", "Wave 2 Wavelength", "Wave 2 Direction (deg)", "Wave 2 Choppiness"},
        {"Wave 3 Amplitude", "Wave 3 Wavelength", "Wave 3 Direction (deg)", "Wave 3 Choppiness"},
        {"Wave 4 Amplitude", "Wave 4 Wavelength", "Wave 4 Direction (deg)", "Wave 4 Choppiness"},
        {"Wave 5 Amplitude", "Wave 5 Wavelength", "Wave 5 Direction (deg)", "Wave 5 Choppiness"},
        {"Wave 6 Amplitude", "Wave 6 Wavelength", "Wave 6 Direction (deg)", "Wave 6 Choppiness"},
        {"Wave 7 Amplitude", "Wave 7 Wavelength", "Wave 7 Direction (deg)", "Wave 7 Choppiness"},
        {"Wave 8 Amplitude", "Wave 8 Wavelength", "Wave 8 Direction (deg)", "Wave 8 Choppiness"},
    };
}

WaveGen::Waves::GerstnerWaveGenerator::GerstnerWaveGenerator(const GerstnerSettings& settings)
    : speedScale_(settings.speedScale)
{
    const std::size_t count = std::min(settings.waves.size(), kMaxWaves);

    for (std::size_t i = 0; i < count; ++i)
    {
        const GerstnerWave& in = settings.waves[i];

        Wave wave;
        wave.amplitude = std::max(in.amplitude, 0.f);
        wave.wavelength = std::max(in.wavelength, 0.1f);
        wave.choppiness = std::clamp(in.choppiness, 0.f, 1.f);

        const float length = std::sqrt(in.dirX * in.dirX + in.dirZ * in.dirZ);
        if (length > 0.f)
        {
            wave.dirX = in.dirX / length;
            wave.dirZ = in.dirZ / length;
        }

        waves_.push_back(wave);
    }

    Refresh();
}

void WaveGen::Waves::GerstnerWaveGenerator::Refresh()
{
    float steepness = 0.f;

    for (Wave& wave : waves_)
    {
        wave.k = kTwoPi / wave.wavelength;
        wave.omega = std::sqrt(kGravity * wave.k);
        wave.horizontal = wave.choppiness * wave.amplitude;
        steepness += wave.horizontal * wave.k;
    }

    //crest fold into loops
    choppinessScale_ = steepness > kMaxSteepness ? kMaxSteepness / steepness : 1.f;

    for (Wave& wave : waves_)
        wave.horizontal *= choppinessScale_;
}

size_t WaveGen::Waves::GerstnerWaveGenerator::GetParamCount() const
{
    return 1 + waves_.size() * kParamsPerWave;
}

WaveGen::Waves::ParamInfo WaveGen::Waves::GerstnerWaveGenerator::GetParamInfo(size_t index) const
{
    if (index >= GetParamCount())
        return {};
    if (index == 0)
        return kSpeedParam;

    const size_t wave = (index - 1) / kParamsPerWave;
    const size_t setting = (index - 1) % kParamsPerWave;

    ParamInfo info = kWaveRanges[setting];
    info.name = kWaveNames[wave][setting];
    return info;
}

float WaveGen::Waves::GerstnerWaveGenerator::GetParam(size_t index) const
{
    if (index >= GetParamCount())
        return 0.f;
    if (index == 0)
        return speedScale_;

    const Wave& wave = waves_[(index - 1) / kParamsPerWave];

    switch ((index - 1) % kParamsPerWave)
    {
        case kAmplitude: return wave.amplitude;
        case kWavelength: return wave.wavelength;
        case kDirection:
        {
            const float deg = std::atan2(wave.dirZ, wave.dirX) * 180.f / kPi;
            return deg < 0.f ? deg + 360.f : deg;
        }
        case kChoppiness: return wave.choppiness * choppinessScale_; // value in use
        default: return 0.f;
    }
}

bool WaveGen::Waves::GerstnerWaveGenerator::SetParam(size_t index, float value)
{
    if (index >= GetParamCount() || !std::isfinite(value))
        return false;

    const ParamInfo info = GetParamInfo(index);
    value = std::clamp(value, info.min, info.max);

    if (index == 0)
    {
        speedScale_ = value;
        return true;
    }

    Wave& wave = waves_[(index - 1) / kParamsPerWave];

    switch ((index - 1) % kParamsPerWave)
    {
        case kAmplitude: wave.amplitude = value; break;
        case kWavelength: wave.wavelength = value; break;
        case kDirection:
        {
            const float rad = value * kPi / 180.f;
            wave.dirX = std::cos(rad);
            wave.dirZ = std::sin(rad);
            break;
        }
        case kChoppiness: wave.choppiness = value; break;
        default: return false;
    }

    Refresh();
    return true;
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

WaveGen::Waves::GerstnerWaveGenerator::Evaluation WaveGen::Waves::GerstnerWaveGenerator::Evaluate(float restX,
    float restZ) const
{
    Evaluation out{{restX, 0.f, restZ}, {1.f, 0.f, 0.f}, {0.f, 0.f, 1.f}};

    for (const Wave& wave : waves_)
    {
        const float theta = wave.k * (wave.dirX * restX + wave.dirZ * restZ) - wave.phase;
        const float s = std::sin(theta);
        const float c = std::cos(theta);

        out.pos.x += wave.horizontal * wave.dirX * c;
        out.pos.y += wave.amplitude * s;
        out.pos.z += wave.horizontal * wave.dirZ * c;

        const float squeeze = wave.horizontal * wave.k * s;
        const float slope = wave.amplitude * wave.k * c;

        out.tangentX.x -= squeeze * wave.dirX * wave.dirX;
        out.tangentX.y += slope * wave.dirX;
        out.tangentX.z -= squeeze * wave.dirX * wave.dirZ;

        out.tangentZ.x -= squeeze * wave.dirX * wave.dirZ;
        out.tangentZ.y += slope * wave.dirZ;
        out.tangentZ.z -= squeeze * wave.dirZ * wave.dirZ;
    }

    return out;
}

WaveGen::Waves::GerstnerWaveGenerator::Evaluation WaveGen::Waves::GerstnerWaveGenerator::Solve(float x, float z) const
{
    float restX = x;
    float restZ = z;
    float step = 1.f;

    Evaluation best = Evaluate(restX, restZ);
    float errorX = best.pos.x - x;
    float errorZ = best.pos.z - z;

    for (int i = 0; i < kMaxIterations; ++i)
    {
        const float error = errorX * errorX + errorZ * errorZ;
        if (error <= kTolerance * kTolerance)
            break;

        const float a = best.tangentX.x;
        const float b = best.tangentZ.x;
        const float d = best.tangentZ.z;
        const float det = a * d - b * b;

        const float nextX = restX - step * (d * errorX - b * errorZ) / det;
        const float nextZ = restZ - step * (a * errorZ - b * errorX) / det;

        const Evaluation next = Evaluate(nextX, nextZ);
        const float nextErrorX = next.pos.x - x;
        const float nextErrorZ = next.pos.z - z;

        if (nextErrorX * nextErrorX + nextErrorZ * nextErrorZ < error)
        {
            restX = nextX;
            restZ = nextZ;
            best = next;
            errorX = nextErrorX;
            errorZ = nextErrorZ;
            step = 1.f;
        }
        else
        {
            step *= 0.5f; //overshot sharp crest, trying smaller
        }
    }

    return best;
}

void WaveGen::Waves::GerstnerWaveGenerator::Update(float dt)
{
    for (Wave& wave : waves_)
        wave.phase = std::fmod(wave.phase + wave.omega * speedScale_ * dt, kTwoPi);
}

float  WaveGen::Waves::GerstnerWaveGenerator::GetHeightAt(float x, float z) const
{
    return Solve(x,z).pos.y;
}

WaveGen::Vector3 WaveGen::Waves::GerstnerWaveGenerator::GetNormalAt(float x, float z) const
{
    const Evaluation surface = Solve(x,z);
    const Vector3 n = Cross(surface.tangentZ, surface.tangentX);
    const float lenght = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);

    return {n.x / lenght, n.y / lenght, n.z / lenght};}


