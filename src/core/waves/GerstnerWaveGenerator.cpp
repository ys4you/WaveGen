#include "GerstnerWaveGenerator.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
    const float kTwoPi = 2.f * std::numbers::pi_v<float>;
    const float kGravity = 9.81f;

    const int kMaxIterations = 16;
    const float kTolerance = 0.0001f; // m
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


