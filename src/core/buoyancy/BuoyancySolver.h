#pragma once

#include <span>

#include "../types/BuoyancyTypes.h"
#include "../waves/IWaveGenerator.h"

namespace WaveGen::Buoyancy
{
    BuoyancyResult SolveBuoyancy(const Waves::IWaveGenerator& waves, const BodyState& body, std::span<const Probe> probes,
                                    const BuoyancyParams& params, std::span<ProbeSample> outSamples = {});
}