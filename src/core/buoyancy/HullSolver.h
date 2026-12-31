#pragma once

#include "../types/BuoyancyTypes.h"
#include "../waves/IWaveGenerator.h"

namespace WaveGen::Buoyancy
{
    bool IsValidHull(const Hull& hull);

    BuoyancyResult SolveHull(const Waves::IWaveGenerator& waves, const BodyState& body, const Hull& hull,
                            const BuoyancyParams& params, const DragParams& dragParams = {});

}