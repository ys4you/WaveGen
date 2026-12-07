#pragma once

#include "../types/BuoyancyTypes.h"
#include "../waves/IWaveGenerator.h"

namespace WaveGen::Buoyancy
{
    SurfaceSample SampleSurface(const Waves::IWaveGenerator& waves, float x, float z);
}