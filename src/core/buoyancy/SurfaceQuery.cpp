#include "SurfaceQuery.h"

namespace WaveGen::Buoyancy
{
    SurfaceSample SampleSurface(const Waves::IWaveGenerator& waves, float x, float z)
    {
        SurfaceSample sample;
        sample.height = waves.GetHeightAt(x,z);
        sample.normal = waves.GetNormalAt(x,z);
        return sample;
    }
}
