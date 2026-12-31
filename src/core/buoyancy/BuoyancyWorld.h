#pragma once

#include "core/types/BuoyancyTypes.h"
#include "core/waves/IWaveGenerator.h"
#include "wavegen/wavegen_buoyancy.h"
#include "core/buoyancy/HullSolver.h"

#include <span>
#include <unordered_map>
#include <vector>

namespace WaveGen::Buoyancy
{
    class BuoyancyWorld
    {
    public:
        BuoyancyWorld(Waves::IWaveGenerator& waves, const wavegen_physics_adapter& adapter);

        wavegen_result Register(wavegen_body_handle body, std::span<const Probe> probes, const BuoyancyParams params);

        wavegen_result SetParams(wavegen_body_handle body, const BuoyancyParams& params);

        wavegen_result GetSamples(wavegen_body_handle body, std::span<const ProbeSample>& out) const;

        wavegen_result Unregister(wavegen_body_handle body);

        wavegen_result Step(float dt);

        wavegen_result RegisterHull(wavegen_body_handle body, Hull hull, const BuoyancyParams& params);

        wavegen_result SetDragParams(wavegen_body_handle body, const DragParams& params);

    private:
        struct Entry
        {
            std::vector<Probe> probes;
            BuoyancyParams params{};
            std::vector<ProbeSample> samples;
            Hull hull;
            DragParams dragParams{};
        };

        bool HasValidAdapter() const;

        Waves::IWaveGenerator& waves;
        wavegen_physics_adapter adapter;
        std::unordered_map<wavegen_body_handle, Entry> entries;
    };
}

