#include "core/buoyancy/BuoyancyWorld.h"

#include "core/buoyancy/BuoyancySolver.h"

#include <cmath>

namespace WaveGen::Buoyancy
{
    BuoyancyWorld::BuoyancyWorld(Waves::IWaveGenerator& waves, const wavegen_physics_adapter& adapter)
        : waves(waves), adapter(adapter)
    {
    }

    wavegen_result BuoyancyWorld::Register(wavegen_body_handle body, std::span<const Probe> probes, const BuoyancyParams params)
    {
        if (!HasValidAdapter() || probes.empty() || !(params.softDepth > 0.f))
            return WAVEGEN_ERR_INVALID_ARG;

        if (adapter.is_valid(adapter.user_data, body) == 0)
            return WAVEGEN_ERR_INVALID_ARG;

        entries[body] = Entry{{probes.begin(), probes.end()}, params, {}};
        return WAVEGEN_OK;
    }

    wavegen_result BuoyancyWorld::SetParams(wavegen_body_handle body, const BuoyancyParams& params)
    {
        const auto it = entries.find(body);

        if (it == entries.end() || !(params.softDepth > 0.f))
            return WAVEGEN_ERR_INVALID_ARG;

        it->second.params = params;
        return WAVEGEN_OK;
    }

    wavegen_result BuoyancyWorld::GetSamples(wavegen_body_handle body, std::span<const ProbeSample>& out) const
    {
        const auto it = entries.find(body);

        if (it == entries.end())
            return WAVEGEN_ERR_INVALID_ARG;

        out = it->second.samples;
        return WAVEGEN_OK;
    }

    wavegen_result BuoyancyWorld::Unregister(wavegen_body_handle body)
    {
        return entries.erase(body) > 0 ? WAVEGEN_OK : WAVEGEN_ERR_INVALID_ARG;
    }

    wavegen_result BuoyancyWorld::Step(float dt)
    {
        if (!HasValidAdapter() || !std::isfinite(dt) || dt < 0.f)
            return WAVEGEN_ERR_INVALID_ARG;

        waves.Update(dt);

        for (auto& [handle, entry] : entries)
        {
            entry.samples.clear(); //skipped bodies should not kep old samples.

            if (adapter.is_valid(adapter.user_data, handle) == 0)
                continue;

            wavegen_body_state state{sizeof(state)};

            if (adapter.read_state(adapter.user_data, handle, &state) != WAVEGEN_OK)
                continue;

            const BodyState body
            {
                {state.center_of_mass.x, state.center_of_mass.y, state.center_of_mass.z},
                {state.rotation.x, state.rotation.y, state.rotation.z, state.rotation.w},
                {state.linear_velocity.x,state.linear_velocity.y,state.linear_velocity.z},
                {state.angular_velocity.x, state.angular_velocity.y, state.angular_velocity.z}
            };

            BuoyancyResult result;

            if (!entry.hull.indices.empty())
            {
                result = SolveHull(waves, body, entry.hull, entry.params, entry.dragParams);
            }
            else
            {
                entry.samples.resize(entry.probes.size());
                result = SolveBuoyancy(waves, body, entry.probes, entry.params, entry.samples);
            }

            const wavegen_vec3 force{result.force.x, result.force.y, result.force.z};
            const wavegen_vec3 torque{result.torque.x, result.torque.y, result.torque.z};

            if (adapter.wake(adapter.user_data, handle) != WAVEGEN_OK)
                continue;

            adapter.apply_force_torque(adapter.user_data, handle, &force, &torque);
        }

        return WAVEGEN_OK;
    }

    wavegen_result BuoyancyWorld::RegisterHull(wavegen_body_handle body, Hull hull, const BuoyancyParams& params)
    {
        if (!HasValidAdapter() || !IsValidHull(hull))
            return WAVEGEN_ERR_INVALID_ARG;

        if (!std::isfinite(params.waterDensity) || !std::isfinite(params.gravity) ||
            !std::isfinite(params.damping) || !std::isfinite(params.drag))
            return WAVEGEN_ERR_INVALID_ARG;

        if (adapter.is_valid(adapter.user_data, body) == 0)
            return WAVEGEN_ERR_INVALID_ARG;

        Entry entry;
        entry. params = params;
        entry.hull = std::move(hull);
        entries[body] = std::move(entry);
        return WAVEGEN_OK;
    }

    wavegen_result BuoyancyWorld::SetDragParams(wavegen_body_handle body, const DragParams& params)
    {
        const auto it = entries.find(body);

        if (it == entries.end() || it->second.hull.indices.empty())
            return WAVEGEN_ERR_INVALID_ARG;

        if (!std::isfinite(params.pressureDrag) || !std::isfinite(params.skinFriction)
            || params.pressureDrag < 0.f || params.skinFriction < 0.f)
            return WAVEGEN_ERR_INVALID_ARG;

        it->second.dragParams = params;
        return WAVEGEN_OK;
    }

    bool BuoyancyWorld::HasValidAdapter() const
    {
        return adapter.size >= sizeof(wavegen_physics_adapter) && adapter.is_valid && adapter.read_state &&
                                adapter.apply_force_torque && adapter.wake;
    }
}
