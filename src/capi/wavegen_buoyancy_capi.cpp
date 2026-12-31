#include "wavegen_internal.h"
#include "core/buoyancy/BuoyancyWorld.h"
#include "wavegen/wavegen_buoyancy.h"

#include <vector>
#include <utility>

using WaveGen::CApi::guard;

struct wavegen_buoyancy_world
{
    WaveGen::Buoyancy::BuoyancyWorld impl;
};

namespace
{
    WaveGen::Buoyancy::BuoyancyParams ToCore(const wavegen_buoyancy_params& params)
    {
        return
        {
            params.water_density,
            params.gravity,
            params.soft_depth,
            params.damping,
            params.drag
        };
    }
}

wavegen_result wavegen_buoyancy_world_create(wavegen_generator* generator, const wavegen_physics_adapter* adapter, wavegen_buoyancy_world** out_world)
{
    if (!out_world)
        return WAVEGEN_ERR_INVALID_ARG;
    *out_world = nullptr;

    if (!generator || !adapter || adapter->size < sizeof(wavegen_physics_adapter) ||
        !adapter->is_valid || !adapter->read_state || !adapter->apply_force_torque || !adapter->wake)
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result
    {
        *out_world = new wavegen_buoyancy_world({*generator->impl, *adapter});
        return WAVEGEN_OK;
    });
}

void wavegen_buoyancy_world_destroy(wavegen_buoyancy_world* world)
{
    delete world;
}

wavegen_result wavegen_buoyancy_world_register(wavegen_buoyancy_world* world, wavegen_body_handle body,
                                                                const wavegen_probe* probes, size_t probe_count,
                                                                const wavegen_buoyancy_params* params)
{
    if (!world || !probes || probe_count == 0 || !params || params->size < sizeof(wavegen_buoyancy_params))
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result
    {
        std::vector<WaveGen::Buoyancy::Probe> converted;
        converted.reserve(probe_count);

        for (size_t i = 0; i < probe_count; ++i)
        {
            const wavegen_vec3 o = probes[i].local_offset;
            converted.push_back({{o.x,o.y,o.z}, probes[i].volume});
        }

        return world->impl.Register(body, converted, ToCore(*params));
    });
}

wavegen_result wavegen_buoyancy_world_register_hull(wavegen_buoyancy_world* world, wavegen_body_handle body,
                                const wavegen_vec3* vertices, size_t vertex_count,
                                const uint32_t* indices, size_t index_count,
                                const wavegen_buoyancy_params* params)
{
    if (!world || !vertices || vertex_count == 0 || !indices || index_count == 0 ||
        !params || params->size < sizeof(wavegen_buoyancy_params))
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result
    {
       WaveGen::Buoyancy::Hull hull;
        hull.vertices.reserve(vertex_count);

        for (size_t i = 0; i < vertex_count; ++i)
            hull.vertices.push_back({vertices[i].x,vertices[i].y,vertices[i].z});

        hull.indices.assign(indices, indices + index_count);

        return world->impl.RegisterHull(body, std::move(hull), ToCore(*params));
    });
}

wavegen_result wavegen_buoyancy_world_set_params(wavegen_buoyancy_world* world, wavegen_body_handle body,
                                                const wavegen_buoyancy_params* params)
{
    if (!world || !params || params->size < sizeof(wavegen_buoyancy_params))
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result {return world->impl.SetParams(body,ToCore(*params));});
}

wavegen_result wavegen_buoyancy_world_get_probe_samples(const wavegen_buoyancy_world* world,
                   wavegen_body_handle body, wavegen_probe_sample* out_samples, size_t capacity, size_t* out_count)
{
    if (!world || !out_count || (!out_samples && capacity > 0))
        return WAVEGEN_ERR_INVALID_ARG;

    *out_count = 0;

    return guard([&]() -> wavegen_result
    {
        std::span<const WaveGen::Buoyancy::ProbeSample> samples;
        const wavegen_result result = world->impl.GetSamples(body, samples);

        if (result != WAVEGEN_OK)
            return  result;

        *out_count = samples.size();

        if (capacity < samples.size())
            return WAVEGEN_ERR_BUFFER_TOO_SMALL;

        for (int i = 0; i < samples.size(); ++i)
        {
            const WaveGen::Buoyancy::ProbeSample& s = samples[i];
            out_samples[i] =
            {
                {s.position.x, s.position.y, s.position.z},
                s.waterHeight,
                {s.normal.x, s.normal.y, s.normal.z},
                s.submersion
            };
        }

        return WAVEGEN_OK;
    });
}


wavegen_result wavegen_buoyancy_world_unregister(wavegen_buoyancy_world* world, wavegen_body_handle body)
{
    if (!world)
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result {return world->impl.Unregister(body);});
}

wavegen_result wavegen_buoyancy_world_step(wavegen_buoyancy_world* world, float dt)
{
    if (!world)
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result {return world->impl.Step(dt);});
}

wavegen_result wavegen_buoyancy_world_set_drag_params(wavegen_buoyancy_world* world, wavegen_body_handle body,
                                                      const wavegen_drag_params* params)
{
    if (!world || !params || params->size < sizeof(wavegen_drag_params))
        return WAVEGEN_ERR_INVALID_ARG;

    return guard([&]() -> wavegen_result
    {
        return world->impl.SetDragParams(body, {params->pressure_drag, params->skin_friction});
    });
}