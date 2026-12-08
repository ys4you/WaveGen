#include <cmath>

#include "wavegen/wavegen.h"

#include "core/waves/IWaveGenerator.h"
#include "core/waves/SineWaveGenerator.h"
#include "core/waves/GerstnerWaveGenerator.h"

#include "wavegen_internal.h"

#include <memory>
#include <algorithm>
#include <cmath>
#include <cstddef>

wavegen_result wavegen_create(const wavegen_desc* desc, wavegen_generator** out_generator)
{
    if (!desc || !out_generator)
    {
        return WAVEGEN_ERR_INVALID_ARG;
    }
    *out_generator = nullptr; //failed call never leaves holding mem

    return WaveGen::CApi::guard([&]() -> wavegen_result
    {
       std::unique_ptr<WaveGen::Waves::IWaveGenerator> impl;

        if (desc->size < offsetof(wavegen_desc, params))
            return WAVEGEN_ERR_INVALID_ARG;

        switch (desc->type)
        {
        case WAVEGEN_TYPE_SINE:
            {
                const wavegen_sine_desc& s = desc->params.sine;
                const bool has_direction = (s.direction.x != 0.f) || (s.direction.z != 0.f);

                if (!(s.wavelength > 0.f) || !has_direction)
                {
                    return WAVEGEN_ERR_INVALID_ARG;
                }

                WaveGen::Waves::SineSettings settings;
                settings.amplitude  = s.amplitude;
                settings.wavelength = s.wavelength;
                settings.speed      = s.speed;
                settings.dirX       = s.direction.x;
                settings.dirZ       = s.direction.z;

                impl = std::make_unique<WaveGen::Waves::SineWaveGenerator>(settings);
                break;
            }
        case WAVEGEN_TYPE_GERSTNER:
            {
                if (desc->size < offsetof(wavegen_desc, params) + sizeof(wavegen_gerstner_desc))
                    return WAVEGEN_ERR_INVALID_ARG;

                const wavegen_gerstner_desc& g = desc->params.gerstner;

                if (!g.waves || g.wave_count == 0 || g.wave_count > WAVEGEN_MAX_GERSTNER_WAVES || !std::isfinite(g.speed_scale))
                    return WAVEGEN_ERR_INVALID_ARG;

                WaveGen::Waves::GerstnerSettings settings;
                settings.speedScale = g.speed_scale;
                
                settings.waves.clear();
                settings.waves.reserve(g.wave_count);

                for (uint32_t i = 0; i < g.wave_count; i++)
                {
                    const wavegen_gerstner_wave& w = g.waves[i];

                    if (!std::isfinite(w.amplitude) ||
                        !std::isfinite(w.wavelength) ||
                        !std::isfinite(w.direction.x) ||
                        !std::isfinite(w.direction.z) ||
                        !std::isfinite(w.choppiness) ||
                        !(w.wavelength > 0.f) ||
                        (w.direction.x == 0.f && w.direction.z == 0.f))
                            return WAVEGEN_ERR_INVALID_ARG;

                    WaveGen::Waves::GerstnerWave wave;
                    wave.amplitude = w.amplitude;
                    wave.wavelength = w.wavelength;
                    wave.dirX = w.direction.x;
                    wave.dirZ = w.direction.z;
                    wave.choppiness = w.choppiness;

                    settings.waves.push_back(wave);
                }

                impl = std::make_unique<WaveGen::Waves::GerstnerWaveGenerator>(settings);
                break;
            }
            default:
            return WAVEGEN_ERR_INVALID_ARG; //type unknown
        }

        auto generator = std::make_unique<wavegen_generator>();
        generator->impl = std::move(impl);
        *out_generator = generator.release(); //ownership moves to user
        return WAVEGEN_OK;
    });
}

void wavegen_generator_destroy(wavegen_generator* generator)
{
    delete generator;
}

wavegen_result wavegen_generator_update(wavegen_generator* generator, float dt)
{
    if (!generator || !std::isfinite(dt) || dt < 0.f)
    {
        return WAVEGEN_ERR_INVALID_ARG;
    }

    return WaveGen::CApi::guard([&] () -> wavegen_result
    {
        generator->impl->Update(dt);
        return WAVEGEN_OK;
    });
}

const char* wavegen_result_string(wavegen_result result)
{
    switch (result)
    {
    case WAVEGEN_OK: return "ok";
    case WAVEGEN_ERR_INVALID_ARG: return "invalid argument";
    case WAVEGEN_ERR_OUT_OF_MEMORY: return "out of memory";
    case WAVEGEN_ERR_BUFFER_TOO_SMALL: return "buffer to smal";
    default: return "unknown error";
    }
}

wavegen_result wavegen_sample_points(const wavegen_generator* generator, const wavegen_xz* points, size_t count, const wavegen_sample_buffers* out)
{
    if (!generator || !out || (!points && count > 0))
        return WAVEGEN_ERR_INVALID_ARG;

    return WaveGen::CApi::guard([&]() -> wavegen_result
    {
        for (size_t i = 0; i < count; i++)
        {
            if (out->height)
                out->height[i] = generator->impl->GetHeightAt(
                    points[i].x, points[i].z);

            if (out->normals)
            {
                const WaveGen::Vector3 n = generator->impl->GetNormalAt(
                    points[i].x, points[i].z);

                out->normals[i] = wavegen_vec3{n.x, n.y, n.z};
            }
        }

        return WAVEGEN_OK;
    });
}

wavegen_result wavegen_sample_grid(const wavegen_generator* generator, const wavegen_grid_desc* grid, const wavegen_sample_buffers* out, size_t out_capacity)
{
    if (!generator || !grid || !out || !(grid->spacing > 0.f))
        return WAVEGEN_ERR_INVALID_ARG;

    const uint64_t total = static_cast<uint64_t>(grid->cols) * grid->rows;
    if (total > out_capacity)
        return WAVEGEN_ERR_BUFFER_TOO_SMALL;

    return WaveGen::CApi::guard([&]() -> wavegen_result
    {
       size_t index = 0;

        for (uint32_t row = 0; row < grid->rows; row++)
        {
            const float z = grid->origin.z + static_cast<float>(row) * grid->spacing;

            for (uint32_t col = 0; col < grid->cols; ++col)
            {
                const float x = grid->origin.x + static_cast<float>(col) * grid->spacing;

                if (out->height)
                    out->height[index] = generator->impl->GetHeightAt(x,z);

                if (out->normals)
                {
                    const WaveGen::Vector3 n = generator->impl->GetNormalAt(x,z);
                    out->normals[index] = wavegen_vec3{n.x, n.y, n.z};
                }
                ++index;
            }
        }
        return WAVEGEN_OK;
    });
}

size_t wavegen_generator_param_count(const wavegen_generator* generator)
{
    return generator ? generator->impl->GetParamCount() : 0;
}

wavegen_result wavegen_generator_get_param_info(const wavegen_generator* generator, size_t index, wavegen_param_info* out_info)
{
    if (!generator || !out_info || index >= generator->impl->GetParamCount())
        return WAVEGEN_ERR_INVALID_ARG;

    return WaveGen::CApi::guard([&] () -> wavegen_result
    {
        const auto info = generator->impl->GetParamInfo(index);
        out_info->name = info.name;
        out_info->type = static_cast<int32_t>(info.type);
        out_info->min = info.min;
        out_info->max = info.max;

       return WAVEGEN_OK;
    });
}

wavegen_result wavegen_generator_get_param(const wavegen_generator* generator, size_t index, float* out_value)
{
    if (!generator || !out_value || index >= generator->impl->GetParamCount())
        return WAVEGEN_ERR_INVALID_ARG;

    return WaveGen::CApi::guard([&]() -> wavegen_result
    {
        *out_value = generator->impl->GetParam(index);
        return WAVEGEN_OK;
    });
}

wavegen_result wavegen_generator_set_param(wavegen_generator* generator, size_t index, float value)
{
    if (!generator || index >= generator->impl->GetParamCount())
        return WAVEGEN_ERR_INVALID_ARG;

    return WaveGen::CApi::guard([&]() -> wavegen_result
    {
        return generator->impl->SetParam(index, value) ? WAVEGEN_OK : WAVEGEN_ERR_INVALID_ARG;
    });
}