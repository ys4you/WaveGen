#pragma once

#include "core/waves/IWaveGenerator.h"
#include "wavegen/wavegen.h"

#include <memory>
#include <new>

struct wavegen_generator
{
    std::unique_ptr<WaveGen::Waves::IWaveGenerator> impl;
};

namespace WaveGen::CApi
{
    template<class F>
    wavegen_result guard(F&& f) noexcept
    {
        try
        {
            return f();
        }
        catch (const std::bad_alloc&)
        {
            return WAVEGEN_ERR_OUT_OF_MEMORY;
        }
        catch (...) //everything else
        {
            return WAVEGEN_ERR_UNKNOWN;
        }
    }
}
