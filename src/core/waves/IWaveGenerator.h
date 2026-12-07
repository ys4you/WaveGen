#pragma once

#include "core/types/Vector3.h"

#include <cstddef>
#include <cstdint>

namespace WaveGen::Waves
{
    enum class ParamType : int32_t
    {
        Float = 0,
        Int = 1,
        Bool = 2
    };

    struct ParamInfo
    {
        const char* name = "";
        ParamType type = ParamType::Float;
        float min = 0.f;
        float max = 1.f;
    };

    class IWaveGenerator
    {
    public:
        virtual ~IWaveGenerator() = default;

        virtual void Update(float dt) = 0;

        virtual float GetHeightAt(float x, float z) const = 0;

        virtual Vector3 GetNormalAt(float x, float z) const
        {
            return Vector3(0.f, 1.f, 0.f);
        }

        virtual size_t GetParamCount() const {return 0;}
        virtual ParamInfo GetParamInfo(size_t) const {return {};}
        virtual float GetParam(size_t) const {return 0.f;}
        virtual bool SetParam(size_t, float) {return false;}

    protected:
    };
}

