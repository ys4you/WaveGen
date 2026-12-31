#pragma once
#include <cstdint>
#include <vector>

#include "Quaternion.h"
#include "Vector3.h"

namespace WaveGen::Buoyancy
{

    struct BodyState
    {
        Vector3 centerOfMass{};
        Quaternion rotation{};
        Vector3 linearVelocity{};
        Vector3 angularVelocity{};
    };

    struct Probe
    {
        Vector3 localOffset{};
        float volume = 0.f;
    };

    struct BuoyancyParams
    {
        float waterDensity = 1000.f; // kg/m^3
        float gravity = 9.81f;
        float softDepth = 0.5f;
        float damping = 0.f;
        float drag = 0.f;
    };

    struct DragParams
    {
        float pressureDrag = 0.f;
        float skinFriction = 0.f;
    };

    struct SurfaceSample
    {
        float height = 0.f;
        Vector3 normal{0.f,1.f,0.f};
    };

    struct ProbeSample
    {
        Vector3 position{};
        float waterHeight = 0.f;
        Vector3 normal {0.f, 1.f, 0.f};
        float submersion = 0.f;
    };

    struct BuoyancyResult
    {
        Vector3 force{}; //world space, N
        Vector3 torque{}; //COM, worldspace, N*m
    };

    struct Hull
    {
        std::vector<Vector3> vertices; //body space, relative to COM
        std::vector<uint32_t> indices; //3 per triangle. ccw
    };
}