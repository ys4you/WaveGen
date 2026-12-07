#include "BuoyancySolver.h"

#include <algorithm>
#include <iostream>
#include <cmath>

#include "SurfaceQuery.h"

namespace WaveGen::Buoyancy
{
    BuoyancyResult SolveBuoyancy(const Waves::IWaveGenerator& waves,
    const BodyState& body, std::span<const Probe> probes, const BuoyancyParams& params, std::span<ProbeSample> outSamples)
    {
        BuoyancyResult result;

        if (!std::isfinite(params.softDepth) || params.softDepth <= 0.f)
            return result;

        for (size_t i = 0; i < probes.size(); i++)
        {
            const Probe& probe = probes[i];

            if (!std::isfinite(probe.volume) ||
                !std::isfinite(probe.localOffset.x) ||
                !std::isfinite(probe.localOffset.y) ||
                !std::isfinite(probe.localOffset.z) ||
                probe.volume <= 0.f)
            {
                std::cerr << "[WaveGen] Invalid probe: " << i << '\n';
                continue;
            }

            const Vector3 offset = Rotate(body.rotation, probe.localOffset);
            const Vector3 pos = body.centerOfMass + offset;

            const Vector3 probeVel =
                body.linearVelocity + Cross(body.angularVelocity, offset);

            const SurfaceSample surface = SampleSurface(waves, pos.x, pos.z);

            if (!std::isfinite(pos.x) ||
                !std::isfinite(pos.y) ||
                !std::isfinite(pos.z) ||
                !std::isfinite(surface.height))
            {
                std::cerr << "[WaveGen] Invalid surface sample: " << i << '\n';
                continue;
            }

            const float depth = surface.height - pos.y;
            const float submersion =
                std::clamp(0.5f + depth / params.softDepth, 0.f, 1.f);

            if (i < outSamples.size())
                outSamples[i] = {pos, surface.height, surface.normal, submersion};

            const float lift =
                params.waterDensity * params.gravity * probe.volume * submersion;

            const Vector3 buoyancyForce{0.f, lift, 0.f};
            const Vector3 dampingForce{
                0.f, -params.damping * probeVel.y * submersion, 0.f
            };
            const Vector3 dragForce{
                -params.drag * probeVel.x * submersion,
                0.f,
                -params.drag * probeVel.z * submersion
            };

            const Vector3 force{
                buoyancyForce.x + dampingForce.x + dragForce.x,
                buoyancyForce.y + dampingForce.y + dragForce.y,
                buoyancyForce.z + dampingForce.z + dragForce.z
            };

            const Vector3 torque = Cross(offset, force);

            if (!std::isfinite(force.x) ||
                !std::isfinite(force.y) ||
                !std::isfinite(force.z) ||
                !std::isfinite(torque.x) ||
                !std::isfinite(torque.y) ||
                !std::isfinite(torque.z))
            {
                std::cerr << "[WaveGen] Invalid force: " << i << '\n';
                continue;
            }

            result.force = result.force + force;
            result.torque = result.torque + torque;
        }

        std::cout << "Total buoyancy force: "
                  << result.force.y << '\n';

        return result;
    }
}
