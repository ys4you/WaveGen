#include "HullSolver.h"

#include <cmath>
#include <set>
#include <utility>
#include <vector>

namespace WaveGen::Buoyancy
{
    bool IsValidHull(const WaveGen::Buoyancy::Hull& hull)
    {
        const size_t vertexCount = hull.vertices.size();

        if (vertexCount < 4 || hull.indices.empty() || hull.indices.size() % 3 != 0)
            return false;

        for (const WaveGen::Vector3& v : hull.vertices)
        {
            if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
                return false;
        }

        std::set<std::pair<uint32_t, uint32_t>> edges;
        float signedVolume = 0.f;

        for (size_t t = 0; t < hull.indices.size(); t+= 3) //3 triangles per itteration. CCW
        {
            const uint32_t idx[3] = {hull.indices[t], hull.indices[t+1], hull.indices[t+2]};

            for (const uint32_t index : idx)
                if (index >= vertexCount)
                    return false;

            for (int e = 0; e < 3; e++)
                if (!edges.insert({idx[e], idx[(e + 1) % 3]}).second)
                    return false;

            signedVolume += WaveGen::Dot(hull.vertices[idx[0]], Cross(hull.vertices[idx[1]], hull.vertices[idx[2]]));
        }

        for (const auto& [from, to] : edges)
            if (!edges.contains(std::make_pair(to, from)))
                return false;

        return signedVolume > 0.f;
    }

    WaveGen::Buoyancy::BuoyancyResult SolveHull(const Waves::IWaveGenerator& waves,
    const WaveGen::Buoyancy::BodyState& body, const WaveGen::Buoyancy::Hull& hull, const WaveGen::Buoyancy::BuoyancyParams& params)
{
    WaveGen::Buoyancy::BuoyancyResult result;

    const size_t vertexCount = hull.vertices.size();
    std::vector<WaveGen::Vector3> offsets(vertexCount);
    std::vector<WaveGen::Vector3> points(vertexCount);
    std::vector<float> depths(vertexCount);

    for (size_t i = 0; i < vertexCount; ++i)
    {
        offsets[i] = Rotate(body.rotation, hull.vertices[i]);
        points[i] = body.centerOfMass + offsets[i];
        depths[i] = waves.GetHeightAt(points[i].x, points[i].z) - points[i].y;
    }

    float totalArea = 0.f;
    for (size_t t = 0; t < hull.indices.size(); t+= 3)
    {
        const Vector3& a = hull.vertices[hull.indices[t]];
        const Vector3& b = hull.vertices[hull.indices[t+1]];
        const Vector3& c = hull.vertices[hull.indices[t+2]];
        totalArea += 0.5f * Length(Cross(b-a, c-a));
    }

    if (!(totalArea > 0.f))
        return result;

    for (size_t t = 0; t < hull.indices.size(); t+= 3)
    {
        const uint32_t i0 = hull.indices[t];
        const uint32_t i1 = hull.indices[t+1];
        const uint32_t i2 = hull.indices[t+2];

        const float depth = (depths[i0] + depths[i1] + depths[i2]) / 3.f;
        if (depth <= 0.f)
            continue;

        const Vector3 normalArea = Cross(points[i1] - points[i0], points[i2] - points[i0]);
        const float area = 0.5f * Length(normalArea);
        if (area < 1e-6) //small epsilon
            continue;

        const Vector3 offset = (offsets[i0] + offsets[i1] + offsets[i2]) * (1.f / 3.f);
        const Vector3 velocity = body.linearVelocity + Cross(body.angularVelocity, offset);
        const float weight = area / totalArea;

        const Vector3 force
        {
            -params.drag * velocity.x * weight,
            -0.5f * params.waterDensity * params.gravity * depth * normalArea.y - params.damping * velocity.y * weight,
            -params.drag * velocity.z * weight
        };

        result.force += force;
        result.torque += Cross(offset, force);
    }

    const WaveGen::Vector3& f = result.force;
    const WaveGen::Vector3& q = result.torque;

    if (!std::isfinite(f.x) || !std::isfinite(f.y) || !std::isfinite(f.z) ||
    !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z))
        return {};

    return result;
}


}


