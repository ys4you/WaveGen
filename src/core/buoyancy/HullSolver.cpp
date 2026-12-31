#include "HullSolver.h"

#include <cmath>
#include <set>
#include <utility>
#include <vector>

namespace WaveGen::Buoyancy
{
    namespace
    {
        constexpr float kMinTriangleArea = 1e-6f; //m^2

        struct WetVertex
        {
            Vector3 point; //world space
            float depth; //m below the water surface, positive = under water;
        };

        struct WetTriangle
        {
            WetVertex v[3];
        };

        // the point on the edge wet. dry where the depth is 0
        WetVertex Cut(const WetVertex& wet, const WetVertex& dry)
        {
            const float t = wet.depth / (wet.depth - dry.depth);
            return {wet.point + (dry.point - wet.point) * t, 0.f};
        }

        int ClipToWater(const WetVertex in[3], WetTriangle out[2])
        {
            int wetCount = 0;
            for (int i = 0; i < 3; ++i)
                if (in[i].depth > 0.f)
                    ++wetCount;

            if (wetCount == 0)
                return 0;

            if (wetCount == 3)
            {
                out[0] = {{in[0], in[1], in[2]}};
                return 1;
            }

            if (wetCount == 1)
            {
                int i = 0;
                while (in[i].depth <= 0.f)
                    i++;

                const WetVertex& a = in[i]; //the wet vertex
                const WetVertex& b = in[(i + 1) % 3]; //next vertex = dry
                const WetVertex& c = in[(i + 2) % 3]; //the one after = dry

                out[0] = {{a, Cut(a,b), Cut(a,c)}};
                return 1;
            }

            //2 wet vertices: a and b are wet. c = dry
            int i = 0;
            while (in[i].depth > 0.f)
                ++i;

            const WetVertex& c = in[i];
            const WetVertex& a = in[(i + 1) % 3];
            const WetVertex& b = in[(i + 2) % 3];

            const WetVertex bc = Cut(b,c);
            const WetVertex ac = Cut(a,c);

            out[0] = {{a,b,bc}};
            out[1] = {{a, bc, ac}};
            return 2;
        }

        void AddWetTriangleForce(const WetTriangle& tri, const BodyState& body, const BuoyancyParams& params,
                                const DragParams& dragParams, float totalArea, BuoyancyResult& result)
        {
            const Vector3& normalArea = Cross(tri.v[1].point - tri.v[0].point, tri.v[2].point - tri.v[0].point);
            const float area = 0.5f * Length(normalArea);
            if (area < kMinTriangleArea)
                return;

            const Vector3 centroid = (tri.v[0].point + tri.v[1].point + tri.v[2].point) * (1.f / 3.f);

            const Vector3 offset = centroid - body.centerOfMass;
            const Vector3 velocity = body.linearVelocity + Cross(body.angularVelocity, offset);
            const float weight = area / totalArea;

            const Vector3 force
            {
                -params.drag * velocity.x * weight,
                -params.damping * velocity.y * weight,
                -params.drag * velocity.z * weight
            };

            result.force += force;
            result.torque += Cross(offset, force);

            for (int i = 0; i < 3; i++)
            {
                const WetVertex& a = tri.v[i];
                const WetVertex& b = tri.v[(i+1) % 3];

                const Vector3 mid = (a.point + b.point) * 0.5f;
                const float midDepth = (a.depth + b.depth) * 0.5f;

                const Vector3 pressureForce = normalArea * (-0.5f * params.waterDensity * params.gravity * midDepth / 3.f);

                result.force += pressureForce;
                result.torque += Cross(mid - body.centerOfMass, pressureForce);
            }

            //quadratic drag, water assumed still
            const Vector3 n = normalArea * (0.5f / area);
            const float vn = Dot(velocity, n);
            const Vector3 vt = velocity - n * vn;
            const float k = -0.5f * params.waterDensity * area;

            const Vector3 dragForce = n * (k * dragParams.pressureDrag * std::abs(vn) * vn)
                                    + vt * (k * dragParams.skinFriction * Length(vt));

            result.force += dragForce;
            result.torque += Cross(offset, dragForce);
        }
    }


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

    BuoyancyResult SolveHull(const Waves::IWaveGenerator& waves, const BodyState& body,
                             const Hull& hull, const BuoyancyParams& params, const DragParams& dragParams)
    {
        BuoyancyResult result;

        const size_t vertexCount = hull.vertices.size();
        std::vector<Vector3> points(vertexCount);
        std::vector<float> depths(vertexCount);

        for (size_t i = 0; i < vertexCount; ++i)
        {
            points[i] = body.centerOfMass + Rotate(body.rotation, hull.vertices[i]);
            depths[i] = waves.GetHeightAt(points[i].x, points[i].z) - points[i].y;
        }

        float totalArea = 0.f;
        for (size_t t = 0; t < hull.indices.size(); t += 3)
        {
            const Vector3& a = hull.vertices[hull.indices[t]];
            const Vector3& b = hull.vertices[hull.indices[t + 1]];
            const Vector3& c = hull.vertices[hull.indices[t + 2]];
            totalArea += 0.5f * Length(Cross(b - a, c - a));
        }

        if (!(totalArea > 0.f))
            return result;

        for (size_t t = 0; t < hull.indices.size(); t += 3)
        {
            const uint32_t i0 = hull.indices[t];
            const uint32_t i1 = hull.indices[t + 1];
            const uint32_t i2 = hull.indices[t + 2];

            const WetVertex corners[3] = {{points[i0], depths[i0]}, {points[i1], depths[i1]}, {points[i2], depths[i2]}};

            WetTriangle pieces[2];
            const int count = ClipToWater(corners, pieces);

            for (int p = 0; p < count; ++p)
                AddWetTriangleForce(pieces[p], body, params, dragParams, totalArea, result);
        }

        const Vector3& f = result.force;
        const Vector3& q = result.torque;

        if (!std::isfinite(f.x) || !std::isfinite(f.y) || !std::isfinite(f.z) ||
            !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z))
            return {};

        return result;
    }


}


