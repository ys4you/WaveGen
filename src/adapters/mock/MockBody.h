#pragma once

#include <cmath>

#include "core/types/BuoyancyTypes.h"

namespace WaveGen::Adapters::Mock
{
    struct MockBody
    {
        Buoyancy::BodyState state{};
        float mass = 1.f; //kg
        float inertia = 1.f; //kg*m^2 same axises(cube)
    };

    inline void IntergrateRotation(Quaternion& q, const Vector3& angularVelocity, float dt)
    {
        const Vector3& w = angularVelocity;
        const float half = 0.5f * dt;
        const Quaternion old = q;

        q.x += half * ( w.x * old.w + w.y * old.z - w.z * old.y);
        q.y += half * ( w.y * old.w + w.z * old.x - w.x * old.z);
        q.z += half * ( w.z * old.w + w.x * old.y - w.y * old.x);
        q.w += half * (-w.x * old.x - w.y * old.y - w.z * old.z);

        const float length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        q.x /= length;
        q.y /= length;
        q.z /= length;
        q.w /= length;

    }

    inline void Intergrate(MockBody& body, const Buoyancy::BuoyancyResult& water, float gravity, float dt)
    {
        const float acceleration = water.force.y / body.mass - gravity;

        body.state.linearVelocity.y += acceleration * dt;
        body.state.centerOfMass.y += body.state.linearVelocity.y * dt;

        body.state.angularVelocity = body.state.angularVelocity + water.torque * (dt / body.inertia);
        IntergrateRotation(body.state.rotation, body.state.angularVelocity, dt);

        const float invMass = 1.f / body.mass;
        body.state.linearVelocity.x += water.force.x * invMass * dt;
        body.state.linearVelocity.z += water.force.z * invMass * dt;
        body.state.centerOfMass.x += body.state.linearVelocity.x * dt;
        body.state.centerOfMass.z += body.state.linearVelocity.z * dt;
    }
}