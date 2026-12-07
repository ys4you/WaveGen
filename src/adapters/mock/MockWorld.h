#pragma once

#include "adapters/mock/MockBody.h"
#include "../../../plugin_api/include/wavegen/wavegen_buoyancy.h"

#include <unordered_map>


namespace WaveGen::Adapters::Mock
{
    class MockWorld
    {
    public:
        wavegen_body_handle Add(const MockBody& body)
        {
            const wavegen_body_handle handle = nextHandle++;
            entries[handle].body = body;
            return handle;
        }

        void Remove(wavegen_body_handle handle)
        {
            entries.erase(handle);
        }

        const MockBody* Find(wavegen_body_handle handle) const
        {
            const auto it = entries.find(handle);
            return  it != entries.end() ? &it->second.body : nullptr;
        }

        void Step(float gravity, float dt)
        {
            for (auto& [handle, entry] : entries)
            {
                Intergrate(entry.body, entry.pending, gravity, dt);
                entry.pending = {}; //force should last 1 frame only
            }
        }

        wavegen_physics_adapter MakeAdapter()
        {
            wavegen_physics_adapter adapter
            {
                .size = sizeof(adapter),
                .user_data = this,
                .is_valid = &IsValid,
                .read_state = &ReadState,
                .apply_force_torque = &ApplyForceTorque,
                .wake = &Wake
            };

            return adapter;
        }

    private:
        struct Entry
        {
            MockBody body{};
            Buoyancy::BuoyancyResult pending{};
        };

        static int32_t IsValid(void* userData, wavegen_body_handle handle)
        {
            const auto* world = static_cast<const MockWorld*>(userData);
            return world->Find(handle) ? 1 : 0;
        }

            static wavegen_result ReadState(void* userData, wavegen_body_handle handle, wavegen_body_state* out)
        {
            const auto* world = static_cast<const MockWorld*>(userData);
            const MockBody* body = world->Find(handle);

            if (!body || !out || out->size < sizeof(wavegen_body_state))
                return WAVEGEN_ERR_INVALID_ARG;

            const Buoyancy::BodyState& s = body->state;
            out->center_of_mass = {s.centerOfMass.x, s.centerOfMass.y, s.centerOfMass.z};
            out->rotation = {s.rotation.x, s.rotation.y, s.rotation.z, s.rotation.w};
            out->linear_velocity = {s.linearVelocity.x, s.linearVelocity.y, s.linearVelocity.z};
            out->angular_velocity = {s.angularVelocity.x, s.angularVelocity.y, s.angularVelocity.z};
            return WAVEGEN_OK;
        }

        static wavegen_result ApplyForceTorque(void* userData, wavegen_body_handle handle, const wavegen_vec3* force, const wavegen_vec3* torque)
        {
            auto* world = static_cast<MockWorld*>(userData);
            const auto it = world->entries.find(handle);

            if (it == world->entries.end() || !force || !torque)
                return WAVEGEN_ERR_INVALID_ARG;

            Buoyancy::BuoyancyResult& pending = it->second.pending;
            pending.force = pending.force + Vector3{force->x, force->y, force->z};
            pending.torque = pending.torque + Vector3{torque->x, torque->y, torque->z};
            return WAVEGEN_OK;
        }

        static wavegen_result Wake(void* userData, wavegen_body_handle handle)
        {
            return IsValid(userData, handle) ? WAVEGEN_OK : WAVEGEN_ERR_INVALID_ARG;
        }

        std::unordered_map<wavegen_body_handle, Entry> entries;
        wavegen_body_handle nextHandle = 1; //0 is never valid
    };
}
