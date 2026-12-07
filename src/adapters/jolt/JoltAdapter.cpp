#include "JoltAdapter.h"

#include <limits>
#include <Jolt/Physics/Body/BodyLock.h>

namespace WaveGen::Adapters::Jolt
{
    JoltAdapter::JoltAdapter(JPH::PhysicsSystem& physics)
    : physics(physics)
    {
    }

    wavegen_physics_adapter JoltAdapter::MakeAdapter()
    {
        wavegen_physics_adapter adapter{};
        adapter.size = sizeof(adapter);
        adapter.user_data = this;

        adapter.is_valid = &IsValid;
        adapter.read_state = &ReadState;
        adapter.apply_force_torque = &ApplyForceTorque;
        adapter.wake = &Wake;

        return adapter;
    }

    int32_t JoltAdapter::IsValid(void* userData, wavegen_body_handle body)
    {
        auto adapter = static_cast<JoltAdapter*>(userData);

        if (!adapter || body == 0 || body > std::numeric_limits<int32_t>::max())
            return 0;

        const JPH::BodyID bodyID(static_cast<JPH::uint32>(body));

        return adapter->physics.GetBodyInterface().IsAdded(bodyID) ? 1 : 0;
    }

    wavegen_result JoltAdapter::ReadState(void* userData, wavegen_body_handle handle, wavegen_body_state* outState)
    {
        auto adapter = static_cast<JoltAdapter*>(userData);

        if (!adapter || !outState || outState->size < sizeof(wavegen_body_state) || !IsValid(userData, handle))
            return WAVEGEN_ERR_INVALID_ARG;

        const JPH::BodyID bodyID(static_cast<JPH::uint32>(handle));

        JPH::BodyLockRead lock (adapter->physics.GetBodyLockInterface(), bodyID);

        if (!lock.Succeeded())
            return WAVEGEN_ERR_INVALID_ARG;

        const JPH::Body& body = lock.GetBody();

        const JPH::Vec3 position = body.GetCenterOfMassPosition();
        const JPH::Quat rotation = body.GetRotation();
        const JPH::Vec3 linearVelocity = body.GetLinearVelocity();
        const JPH::Vec3 angularVelocity = body.GetAngularVelocity();

        outState->center_of_mass =
        {
            position.GetX(),
            position.GetY(),
            position.GetZ()
        };

        outState->rotation =
        {
            rotation.GetX(),
            rotation.GetY(),
            rotation.GetZ(),
            rotation.GetW()
        };

        outState->linear_velocity =
        {
            linearVelocity.GetX(),
            linearVelocity.GetY(),
            linearVelocity.GetZ()
        };

        outState->angular_velocity =
        {
            angularVelocity.GetX(),
            angularVelocity.GetY(),
            angularVelocity.GetZ()
        };

        return WAVEGEN_OK;
    }

    wavegen_result JoltAdapter::ApplyForceTorque(void* userData, wavegen_body_handle body, const wavegen_vec3* force,
        const wavegen_vec3* torque)
    {
        auto adapter = static_cast<JoltAdapter*>(userData);

        if (!adapter || !force || ! torque || !IsValid(userData, body))
            return WAVEGEN_ERR_INVALID_ARG;

        const JPH::BodyID bodyID(static_cast<JPH::uint32>(body));

        adapter->physics.GetBodyInterface().AddForceAndTorque(
            bodyID,
            JPH::Vec3(force->x, force->y, force->z),
            JPH::Vec3(torque->x, torque->y, torque->z),
            JPH::EActivation::DontActivate
            );

        return WAVEGEN_OK;
    }

    wavegen_result JoltAdapter::Wake(void* userData, wavegen_body_handle body)
    {
        auto* adapter = static_cast<JoltAdapter*>(userData);

        if (!adapter || !IsValid(userData, body))
            return WAVEGEN_ERR_INVALID_ARG;

        const JPH::BodyID bodyID(static_cast<JPH::uint32>(body));

        adapter->physics.GetBodyInterface().ActivateBody(bodyID);

        return WAVEGEN_OK;
    }
}
