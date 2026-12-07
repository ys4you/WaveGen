#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <wavegen/wavegen_buoyancy.h>

namespace WaveGen::Adapters::Jolt
{
    class JoltAdapter
    {
    public:
        explicit JoltAdapter(JPH::PhysicsSystem& physics);

        wavegen_physics_adapter MakeAdapter();

    private:
        JPH::PhysicsSystem& physics;

        static int32_t IsValid(void* userData, wavegen_body_handle body);

        static wavegen_result ReadState(void* userData, wavegen_body_handle handle, wavegen_body_state* outState);

        static wavegen_result ApplyForceTorque(void* userData, wavegen_body_handle body,const wavegen_vec3* force, const wavegen_vec3* torque);

        static wavegen_result Wake(void* userData, wavegen_body_handle body);
    };
}