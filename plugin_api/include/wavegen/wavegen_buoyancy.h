#ifndef WAVEGEN_BUOYANCY_H
#define WAVEGEN_BUOYANCY_H

#include "wavegen.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef uint64_t wavegen_body_handle;

typedef struct wavegen_quat
{
    float x,y,z,w;
} wavegen_quat;

typedef struct wavegen_body_state
{

    uint32_t size;
    wavegen_vec3 center_of_mass; //world space, m
    wavegen_quat rotation; //body to world, unit lenght
    wavegen_vec3 linear_velocity; //world space, m/s
    wavegen_vec3 angular_velocity;
} wavegen_body_state;

typedef struct wavegen_physics_adapter
{
    uint32_t size;
    void* user_data; //pass to every func

    int32_t (*is_valid)(void* user_data, wavegen_body_handle body);

    wavegen_result (*read_state)(void* user_data,wavegen_body_handle body, wavegen_body_state* out_state);

    //world space where torque is about center of mass; applies to the next frame
    wavegen_result (*apply_force_torque)(void* user_data, wavegen_body_handle, const wavegen_vec3* force, const wavegen_vec3* torque);

    wavegen_result(*wake)(void* user_data, wavegen_body_handle body);
} wavegen_physics_adapter;

typedef struct wavegen_buoyancy_world wavegen_buoyancy_world;

typedef struct wavegen_probe
{
    wavegen_vec3 local_offset; //from the center of mass, body space, m
    float volume; //m^3
} wavegen_probe;

typedef struct wavegen_buoyancy_params
{
    uint32_t size;
    float water_density; //kg/m^3
    float gravity; //positive, m/s^3
    float soft_depth; //m, always 0>
    float damping;
    float drag;
} wavegen_buoyancy_params;

typedef struct wavegen_drag_params
{
    uint32_t size;
    float pressure_drag; // coefficient along normal, >= 0
    float skin_friction; //coefficient along the surface, >==
} wavegen_drag_params;

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_create(wavegen_generator* generator,
                                                            const wavegen_physics_adapter* adapter,
                                                            wavegen_buoyancy_world** out_world);

WAVEGEN_EXPORT void wavegen_buoyancy_world_destroy(wavegen_buoyancy_world* world);

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_register(wavegen_buoyancy_world* world, wavegen_body_handle body,
                                                                const wavegen_probe* probes, size_t probe_count,
                                                                const wavegen_buoyancy_params* params);

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_register_hull(wavegen_buoyancy_world* world,
                                                                    wavegen_body_handle body,
                                                                    const wavegen_vec3* vertices, size_t vertex_count,
                                                                    const uint32_t* indices, size_t index_count,
                                                                    const wavegen_buoyancy_params* params);

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_set_params(wavegen_buoyancy_world* world, wavegen_body_handle body,
                                                                const wavegen_buoyancy_params* params);

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_unregister(wavegen_buoyancy_world* world, wavegen_body_handle body);

typedef struct wavegen_probe_sample
{
    wavegen_vec3 position; //world space, m
    float water_height; //world y, m
    wavegen_vec3 normal; //water surface, unit lenght
    float submersion; //0-dry, 1 under water
} wavegen_probe_sample;


WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_get_probe_samples(const wavegen_buoyancy_world* world,
                        wavegen_body_handle body, wavegen_probe_sample* out_samples, size_t capacity, size_t* out_count);

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_step(wavegen_buoyancy_world* world, float dt);

WAVEGEN_EXPORT wavegen_result wavegen_buoyancy_world_set_drag_params(wavegen_buoyancy_world* world,
                                                                    wavegen_body_handle body,
                                                                    const wavegen_drag_params* params);

#ifdef __cplusplus
}
#endif

#endif
