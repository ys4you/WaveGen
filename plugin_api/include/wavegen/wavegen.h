#ifndef WAVEGEN_H
#define WAVEGEN_H

#include <stddef.h>
#include <stdint.h>
#if defined(WAVEGEN_STATIC)
    #define WAVEGEN_EXPORT
#elif defined(_WIN32)
    #if defined(WAVEGEN_BUILDING)
        #define WAVEGEN_EXPORT __declspec(dllexport)
    #else
        #define WAVEGEN_EXPORT __declspec(dllimport)
    #endif
#else
    #define WAVEGEN_EXPORT __attribute__((visibility("default")))
#endif

typedef int32_t wavegen_result;
#define WAVEGEN_OK 0
#define WAVEGEN_ERR_INVALID_ARG 1
#define WAVEGEN_ERR_OUT_OF_MEMORY 2
#define WAVEGEN_ERR_BUFFER_TOO_SMALL 3
#define WAVEGEN_ERR_UNKNOWN 99

typedef struct wavegen_xz
{
    float x,z;
} wavegen_xz;

typedef struct wavegen_vec3
{
    float x,y,z;

} wavegen_vec3;

typedef struct wavegen_generator wavegen_generator;

typedef struct wavegen_sine_desc
{
    float amplitude;
    float wavelength;
    float speed;
    wavegen_xz direction;
} wavegen_sine_desc;

#define WAVEGEN_MAX_GERSTNER_WAVES 8

typedef struct wavegen_gerstner_wave
{
    float amplitude; //m
    float wavelength; // m, above 0
    wavegen_xz direction; // not (0,0)
    float choppiness; //normilized 0..1
} wavegen_gerstner_wave;

typedef struct wavegen_gerstner_desc
{
    const wavegen_gerstner_wave* waves;
    uint32_t wave_count;
    float speed_scale; // 1 = normal, 0 = frozen;
} wavegen_gerstner_desc;

typedef struct wavegen_sample_buffers
{
    uint32_t size;
    float* height;
    wavegen_vec3* normals;
} wavegen_sample_buffers;

typedef struct  wavegen_grid_desc
{
    uint32_t size;
    wavegen_xz origin;
    float spacing;
    uint32_t cols;
    uint32_t rows;
}wavegen_grid_desc;

#define WAVEGEN_PARAM_FLOAT 0
#define WAVEGEN_PARAM_INT 1
#define WAVEGEN_PARAM_BOOL 2

typedef struct wavegen_param_info
{
    const char* name;
    int32_t type;
    float min;
    float max;
} wavegen_param_info;

#define WAVEGEN_TYPE_SINE 1
#define WAVEGEN_TYPE_GERSTNER 2

typedef struct wavegen_desc
{
    uint32_t size;
    int32_t type;
    union
    {
        wavegen_sine_desc sine;
        wavegen_gerstner_desc gerstner;
    } params;
} wavegen_desc;

#ifdef __cplusplus
extern "C" {
#endif

WAVEGEN_EXPORT wavegen_result wavegen_create(const wavegen_desc* desc, wavegen_generator** out_generator);

WAVEGEN_EXPORT void wavegen_generator_destroy(wavegen_generator* generator);

WAVEGEN_EXPORT wavegen_result wavegen_generator_update(wavegen_generator* generator, float dt);

WAVEGEN_EXPORT size_t wavegen_generator_param_count(const wavegen_generator* generator);
WAVEGEN_EXPORT wavegen_result wavegen_generator_get_param_info(const wavegen_generator* generator, size_t index, wavegen_param_info* out_info);
WAVEGEN_EXPORT wavegen_result wavegen_generator_get_param(const wavegen_generator* generator, size_t index, float* out_value);
WAVEGEN_EXPORT wavegen_result wavegen_generator_set_param(wavegen_generator* generator, size_t index, float value);

WAVEGEN_EXPORT wavegen_result wavegen_sample_points(const wavegen_generator* generator, const wavegen_xz* points,
    size_t count, const wavegen_sample_buffers* out);

WAVEGEN_EXPORT wavegen_result wavegen_sample_grid(const wavegen_generator* generator, const wavegen_grid_desc* grid,
    const wavegen_sample_buffers* out, size_t out_capacity);

WAVEGEN_EXPORT const char* wavegen_result_string(wavegen_result result);

#ifdef __cplusplus
}
#endif


#endif
