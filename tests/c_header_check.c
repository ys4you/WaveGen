#include <math.h>

#include "wavegen/wavegen.h"
#include "wavegen/wavegen_buoyancy.h"


#include <stdio.h>
#include <string.h>

#pragma region helpers

static float absf(float v)
{
    return v < 0.0f ? -v : v;
}

static int nearly_equal(float a, float b, float epsilon)
{
    return absf(a - b) <= epsilon;
}

static void fill_sine_desc(wavegen_desc* desc)
{
    memset(desc, 0, sizeof *desc);
    desc->size = sizeof *desc;
    desc->type = WAVEGEN_TYPE_SINE;
    desc->params.sine.amplitude = 0.5f;
    desc->params.sine.wavelength = 8.f;
    desc->params.sine.speed = 1.f;
    desc->params.sine.direction.x = 1.f;
}

static void fill_gerstner_desc(wavegen_desc* desc, wavegen_gerstner_wave* waves, uint32_t wave_count)
{
    memset(desc, 0, sizeof *desc);

    desc->size = sizeof *desc;
    desc->type = WAVEGEN_TYPE_GERSTNER;

    desc->params.gerstner.waves = waves;
    desc->params.gerstner.wave_count = wave_count;
    desc->params.gerstner.speed_scale = 1.f;
}

static wavegen_generator* make_generator(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;

    fill_sine_desc(&desc);
    if (wavegen_create(&desc, &gen) != WAVEGEN_OK)
        return NULL;

    return gen;
}

static int report(const char* name, int ok)
{
    printf("%-22s %s\n", name, ok ? "PASS" : "FAIL");
    return ok;
}


#pragma endregion helpers

static int test_create(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;
    int ok;

    fill_sine_desc(&desc);

    ok = (wavegen_create(&desc,&gen) == WAVEGEN_OK && (gen != NULL));

    wavegen_generator_destroy(gen);
    return report("create", ok);
}

static int test_create_gerstner(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;

    wavegen_gerstner_wave waves[2] =
    {
        {0.5f, 8.f, {1.f, 0.f}, 0.5f},
        {0.2f, 4.f, {0.f,1.f}, 0.3f}
    };

    fill_gerstner_desc(&desc, waves,2);

    int ok = wavegen_create(&desc, &gen) == WAVEGEN_OK;

    ok = ok && gen != NULL;

    if (ok)
    {
        wavegen_xz point = {1.f, 2.f};
        float height = 0.f;
        wavegen_vec3 normal;

        wavegen_sample_buffers out;
        memset(&out, 0, sizeof out);

        out.size = sizeof out;
        out.height = &height;
        out.normals = &normal;

        ok = wavegen_generator_update(gen,0.016f) == WAVEGEN_OK;
        ok = ok && wavegen_sample_points(gen, &point, 1, &out) == WAVEGEN_OK;

        ok = ok && height == height;
        ok = ok && normal.x == normal.x;
        ok = ok && normal.y == normal.y;
        ok = ok && normal.z == normal.z;
        ok = ok && normal.y > 0.f;
    }

    wavegen_generator_destroy(gen);

    return report("create_gerstner", ok);
}

static int test_gerstner_invalid(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;

    wavegen_gerstner_wave wave = {0.5f, 8.f, {1.f, 0.f}, 0.5f};

    fill_gerstner_desc(&desc, &wave, 1);

    desc.params.gerstner.waves = NULL;
    int ok = wavegen_create(&desc, &gen) == WAVEGEN_ERR_INVALID_ARG;

    fill_gerstner_desc(&desc, &wave, 1);
    desc.params.gerstner.wave_count = 0;
    ok = ok && wavegen_create(&desc, &gen) == WAVEGEN_ERR_INVALID_ARG;

    fill_gerstner_desc(&desc, &wave, 1);
    wave.wavelength = 0.f;
    ok = ok && wavegen_create(&desc, &gen) == WAVEGEN_ERR_INVALID_ARG;

    fill_gerstner_desc(&desc, &wave, 1);
    wave.direction.x = 0.f;
    wave.direction.z = 0.f;
    ok = ok && wavegen_create(&desc, &gen) == WAVEGEN_ERR_INVALID_ARG;

    wavegen_generator_destroy(gen);

    return report("gerstner_invalid", ok);
}

static int test_gerstner_zero_amplitude(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;

    wavegen_gerstner_wave wave =
    {0.f, 8.f, {1.f, 0.f}, 0.f};

    wavegen_xz points[] =
    {
        {0.f, 0.f},
        {1.f, 0.f},
        {1.f,1.f}
    };

    float heights[3] = {1.f, 1.f, 1.f};

    wavegen_sample_buffers out;
    memset(&out, 0, sizeof out);

    out.size = sizeof out;
    out.height = heights;

    fill_gerstner_desc(&desc, &wave, 1);

    int ok = wavegen_create(&desc, &gen) == WAVEGEN_OK;

    ok = ok && wavegen_sample_points(gen, points, 3, &out) == WAVEGEN_OK;

    for (int i = 0; i < 3 && ok; ++i)
        ok = nearly_equal(heights[i], 0.f, 0.001f);

    wavegen_generator_destroy(gen);

    return report("gerstner_zero_amplitude" ,ok);
}

static int test_gerstner_single_wave(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;

    wavegen_gerstner_wave wave = {0.5f, 8.f, {1.f, 0.f}, 0.f};

    wavegen_xz point = {2.f, 0.f};
    float height = 0.f;

    wavegen_sample_buffers out;
    memset(&out, 0, sizeof out);
    out.size = sizeof out;
    out.height = &height;

    fill_gerstner_desc(&desc, &wave, 1);

    int ok = wavegen_create(&desc, &gen) == WAVEGEN_OK;

    ok = ok && wavegen_sample_points(gen, &point, 1, &out) == WAVEGEN_OK;

    ok = ok && isfinite(height);
    ok = ok && absf(height) <= wave.amplitude + 0.0001f;

    wavegen_generator_destroy(gen);

    return report("gerstner_single_wave", ok);
}


static int test_gerstner_multiple_waves(void)
{
    wavegen_desc single_desc;
    wavegen_desc multiple_desc;

    wavegen_generator* single_gen = NULL;
    wavegen_generator* multiple_gen = NULL;

    wavegen_gerstner_wave single_wave =
    {0.25f, 8.f, {1.f, 0.f}, 0.f};

    wavegen_gerstner_wave multiple_waves[2] =
    {
        {0.25f, 8.f, {1.f, 0.f}, 0.f},
        {0.25f, 8.f, {1.f, 0.f}, 0.f}
    };

    wavegen_xz point = {2.f, 0.f};

    float single_height = 0.f;
    float multiple_height = 0.f;

    wavegen_sample_buffers single_out;
    wavegen_sample_buffers multiple_out;

    memset(&single_out, 0, sizeof single_out);
    memset(&multiple_out, 0, sizeof multiple_out);

    single_out.size = sizeof single_out;
    single_out.height = &single_height;

    multiple_out.size = sizeof multiple_out;
    multiple_out.height = &multiple_height;

    fill_gerstner_desc(&single_desc, &single_wave, 1);
    fill_gerstner_desc(&multiple_desc, multiple_waves, 2);

    int ok = wavegen_create(&single_desc, &single_gen) == WAVEGEN_OK;
    ok = ok && wavegen_create(&multiple_desc, &multiple_gen) == WAVEGEN_OK;

    ok = ok && wavegen_sample_points(single_gen, &point, 1, &single_out) == WAVEGEN_OK;
    ok = ok && wavegen_sample_points(multiple_gen, &point, 1, &multiple_out) == WAVEGEN_OK;

    ok = ok && isfinite(single_height);
    ok = ok && isfinite(multiple_height);
    ok = ok && nearly_equal(multiple_height, single_height * 2.f, 0.0001f);

    wavegen_generator_destroy(single_gen);
    wavegen_generator_destroy(multiple_gen);

    return report("gerstner_multiple_waves", ok);
}

static int test_gerstner_update(void)
{
    wavegen_desc desc;
    wavegen_generator* gen = NULL;

    wavegen_gerstner_wave wave = {0.5f, 8.f, {1.f, 0.f}, 0.f};
    wavegen_xz point = {2.f, 0.f};

    float initial_height = 0.f;
    float updated_height = 0.f;

    wavegen_sample_buffers out;
    memset(&out, 0, sizeof out);

    out.size = sizeof out;
    out.height = &initial_height;

    fill_gerstner_desc(&desc, &wave, 1);

    int ok = wavegen_create(&desc, &gen) == WAVEGEN_OK;

    ok = ok && wavegen_sample_points(gen, &point, 1, &out) == WAVEGEN_OK;

    ok = ok && wavegen_generator_update(gen, 0.1f) == WAVEGEN_OK;

    out.height = &updated_height;

    ok = ok && wavegen_sample_points(gen, &point, 1, &out) == WAVEGEN_OK;

    ok = ok && isfinite(initial_height);
    ok = ok && isfinite(updated_height);
    ok = ok && !nearly_equal(initial_height, updated_height, 0.0001f);

    wavegen_generator_destroy(gen);

    return report("gerstner_update", ok);


}

static int test_create_null_desc(void)
{
    wavegen_generator* gen = NULL;
    int ok = (wavegen_create(NULL,&gen) == WAVEGEN_ERR_INVALID_ARG);

    return report("create_null_desc", ok);
}

static int test_update(void)
{
    wavegen_generator* gen = make_generator();
    int ok;

    if (!gen)
        return report("update", 0);

    ok = (wavegen_generator_update(gen, 0.016f) == WAVEGEN_OK);

    wavegen_generator_destroy(gen);

    return  report("update", ok);
}

static int test_sample_points(void)
{
    wavegen_generator* gen = make_generator();
    wavegen_xz points[2] = {{0.f,0.f}, {1.f, 2.f}};
    float heights[2];
    wavegen_sample_buffers out;
    int ok;

    if (!gen)
        return report("sample_points",0);

    memset(&out, 0, sizeof out);
    out.size = sizeof out;
    out.height = heights;

    ok = (wavegen_sample_points(gen,points,2,&out) == WAVEGEN_OK);

    printf("  heights: %f %f\n", heights[0], heights[1]);

    wavegen_generator_destroy(gen);
    return report("sample_points", ok);
}

static int test_sample_grid(void)
{
    wavegen_generator* gen = make_generator();
    float heights[12];
    wavegen_grid_desc grid;
    wavegen_sample_buffers out;
    int ok;

    if (!gen)
        return report("sample_grid",0);

    memset(&grid, 0, sizeof grid);
    grid.size = sizeof grid;
    grid.spacing = 1.f;
    grid.cols = 4;
    grid.rows = 3;

    memset(&out, 0, sizeof out);
    out.size = sizeof out;
    out.height = heights;

    ok = (wavegen_sample_grid(gen, &grid, &out, 12) == WAVEGEN_OK);

    wavegen_generator_destroy(gen);
    return report("sample_grid", ok);
}

static int test_sample_grid_too_smal(void)
{
    wavegen_generator* gen = make_generator();
    float heights[12];
    wavegen_grid_desc grid;
    wavegen_sample_buffers out;
    int ok;

    if (!gen)
        return report("sample_grid_too_small", 0);

    memset(&grid, 0, sizeof grid);
    grid.size = sizeof grid;
    grid.spacing = 1.f;
    grid.cols = 4;
    grid. rows = 3;

    memset(&out, 0, sizeof out);
    out.size = sizeof out;
    out.height = heights;

    //11 on purpose
    ok = (wavegen_sample_grid(gen, &grid, &out, 11) == WAVEGEN_ERR_BUFFER_TOO_SMALL);

    wavegen_generator_destroy(gen);
    return report("sample_grid_too_small", ok);
}



static int test_sine_wave_values(void)
{
    wavegen_generator* gen = make_generator();

    if (!gen)
        return report("sine_wave_values", 0);

    wavegen_xz points[] = {
        {0.f, 0.f},
        {1.f, 0.f},
        {2.f, 0.f},
        {4.f, 0.f},
        {6.f, 0.f},
        {8.f, 0.f}
    };

    float heights[6];

    wavegen_sample_buffers out;
    memset(&out, 0, sizeof out);

    out.size = sizeof out;
    out.height = heights;

    int ok = wavegen_sample_points(gen, points, 6, &out) == WAVEGEN_OK;

    if (ok)
    {
        ok =
            nearly_equal(heights[0],  0.f,       0.0001f) &&
            nearly_equal(heights[1],  0.353553f, 0.0001f) &&
            nearly_equal(heights[2],  0.5f,      0.0001f) &&
            nearly_equal(heights[3],  0.f,       0.0001f) &&
            nearly_equal(heights[4], -0.5f,      0.0001f) &&
            nearly_equal(heights[5],  0.f,       0.0001f);
    }

    if (!ok)
        printf("  Actual heights: %f %f %f %f %f %f\n",
            heights[0], heights[1], heights[2],
            heights[3], heights[4], heights[5]);

    wavegen_generator_destroy(gen);

    return report("sine_wave_values", ok);
}

typedef struct fake_engine
{
    float force_y;
} fake_engine;

static int32_t fake_is_valid(void* user_data, wavegen_body_handle body)
{
    (void)user_data;
    return body == 1;
}

static wavegen_result fake_read_state(void* user_data, wavegen_body_handle body, wavegen_body_state* out)
{
    (void)user_data;
    (void)body;
    out->center_of_mass.x = 0.f;
    out->center_of_mass.y = -2.f; //fully under water
    out->center_of_mass.z = 0.f;
    out->rotation.x = out->rotation.y = out->rotation.z = 0.f;
    out->rotation.w = 1.f;

    memset(&out->linear_velocity, 0, sizeof out->linear_velocity);
    memset(&out->angular_velocity, 0, sizeof out->angular_velocity);

    return WAVEGEN_OK;
}

static wavegen_result fake_apply(void* user_data, wavegen_body_handle body, const wavegen_vec3* force, const wavegen_vec3* torque)
{
    (void)user_data;
    (void)body;
    ((fake_engine*)user_data)->force_y = force->y;
    return WAVEGEN_OK;
}

static wavegen_result fake_wave(void* user_data, wavegen_body_handle body)
{
    (void)user_data;
    (void)body;
    return WAVEGEN_OK;
}

static int test_buoyancy_world(void)
{
    wavegen_generator* gen = make_generator();
    fake_engine engine = {0.f};
    wavegen_physics_adapter adapter;
    wavegen_buoyancy_world* world = NULL;
    wavegen_probe probe;
    wavegen_buoyancy_params params;
    int ok;

    if (!gen)
        return report("buoyancy_world", 0);

    memset(&adapter, 0, sizeof adapter);
    adapter.size = sizeof adapter;
    adapter.user_data = &engine;
    adapter.is_valid = fake_is_valid;
    adapter.read_state = fake_read_state;
    adapter.apply_force_torque = fake_apply;
    adapter.wake = fake_wave;

    memset(&probe, 0, sizeof probe);
    probe.volume = 0.01f;

    memset(&params, 0, sizeof params);
    params.size = sizeof params;
    params.water_density = 1000.f;
    params.gravity = 9.81f;
    params.soft_depth = 0.5f;

    ok = wavegen_buoyancy_world_create(gen, &adapter, &world) == WAVEGEN_OK;
    ok = ok && wavegen_buoyancy_world_register(world, 1, &probe, 1, &params) == WAVEGEN_OK;
    ok = ok && wavegen_buoyancy_world_register(world, 2, &probe, 1, &params) == WAVEGEN_ERR_INVALID_ARG;

    {
        wavegen_probe_sample sample;
        size_t count = 99;

        //nothing to read beforhand of the fist step
        ok = ok && wavegen_buoyancy_world_get_probe_samples(world,1, NULL, 0, &count) == WAVEGEN_OK;
        ok = ok && count == 0;

        ok = ok && wavegen_buoyancy_world_step(world, 1.f / 60.f) == WAVEGEN_OK;
        ok = ok && absf(engine.force_y - 98.1f) < 0.001f;

        //asks for the count fists
        ok = ok && wavegen_buoyancy_world_get_probe_samples(world,1,NULL,0,&count) == WAVEGEN_ERR_BUFFER_TOO_SMALL;
        ok = ok && count == 1;

        memset(&sample, 0, sizeof sample);
        ok = ok && wavegen_buoyancy_world_get_probe_samples(world, 1, &sample, 1, &count) == WAVEGEN_OK;
        ok = ok && absf(sample.position.y + 2.f) < 0.001f;
        ok = ok && absf(sample.water_height) <= 0.5f; //amplitude
        ok = ok && sample.normal.y > 0.f;
        ok = ok && sample.submersion == 1.f;

        ok = ok && wavegen_buoyancy_world_get_probe_samples(world,2, &sample, 1, &count) == WAVEGEN_ERR_INVALID_ARG;
    }

    //half density = half force next frame
    params.water_density = 500.f;
    ok = ok && wavegen_buoyancy_world_set_params(world, 1, &params) == WAVEGEN_OK;
    ok = ok && wavegen_buoyancy_world_step(world, 1.f/60.f) == WAVEGEN_OK;
    ok = ok && absf(engine.force_y - 49.05f) < 0.01;

    //rejected calls w old params
    params.water_density = 1000.f;
    params.soft_depth = 0.f;

    ok = ok && wavegen_buoyancy_world_set_params(world, 1, &params) == WAVEGEN_ERR_INVALID_ARG;
    params.soft_depth = 0.5f;
    ok = ok && wavegen_buoyancy_world_set_params(world, 2, &params) == WAVEGEN_ERR_INVALID_ARG;
    ok = ok && wavegen_buoyancy_world_step(world, 1.f / 60.f) == WAVEGEN_OK;
    ok = ok && absf(engine.force_y - 49.05f) < 0.001f;

    ok = ok && wavegen_buoyancy_world_unregister(world, 1) == WAVEGEN_OK;

    wavegen_buoyancy_world_destroy(world);
    wavegen_generator_destroy(gen);
    return report("buoyancy_world", ok);
}


int main()
{
    const int total = 14;
    int pass = 0;

    pass += test_create();
    pass += test_create_null_desc();
    pass += test_update();
    pass += test_sample_points();
    pass += test_sample_grid();
    pass += test_sample_grid_too_smal();
    pass += test_sine_wave_values();
    pass += test_buoyancy_world();
    pass += test_create_gerstner();
    pass += test_gerstner_invalid();
    pass += test_gerstner_zero_amplitude();
    pass += test_gerstner_single_wave();
    pass += test_gerstner_multiple_waves();
    pass += test_gerstner_update();

    printf("%d / %d passed\n", pass, total);
    return (pass == total) ? 0 : 1;
}