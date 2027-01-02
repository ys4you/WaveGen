#include "core/buoyancy/BuoyancySolver.h"

#include "core/buoyancy/BuoyancyWorld.h"
#include "core/buoyancy/HullSolver.h"

#include "MockWaveGenerator.h"

#include "adapters/mock/MockBody.h"
#include "adapters/mock/MockWorld.h"
#include "core/waves/SineWaveGenerator.h"
#include "core/waves/GerstnerWaveGenerator.h"

#include <cmath>
#include <cstdio>
#include <array>
#include <algorithm>
#include <numbers>
#include <utility>
#include <iterator>

using namespace WaveGen::Buoyancy;
using namespace WaveGen::Tests;

#pragma region util
static Hull MakeBoxHull(float hx, float hy, float hz)
{
    Hull hull;

    hull.vertices =
    {
        {-hx, -hy, -hz}, { hx, -hy, -hz}, { hx,  hy, -hz}, {-hx,  hy, -hz},
        {-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz}
    };

    hull.indices =
    {
        0, 1, 5,  0, 5, 4,   // bottom (-y)
        3, 7, 6,  3, 6, 2,   // top    (+y)
        4, 5, 6,  4, 6, 7,   // front  (+z)
        1, 0, 3,  1, 3, 2,   // back   (-z)
        1, 2, 6,  1, 6, 5,   // right  (+x)
        0, 4, 7,  0, 7, 3    // left   (-x)
    };

    return hull;
}

static Hull MakeCubeHull(float half)
{
    return MakeBoxHull(half,half, half);
}

static bool NearEqual(float a, float b, float epsilom = 0.0001f)
{
    return std::abs(a-b) <= epsilom;
}

static float angleDegrees(const WaveGen::Vector3& a, const WaveGen::Vector3& b)
{
    const float dot = std::clamp(a.x * b.x + a.y * b.y + a.z * b.z, -1.f, 1.f);
    return std::acos(dot) * 180.f / std::numbers::pi_v<float>;
}

static BuoyancyResult SolveRolledBarge(float rollRadians)
{
    MockWaveGenerator waves(-0.2f); //hull at 0.3. water line at 0.2

    BodyState body{};
    body.rotation.z = std::sin(rollRadians * 0.5f);
    body.rotation.w = std::cos(rollRadians * 0.5f);

    return SolveHull(waves, body, MakeBoxHull(3.f, 0.5f, 3.f), BuoyancyParams{});
}
#pragma endregion util

#pragma region tests
static bool TestBuoyancyForce()
{
    MockWaveGenerator waves(0.f);
    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f, -1.f, 0.f);

    const std::array<Probe, 1> probes =
    {{
            {WaveGen::Vector3(0.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};

    const BuoyancyResult result = SolveBuoyancy(waves,body,probes,params);

    const bool forceCorrect = NearEqual(result.force.y, params.gravity * 10);
    const bool horizontalForceZero = NearEqual(result.force.x, 0.f) && NearEqual(result.force.z, 0.f);

    const bool torqueZero = NearEqual(result.torque.x, 0.f) &&
                            NearEqual(result.torque.y, 0.f) &&
                            NearEqual(result.torque.z,0.f);

    const bool passed = forceCorrect && horizontalForceZero && torqueZero;

    std::printf("  Force: %.4f, %.4f, %.4f\n", result.force.x, result.force.y, result.force.z);

    std::printf("  Torque: %.4f, %.4f, %.4f\n", result.torque.x, result.torque.y, result.torque.z);

    std::printf("%-24s %s\n", "buoyancy_force", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestPartialSubmersion()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,0.f,0.f);


    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(0.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};

    const BuoyancyResult result = SolveBuoyancy(waves,body,probes,params);

    const float expectedForce = params.waterDensity * params.gravity * probes[0].volume * 0.5f;

    const bool passed = NearEqual(result.force.y, expectedForce);

    std::printf("  Expected force: %.4f N\n", expectedForce);
    std::printf("  Actual force:   %.4f N\n", result.force.y);
    std::printf("%-24s %s\n", "partial_submersion", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestVerticalDamping()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,0.f,0.f);
    body.linearVelocity = WaveGen::Vector3(0.f,2.f,0.f);

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(0.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};
    params.damping = 10.f;

    const BuoyancyResult result = SolveBuoyancy(waves,body,probes,params);

    const float expectedForce = 39.05f;
    const bool passed = NearEqual(result.force.y, expectedForce);

    std::printf("  Expected force: %.4f N\n", expectedForce);
    std::printf("  Actual force:   %.4f N\n", result.force.y);
    std::printf("%-24s %s\n", "vertical_damping", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestHorizontalDrag()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,0.f,0.f);
    body.linearVelocity = WaveGen::Vector3(2.f,0.f,0.f);

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(0.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};
    params.drag = 10.f;

    const BuoyancyResult result = SolveBuoyancy(waves,body,probes,params);

    const float expectedDragForce = -10.f;
    const bool passed = NearEqual(result.force.x, expectedDragForce);

    std::printf("  Expected force: %.4f N\n", expectedDragForce);
    std::printf("  Actual force:   %.4f N\n", result.force.x);
    std::printf("%-24s %s\n", "horizontal_damping", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestTorque()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,0.f,0.f);

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(1.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};

    const BuoyancyResult result = SolveBuoyancy(waves,body,probes,params);

    const float expectedTorque = 49.05f;
    const bool passed = NearEqual(result.torque.z, expectedTorque);

    std::printf("  Expected torque Z: %.4f Nm\n", expectedTorque);
    std::printf("  Actual torque Z:   %.4f Nm\n", result.torque.z);
    std::printf("%-24s %s\n", "buoyancy_torque", passed ? "PASS" : "FAIL");

    return passed;

}

static bool TestAngularVelocity()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,0.f,0.f);
    body.angularVelocity = WaveGen::Vector3(0.f,0.f,2.f);

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(1.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};
    params.damping = 10.f;

    const BuoyancyResult result = SolveBuoyancy(waves,body,probes,params);

    const float expectedForce = 39.05f;
    const bool passed = NearEqual(result.force.y, expectedForce);

    std::printf("  Expected force Y: %.4f N\n", expectedForce);
    std::printf("  Actual force Y:   %.4f N\n", result.force.y);
    std::printf("%-24s %s\n", "angular_velocity", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestInvalidProbeVolume()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,0.f,0.f);

    const std::array<Probe, 2> probes =
    {{
        {WaveGen::Vector3(0.f,0.f,0.f), 0.f},
        {WaveGen::Vector3(0.f,0.f,0.f), -0.01f}
    }};

    BuoyancyParams params{};

    const BuoyancyResult result = SolveBuoyancy(waves, body, probes, params);

    const bool forceZero = NearEqual(result.force.x, 0.f) &&
                        NearEqual(result.force.y, 0.f) &&
                        NearEqual(result.force.z,0.f);

    const bool torqueZero = NearEqual(result.torque.x, 0.f) &&
                        NearEqual(result.torque.y, 0.f) &&
                        NearEqual(result.torque.z,0.f);

    const bool passed = forceZero && torqueZero;

    std::printf("  Force: %.4f, %.4f, %.4f\n", result.force.x, result.force.y, result.force.z);

    std::printf("  Torque: %.4f, %.4f, %.4f\n", result.torque.x, result.torque.y, result.torque.z);

    std::printf("%-24s %s\n", "invalid_probe_volume", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestInvalidSoftDepth()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,-1.f,0.f);

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(0.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};
    params.softDepth = 0.f;

    const BuoyancyResult zeroDepthResult = SolveBuoyancy(waves, body, probes, params);

    params.softDepth = -1.f;

    const BuoyancyResult negativeDepthResult = SolveBuoyancy(waves, body, probes, params);


    const bool zeroDepthIgnored = NearEqual(zeroDepthResult.force.y, 0.f) && NearEqual(zeroDepthResult.torque.z, 0.f);

    const bool negativeDepthIgnored = NearEqual(negativeDepthResult.force.y, 0.f) && NearEqual(negativeDepthResult.torque.z, 0.f);

    const bool passed = zeroDepthIgnored && negativeDepthIgnored;

        std::printf("%-24s %s\n", "invalid_soft_depth", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestMultipleProbes()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f,-1.f,0.f);

    const std::array<Probe, 2> probes =
    {{
        {WaveGen::Vector3(-1.f,0.f,0.f), 0.01f},
        {WaveGen::Vector3(1.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};

    const BuoyancyResult result = SolveBuoyancy(waves, body, probes, params);

    const float expectedForce = 196.2f;
    const float expectedTorque = 0.f;

    const bool forceCorrect = NearEqual(result.force.y, expectedForce);

    const bool torqueCorrect = NearEqual(result.torque.z, expectedTorque);

    const bool passed = forceCorrect && torqueCorrect;

        std::printf("  Expected force Y: %.4f N\n", expectedForce);
    std::printf("  Actual force Y:   %.4f N\n", result.force.y);

    std::printf("  Expected torque Z: %.4f Nm\n", expectedTorque);
    std::printf("  Actual torque Z:   %.4f Nm\n", result.torque.z);

    std::printf("%-24s %s\n", "multiple_probes", passed ? "PASS" : "FAIL");


    return passed;
}

static bool TestRotatedProbe()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    body.centerOfMass = WaveGen::Vector3(0.f, -1.f, 0.f);
    body.rotation = {0.f, 0.f, 0.7071068f, 0.7071068f};

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(1.f,0.f,0.f), 0.01f}
    }};

    BuoyancyParams params{};
    const BuoyancyResult result = SolveBuoyancy(waves, body, probes, params);

    const bool passed = NearEqual(result.force.y, 49.05f) && NearEqual(result.torque.z, 0.f);

    std::printf("%-24s %s\n", "rotated_probe", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestEquilibrium()
{
    MockWaveGenerator waves(0.f);

    //1m^3 box at half density of water
    WaveGen::Adapters::Mock::MockBody body{};
    body.mass = 500.f;
    body.state.centerOfMass = {0.f, 0.2, 0.f};

    const std::array<Probe, 4> probes =
    {{
        {{-0.5f, 0.f, -0.5f}, 0.25f},
        {{ 0.5f, 0.f, -0.5f}, 0.25f},
        {{-0.5f, 0.f,  0.5f}, 0.25f},
        {{ 0.5f, 0.f,  0.5f}, 0.25f}
    }};

    BuoyancyParams params;
    params.damping = 1000.f;

    const float dt = 1.f / 60.f;

    for (int step = 0; step < 600; ++step)
    {
        const BuoyancyResult result = SolveBuoyancy(waves, body.state, probes,params);
        WaveGen::Adapters::Mock::Intergrate(body,result, params.gravity, dt);
    }

    const bool passed = NearEqual(body.state.centerOfMass.y, 0.f, 0.01f) &&
                        NearEqual(body.state.linearVelocity.y, 0.f, 0.01f);

    std::printf("  Height: %.4f m, velocity: %.4f m/s\n",
            body.state.centerOfMass.y, body.state.linearVelocity.y);
    std::printf("%-24s %s\n", "equilibrium", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestSelfLeveling()
{
    MockWaveGenerator waves(0.f);

    WaveGen::Adapters::Mock::MockBody body
    {
        .mass = 500.f,
        .inertia = 500.f / 6.f,
    };
    body.state.rotation = {0.f, 0.f, 0.1305262f, 0.9914449f};

    const std::array<Probe, 4> probes =
    {{
        {{-0.5f, 0.f, -0.5f}, 0.25f},
        {{ 0.5f, 0.f, -0.5f}, 0.25f},
        {{-0.5f, 0.f,  0.5f}, 0.25f},
        {{ 0.5f, 0.f,  0.5f}, 0.25f}
    }};

    BuoyancyParams params{
        .damping = 1000.f
    };

    const float dt = 1.f / 60.f;
    for (int step = 0; step < 600; ++step)
    {
        const BuoyancyResult result = SolveBuoyancy(waves, body.state, probes, params);
        WaveGen::Adapters::Mock::Intergrate(body,result,params.gravity, dt);
    }

    const WaveGen::Vector3 up = WaveGen::Rotate(body.state.rotation, {0.f,1.f,0.f});

    const bool passed = NearEqual(up.x, 0.f, 0.01f) &&
                        NearEqual(up.z, 0.f, 0.01f) &&
                        up.y > 0.f &&
                        NearEqual(body.state.angularVelocity.z, 0.f, 0.01f);

        std::printf("  Up: %.4f, %.4f, %.4f\n", up.x, up.y, up.z);
        std::printf("%-24s %s\n", "self_leveling", passed ? "PASS" : "FAIL");

    return passed;
}

static bool TestWaveFollowing()
{
    WaveGen::Waves::SineSettings settings
    {
        .wavelength = 12.f,
        .speed = 3.f,
        .dirZ = 0.65f
    };

    WaveGen::Waves::SineWaveGenerator waves(settings);

    WaveGen::Adapters::Mock::MockBody body
    {
        .mass = 500.f,
        .inertia = 500.f / 6.f
    };

    const std::array<Probe, 4> probes =
    {{
        {{-0.5f, 0.f, -0.5f}, 0.25f},
        {{ 0.5f, 0.f, -0.5f}, 0.25f},
        {{-0.5f, 0.f,  0.5f}, 0.25f},
        {{ 0.5f, 0.f,  0.5f}, 0.25f}
    }};

    BuoyancyParams params{.damping = 1000.f};

    constexpr float dt = 1.f / 60.f;
    float previousHeight = 0.f;
    float firstCrossing = 0.f;
    float lastCrossing = 0.f;
    int crossings = 0;
    float lowest = 0.f;
    float highest = 0.f;

    for (int step = 0; step < 1800; ++step)
    {
        waves.Update(dt);
        const BuoyancyResult result = SolveBuoyancy(waves, body.state, probes, params);
        WaveGen::Adapters::Mock::Intergrate(body,result, params.gravity, dt);

        const float time = static_cast<float>(step + 1) * dt;
        const float height = body.state.centerOfMass.y;

        if (time > 10.f) //no startup motion
        {
            lowest = std::min(lowest, height);
            highest = std::max(highest, height);

            if (previousHeight < 0.f && height >= 0.f) //crossing up
            {
                const float crossing = time - dt * height / (height - previousHeight);

                //est of crossing time btween 2 steps
                if (crossings == 0)
                    firstCrossing = crossing;
                lastCrossing = crossing;
                ++crossings;
            }
        }
        previousHeight = height;
    }

    const float period = crossings > 1 ? (lastCrossing - firstCrossing) / static_cast<float>(crossings - 1) : 0.f;

    const float expectedPeriod = settings.wavelength / settings.speed;
    const float bobHeight = highest - lowest;

    const bool passed = NearEqual(period, expectedPeriod, 0.05f) && bobHeight> 1.f;

    std::printf("  Period: %.4f s, bob height: %.4f m, crossings: %d\n", period, bobHeight, crossings);
    std::printf("%-24s %s\n", "wave_following", passed ? "PASS" : "FAIL");

    return passed;
}

static bool testTilt()
{
    WaveGen::Waves::SineSettings settings
    {
        .wavelength = 12.f,
        .speed = 3.f,
        .dirZ = 0.65f
    };

    WaveGen::Waves::SineWaveGenerator waves(settings);

    WaveGen::Adapters::Mock::MockBody body
    {
        .mass = 500.f,
        .inertia = 500.f / 6.f
    };

    constexpr float dt = 1.f / 60.f;
    float largestError = 0.f;
    float largestTilt = 0.f;



    const std::array<Probe, 4> probes =
    {{
        {{-0.5f, 0.f, -0.5f}, 0.25f},
        {{ 0.5f, 0.f, -0.5f}, 0.25f},
        {{-0.5f, 0.f,  0.5f}, 0.25f},
        {{ 0.5f, 0.f,  0.5f}, 0.25f}
    }};

    BuoyancyParams params{.damping = 500.f};

    for (int step = 0; step < 1800; ++step)
    {
        waves.Update(dt);
        const BuoyancyResult result = SolveBuoyancy(waves, body.state, probes, params);
        WaveGen::Adapters::Mock::Intergrate(body,result, params.gravity, dt);

        if (static_cast<float>(step) * dt > 10.f)
        {
            const WaveGen::Vector3 up = WaveGen::Rotate(body.state.rotation, {0.f,1.f,0.f});
            const WaveGen::Vector3 normal = waves.GetNormalAt(body.state.centerOfMass.x, body.state.centerOfMass.z);

            largestError = std::max(largestError, angleDegrees(up, normal));
            largestTilt = std::max(largestTilt, angleDegrees(up, {0.f, 1.f, 0.f}));
        }
    }

    const bool passed = largestError < 5.f && largestTilt > 20.f;

    std::printf("  Largest tilt: %.2f deg, largest error: %.2f deg\n", largestTilt, largestError);
    std::printf("%-24s %s\n", "tilt", passed ? "PASS" : "FAIL");

    return passed;

}

static bool TestMockAdapter()
{
    WaveGen::Adapters::Mock::MockWorld world;

    WaveGen::Adapters::Mock::MockBody body
    {
        .mass = 500.f,
        .inertia = 500.f / 6.f
    };

    const wavegen_body_handle handle = world.Add(body);
    const wavegen_physics_adapter adapter = world.MakeAdapter();

    const wavegen_vec3 force{500.f, 500.f * 9.81, 0.f};
    const wavegen_vec3 torque{0.f,0.,0.f};

    bool passed = adapter.is_valid(adapter.user_data, handle) == 1;
    passed &= adapter.wake(adapter.user_data, handle) == WAVEGEN_OK;
    passed &= adapter.apply_force_torque(adapter.user_data, handle, &force, &torque) == WAVEGEN_OK;

    world.Step(9.81f, 1.f);

    wavegen_body_state state{};
    state.size = sizeof(state);

    passed &= adapter.read_state(adapter.user_data, handle, &state) == WAVEGEN_OK;
    passed &= NearEqual(state.linear_velocity.x, 1.f) && NearEqual(state.linear_velocity.y, 0.f);

    //the force must not carry over, only gravity acts now
    world.Step(9.81f, 1.f);
    passed &= adapter.read_state(adapter.user_data, handle, &state) == WAVEGEN_OK;
    passed &= NearEqual(state.linear_velocity.x, 1.f) && NearEqual(state.linear_velocity.y, -9.81f);

    //a removed body us rejected by every func
    world.Remove(handle);
    passed &= adapter.is_valid(adapter.user_data, handle) == 0;
    passed &= adapter.read_state(adapter.user_data, handle, &state) == WAVEGEN_ERR_INVALID_ARG;
    passed &= adapter.apply_force_torque(adapter.user_data, handle, &force, &torque) == WAVEGEN_ERR_INVALID_ARG;
    passed &= adapter.wake(adapter.user_data, handle) == WAVEGEN_ERR_INVALID_ARG;

    passed &= world.Add(body) != handle;

    std::printf("%-24s %s\n", "mock_adapter", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestInvalidHandle()
{
    MockWaveGenerator waves(0.f);
    WaveGen::Adapters::Mock::MockWorld physics;

    WaveGen::Adapters::Mock::MockBody body
    {
        .mass = 500.f,
        .inertia = 500.f / 6.f,
    };
    body.state.centerOfMass = {0.f, -1.f, 0.f}; //cube is fully under water

    const wavegen_body_handle destroyed = physics.Add(body);
    const wavegen_body_handle alive = physics.Add(body);

    BuoyancyWorld buoyancy(waves, physics.MakeAdapter());

    const std::array<Probe, 1> probes =
    {{
        {WaveGen::Vector3(0.f,0.f,0.f), 1.f}
    }};

    bool passed = buoyancy.Register(destroyed,probes,BuoyancyParams{}) == WAVEGEN_OK;
    passed &= buoyancy.Register(alive, probes, BuoyancyParams{}) == WAVEGEN_OK;

    physics.Remove(destroyed); // still in the buoyancy world
    constexpr float dt = 1.f / 60.f;
    passed &= buoyancy.Step(dt) == WAVEGEN_OK;
    physics.Step(9.81f, dt);

    const auto* remaining = physics.Find(alive);
    passed &= remaining && NearEqual(remaining->state.linearVelocity.y, 9.81f * dt);

    passed &= buoyancy.Register(destroyed, probes, BuoyancyParams{}) == WAVEGEN_ERR_INVALID_ARG;
    passed &= buoyancy.Unregister(destroyed) == WAVEGEN_OK;
    passed &= buoyancy.Unregister(destroyed) == WAVEGEN_ERR_INVALID_ARG;

    std::printf("%-24s %s\n", "invalid_handle", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullHalfSubmergd()
{
    MockWaveGenerator waves(0.f);
    BodyState body{};
    body.centerOfMass = {0.f, 0.f, 0.f};

    const Hull hull = MakeCubeHull(1.f);
    BuoyancyParams params{};

    const BuoyancyResult result = SolveHull(waves, body, hull, params);

    const float expected = params.waterDensity * params.gravity * 4.f * 1.f; //39 240 N

    const bool forceCorrect = NearEqual(result.force.y, expected, expected * 0.01f);
    const bool horizontalZero = NearEqual(result.force.x, 0.f, 0.5f) && NearEqual(result.force.z, 0.f, 0.5f);

    const bool torqueZero = NearEqual(result.torque.x, 0.f, 0.5f) &&
                            NearEqual(result.torque.y, 0.f, 0.5f) &&
                            NearEqual(result.torque.z, 0.f, 0.5f);

    const bool passed = forceCorrect && horizontalZero && torqueZero;

    std::printf(" Expected force: %.1f N, actual: %.1f N\n", expected, result.force.y);
    std::printf("%-24s %s\n", "hull_half_submerged", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullDry()
{
    MockWaveGenerator waves(0.f);
    BodyState body{};
    body.centerOfMass = {0.f, 5.f, 0.f};

    const Hull hull = MakeCubeHull(1.f);
    const BuoyancyResult result = SolveHull(waves, body, hull, BuoyancyParams{});

    const bool passed = NearEqual(result.force.x, 0.f) && NearEqual(result.force.y, 0.f) &&
                        NearEqual(result.force.z, 0.f) && NearEqual(result.torque.y, 0.f);

    std::printf("%-24s %s\n", "hull_dry", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullFullSubmerged()
{
    MockWaveGenerator waves(0.f);
    BodyState body{};
    body.centerOfMass = {0.f, -5.f, 0.f};
    const Hull hull = MakeCubeHull(1.f);
    const BuoyancyParams params{};

    const BuoyancyResult result = SolveHull(waves, body, hull, params);

    const float expected = params.waterDensity * params.gravity * 8.f; // 8 m^3 = 78 480 N

    const bool passed = NearEqual(result.force.y, expected, expected * 0.01f) &&
                    NearEqual(result.torque.x, 0.f, 0.5f) &&
                    NearEqual(result.torque.z, 0.f, 0.5f);

    std::printf("  Expected force: %.1f N, actual: %.1f N\n", expected, result.force.y);
    std::printf("%-24s %s\n", "hull_fully_submerged", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullValidation()
{
    const Hull good = MakeCubeHull(1.f);
    bool passed = IsValidHull(good);

    Hull flipped = good;

    for (size_t i = 0; i < flipped.indices.size(); ++i += 3)
        std::swap(flipped.indices[i + 1], flipped.indices[i + 2]);

    passed &= !IsValidHull(flipped);

    Hull open = good;
    open.indices.resize(good.indices.size() - 3);
    passed &= !IsValidHull(open);

    Hull outOfRange = good;
    outOfRange.indices[0] = 99;
    passed &= !IsValidHull(outOfRange);

    std::printf("%-24s %s\n", "hull_validation", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullRighting()
{
    constexpr float roll = 0.05f; //about 2.9 deg

    const BuoyancyResult flat = SolveRolledBarge(0.f);
    const BuoyancyResult rolledPos = SolveRolledBarge(roll);
    const BuoyancyResult rolledNeg = SolveRolledBarge(-roll);

    const BuoyancyParams params{};
    const float expectedLift = params.waterDensity * params.gravity * 36.f * 0.3f; //about 105 948

    const bool flatLevel = NearEqual(flat.torque.y, 0.f, 0.5f);
    const bool righting = rolledPos.torque.z < 0.f && rolledNeg.torque.z > 0.f;
    const bool symmetric = NearEqual(rolledPos.torque.z, -rolledNeg.torque.z, std::abs(rolledPos.torque.z) * 0.01f);
    const bool lift = NearEqual(rolledPos.force.y, expectedLift, expectedLift * 0.01f);

    const bool passed = flatLevel && righting && symmetric && lift;

    std::printf("  Torque z at +roll: %.1f, at -roll: %.1f N*m\n", rolledPos.torque.z, rolledNeg.torque.z);
    std::printf("%-24s %s\n", "hull_righting", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullClipping()
{
    const BuoyancyParams params{};
    const float sqrt2 = std::sqrt(2.f);

    BodyState body{};
    body.rotation.z = std::sin(std::numbers::pi_v<float> / 8.f); //45 deg
    body.rotation.w = std::cos(std::numbers::pi_v<float> / 8.f);

    bool passed = true;

    for (const float waterHieght : {-1.2f, -0.8f, -0.4f, 0.f})
    {
        MockWaveGenerator waves(waterHieght);

        const float d = waterHieght + sqrt2;
        const float expected = params.waterDensity * params.gravity * 2.f * d * d;

        const BuoyancyResult result = SolveHull(waves, body, MakeCubeHull(1.f), params);

        const bool ok = NearEqual(result.force.y, expected, expected * 0.01f);
        passed &= ok;

        std::printf("  water %.1f: expected %.1f N, actual %.1f N %s\n",
                    waterHieght, expected, result.force.y, ok ? "" : "<-- off");
    }

    std::printf("%-24s %s\n", "hull_clipping", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullWaterlineEdgeCases()
{
    BodyState body{};
    const Hull cube = MakeCubeHull(1.f);
    const BuoyancyParams params{};

    MockWaveGenerator atBottom(-1.f);
    const BuoyancyResult dry = SolveHull(atBottom, body, cube, params);

    MockWaveGenerator atTop(1.f);
    const BuoyancyResult full = SolveHull(atTop, body, cube, params);

    const float expectedFull = params.waterDensity * params.gravity * 4.f * 2.f; //expected 78 480 N

    const bool passed = std::isfinite(dry.force.y) && NearEqual(dry.force.y, 0.f) &&
                        std::isfinite(full.force.y) && NearEqual(full.force.y, expectedFull, expectedFull * 0.01f) &&
                        std::isfinite(full.torque.x) && std::isfinite(full.torque.z);

    std::printf("%-24s %s\n", "hull_waterline_edge", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullTiltPresure()
{
    MockWaveGenerator waves(0.f);

    BodyState body{};
    const float half = std::numbers::pi_v<float> / 18.f; // half of 20 deg
    body.rotation.z = std::sin(half);
    body.rotation.w = std::cos(half);

    const BuoyancyResult r = SolveHull(waves, body, MakeCubeHull(1.f), BuoyancyParams{});

    const bool passed = NearEqual(r.force.y, 39240.f, 392.f) &&
                        NearEqual(r.force.x, 0.f, 0.5f) && NearEqual(r.force.z, 0.f, 0.5f) &&
                        NearEqual(r.torque.z, 1940.5f, 19.f) && NearEqual(r.torque.x, 0.f, 0.5f);

    std::printf("%-24s %s\n", "hull_tilted_pressure", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestHullDrag()
{
    MockWaveGenerator waves(0.f);
    BodyState body{};
    body.centerOfMass = {0.f, -5.f, 0.f}; //fully under watter
    body.linearVelocity = {2.f, 0.f, 0.f};
    const Hull cube = MakeCubeHull(1.f);

    const BuoyancyResult pressure = SolveHull(waves, body, cube, BuoyancyParams{}, {1.f, 0.f});
    const BuoyancyResult skin = SolveHull(waves, body, cube, BuoyancyParams{}, {0.f, 0.01f});

    body.linearVelocity = {0.f, 0.f, 0.f};

    const BuoyancyResult still = SolveHull(waves, body, cube, BuoyancyParams{}, {1.f, 0.01f});

    const bool passed = NearEqual(pressure.force.x, -16000.f, 10.f) &&
                        NearEqual(skin.force.x, -320.f, 1.f) &&
                        NearEqual(still.force.x, 0.f, 0.5f);

    std::printf("%-24s %s\n", "hull_drag", passed ? "PASS" : "FAIL");
    return passed;
}

static WaveGen::Waves::GerstnerSettings MakeBeeWaves()
{
    WaveGen::Waves::GerstnerSettings settings;
    settings.waves =
    {
        {0.9f, 30.f, 1.f, 0.f, 0.9f},
        {0.45f, 18.f, 0.7f, 0.7f, 0.8f},
        {0.2f, 10.f, 0.2f, -1.f, 0.7f},
    };
    return settings;
}

static bool TestGerstnerParamChangesHeight()
{
    using WaveGen::Waves::GerstnerWaveGenerator;

    // speed, then amplitude, wavelength, direction, choppiness per wave
    constexpr float values[] =
    {
        2.f,
        1.2f, 22.f, 90.f, 0.4f,
        0.7f, 14.f, 135.f, 0.3f,
        0.5f, 7.f, 45.f, 0.1f,
    };

    bool passed = GerstnerWaveGenerator(MakeBeeWaves()).GetParamCount() == std::size(values);

    for (int i = 0; i < std::size(values); ++i)
    {
        GerstnerWaveGenerator before(MakeBeeWaves());
        GerstnerWaveGenerator after(MakeBeeWaves());

        passed &= after.SetParam(i, values[i]);
        passed &= NearEqual(after.GetParam(i), values[i], 0.001f);

        before.Update(1.f);
        after.Update(1.f);

        float largest = 0.f;
        for (float x = -20; x <= 20.f; x += 3.7f)
            for (float z = -20; z <= 20.f; z += 4.3f)
                largest = std::max(largest, std::abs(after.GetHeightAt(x,z) - before.GetHeightAt(x,z)));

        if (largest <= 0.005f)
        {
            std::printf("  %s did not change the height\n", after.GetParamInfo(i).name);
            passed = false;
        }
    }

    std::printf("%-24s %s\n", "gerstner_param_height", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestGerstnerParamSteepness()
{
    WaveGen::Waves::GerstnerWaveGenerator waves(MakeBeeWaves());
    bool passed = true;

    for (size_t wave = 0; wave < 3; ++wave)
    {
        passed &= waves.SetParam(1 + wave * 4, 5.f); //amplitude
        passed &= waves.SetParam(2 + wave * 4, 1.f); //wavelength
        passed &= waves.SetParam(4 + wave * 4, 1.f); //choppiness
    }

    float steepness = 0.f;
    for (size_t wave = 0; wave < 3; ++wave)
    {
        const float k = 2.f * std::numbers::pi_v<float> / waves.GetParam(2 + wave * 4);
        steepness += waves. GetParam(4 + wave * 4) * waves.GetParam(1 + wave * 4) * k;
    }
    passed &= steepness <= WaveGen::Waves::GerstnerWaveGenerator::kMaxSteepness + 0.001f;

    for (size_t wave = 0; wave < 3; ++wave)
        passed &= waves.SetParam(1 + wave * 4, 0.01f);

    passed &= NearEqual(waves.GetParam(4), 1.f, 0.001f);

    std::printf("%-24s %s\n", "gerstner_param_steep", passed ? "PASS" : "FAIL");
    return passed;
}

static bool TestGerstnerParamInvalid()
{
    WaveGen::Waves::GerstnerWaveGenerator waves(MakeBeeWaves());

    bool passed = !waves.SetParam(1, std::nanf(""));
    passed &= NearEqual(waves.GetParam(1), 0.9f);
    passed &= !waves.SetParam(waves.GetParamCount(), 1.f);

    passed &= waves.SetParam(2, -5.f); // wavelength is clamped, never 0 or below
    passed &= NearEqual(waves.GetParam(2), 1.f);

    std::printf("%-24s %s\n", "gerstner_param_invalid", passed ? "PASS" : "FAIL");
    return passed;
}

#pragma endregion tests

int main()
{
    int passed = 0;
    constexpr int total = 28;

    passed += TestBuoyancyForce();
    passed += TestPartialSubmersion();
    passed += TestVerticalDamping();
    passed += TestHorizontalDrag();
    passed += TestTorque();
    passed += TestAngularVelocity();
    passed += TestInvalidProbeVolume();
    passed += TestInvalidSoftDepth();
    passed += TestMultipleProbes();
    passed += TestRotatedProbe();
    passed += TestEquilibrium();
    passed += TestSelfLeveling();
    passed += TestWaveFollowing();
    passed += testTilt();
    passed += TestMockAdapter();
    passed += TestInvalidHandle();
    passed += TestHullHalfSubmergd();
    passed += TestHullDry();
    passed += TestHullFullSubmerged();
    passed += TestHullValidation();
    passed += TestHullRighting();
    passed += TestHullClipping();
    passed += TestHullWaterlineEdgeCases();
    passed += TestHullTiltPresure();
    passed += TestHullDrag();
    passed += TestGerstnerParamChangesHeight();
    passed += TestGerstnerParamSteepness();
    passed += TestGerstnerParamInvalid();

    std::printf("%d / %d passed\n", passed, total);

    return passed == total ? 0 : 1;
}
