cmake_minimum_required(VERSION 3.21)

project(WaveGen VERSION 1.0.0 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)


set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

# Runner + C header test are only built when WaveGen is the top-level project.
# When it is pulled into another project (e.g. Bee) via add_subdirectory they are skipped.
option(WAVEGEN_BUILD_TOOLS "Build WaveGenRunner and the C header check" ${PROJECT_IS_TOP_LEVEL})

option(WAVEGEN_BUILD_SHARED "Build WaveGen as a shared library" ON)
if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(WAVEGEN_SOURCES
        src/capi/wavegen_capi.cpp
        src/capi/wavegen_buoyancy_capi.cpp
        src/core/buoyancy/SurfaceQuery.cpp
        src/core/buoyancy/BuoyancySolver.cpp
        src/core/buoyancy/BuoyancyWorld.cpp
        src/core/buoyancy/HullSolver.cpp
        src/core/waves/GerstnerWaveGenerator.cpp
        src/core/waves/SineWaveGenerator.cpp
)

if (WAVEGEN_BUILD_SHARED)
    add_library(WaveGen SHARED ${WAVEGEN_SOURCES})
else()
    add_library(WaveGen STATIC ${WAVEGEN_SOURCES})
    target_compile_definitions(WaveGen PUBLIC WAVEGEN_STATIC)
endif ()
add_library(WaveGen::WaveGen ALIAS WaveGen)

target_compile_definitions(WaveGen PRIVATE WAVEGEN_BUILDING)

target_include_directories(WaveGen
        PUBLIC  ${PROJECT_SOURCE_DIR}/plugin_api/include
        PRIVATE ${PROJECT_SOURCE_DIR}/src
)

if (CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(WaveGen PRIVATE -fexceptions)
endif ()

if(WAVEGEN_BUILD_TOOLS)
    enable_testing()

    add_executable(WaveGenRunner
            src/main.cpp
    )

    add_executable(buoyancy_tests
            tests/buoyancy/buoyancy_tests.cpp
            src/core/buoyancy/BuoyancySolver.cpp
            src/core/buoyancy/SurfaceQuery.cpp
            src/core/buoyancy/BuoyancyWorld.cpp
            src/core/buoyancy/HullSolver.cpp
            src/core/waves/SineWaveGenerator.cpp
            src/core/waves/GerstnerWaveGenerator.cpp
    )

    target_include_directories(buoyancy_tests PRIVATE
            ${PROJECT_SOURCE_DIR}/plugin_api/include
            ${PROJECT_SOURCE_DIR}/src
            ${PROJECT_SOURCE_DIR}/tests/buoyancy
    )

    add_test(NAME buoyancy_tests COMMAND buoyancy_tests)

    add_executable(c_header_check tests/c_header_check.c)
    target_link_libraries(c_header_check PRIVATE WaveGen)

    add_test(NAME c_header_check COMMAND c_header_check)
endif()

option(WAVEGEN_BUILD_JOLT_ADAPTER "Build the Jolt physics adapter" OFF)

if(WAVEGEN_BUILD_JOLT_ADAPTER)
    if(NOT TARGET Jolt)
        message(FATAL_ERROR "Jolt target is required for the Jolt adapter")
    endif()

    add_library(WaveGenJoltAdapter STATIC
            ${PROJECT_SOURCE_DIR}/src/adapters/jolt/JoltAdapter.cpp
    )

    target_include_directories(WaveGenJoltAdapter PUBLIC
            ${PROJECT_SOURCE_DIR}/src/adapters/jolt
    )

    target_link_libraries(WaveGenJoltAdapter PUBLIC
            WaveGen::WaveGen
            Jolt
    )
endif()