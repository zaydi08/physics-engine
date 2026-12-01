cmake_minimum_required(VERSION 3.25)

project(PhysicsEngine
    VERSION 0.1.0
    DESCRIPTION "Real-time 3D rigid-body physics engine"
    LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(PHYS_BUILD_SANDBOX      "Build the 3D visualizer app"  ON)
option(PHYS_BUILD_TESTS        "Build unit tests"             ON)
option(PHYS_BUILD_BENCHMARKS   "Build benchmarks"             ON)
option(PHYS_ENABLE_SANITIZERS  "Enable ASan + UBSan"          OFF)
option(PHYS_WARNINGS_AS_ERRORS "Treat warnings as errors"     OFF)
option(PHYS_DOUBLE_PRECISION   "Simulate with double instead of float" OFF)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# Sanitizers must come before dependencies so every target is instrumented.
include(Sanitizers)
include(Dependencies)
include(CompilerWarnings)

add_subdirectory(engine)

if(PHYS_BUILD_SANDBOX)
    add_subdirectory(sandbox)
endif()

if(PHYS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(PHYS_BUILD_BENCHMARKS)
    add_subdirectory(bench)
endif()
