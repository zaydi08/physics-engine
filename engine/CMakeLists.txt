add_library(phys
    src/broad_phase.cpp
    src/collision.cpp
    src/dynamics.cpp
    src/forces.cpp
    src/raycast.cpp
    src/solver.cpp
    src/sphere_box.cpp
    src/thread_pool.cpp
    src/world.cpp)
add_library(phys::phys ALIAS phys)

target_include_directories(phys PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(phys PUBLIC cxx_std_23)

# std::thread needs the platform thread library (-pthread on Linux).
find_package(Threads REQUIRED)
target_link_libraries(phys PUBLIC Threads::Threads)
phys_set_warnings(phys)

if(PHYS_DOUBLE_PRECISION)
    target_compile_definitions(phys PUBLIC PHYS_DOUBLE_PRECISION)
endif()
