add_executable(phys_tests
    test_aabb.cpp
    test_broad_phase.cpp
    test_collision.cpp
    test_dynamics.cpp
    test_forces.cpp
    test_inertia.cpp
    test_mat3.cpp
    test_quat.cpp
    test_raycast.cpp
    test_sleep.cpp
    test_solver.cpp
    test_vec3.cpp
    test_world.cpp)
target_link_libraries(phys_tests PRIVATE phys::phys Catch2::Catch2WithMain)
phys_set_warnings(phys_tests)

include(Catch)
catch_discover_tests(phys_tests)
