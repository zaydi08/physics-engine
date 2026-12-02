add_library(phys
    src/collision.cpp
    src/dynamics.cpp
    src/solver.cpp
    src/sphere_box.cpp
    src/world.cpp)
add_library(phys::phys ALIAS phys)

target_include_directories(phys PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(phys PUBLIC cxx_std_23)
phys_set_warnings(phys)

if(PHYS_DOUBLE_PRECISION)
    target_compile_definitions(phys PUBLIC PHYS_DOUBLE_PRECISION)
endif()
