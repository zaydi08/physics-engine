add_executable(phys_bench bench_world.cpp)
target_link_libraries(phys_bench PRIVATE phys::phys benchmark::benchmark_main)
phys_set_warnings(phys_bench)
