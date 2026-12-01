add_executable(sandbox src/main.cpp)
target_link_libraries(sandbox PRIVATE phys::phys raylib)
phys_set_warnings(sandbox)
