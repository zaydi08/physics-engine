add_executable(sandbox
    src/camera.cpp
    src/main.cpp
    src/render.cpp
    src/scene.cpp
    src/tools.cpp
    src/ui.cpp)
target_link_libraries(sandbox PRIVATE phys::phys raylib rlimgui)
phys_set_warnings(sandbox)
