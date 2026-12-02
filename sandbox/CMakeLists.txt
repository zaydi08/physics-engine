add_executable(sandbox
    src/camera.cpp
    src/instanced_renderer.cpp
    src/main.cpp
    src/render.cpp
    src/scene.cpp
    src/tools.cpp
    src/ui.cpp)
# rlimgui brings raylib with it (PUBLIC), so raylib is not listed again here.
target_link_libraries(sandbox PRIVATE phys::phys rlimgui)
phys_set_warnings(sandbox)
