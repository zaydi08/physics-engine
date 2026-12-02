#pragma once

// Draws every body with GPU INSTANCING: one draw call per shape type instead of one (or two)
// per body.
//
// WHY IT'S FASTER: the old path called DrawCube + DrawCubeWires for each body. Every call
// goes through the CPU-side batching code, and every rotated body forces raylib to flush its
// batch (rlPushMatrix/rlPopMatrix). With thousands of bodies the CPU spends the whole frame
// talking to the GPU. Instancing sends ONE mesh plus an array of per-body transforms; the GPU
// then draws the mesh N times, reading a different transform each time.
//
// It also adds simple lighting (one sun plus sky light) in a custom shader, so shapes look
// solid instead of flat.

#include <vector>

#include <raylib.h>

#include "phys/world.hpp"

namespace sandbox {

class InstancedRenderer {
public:
    /// Creates the GPU resources (meshes, shader). Needs an open window (an OpenGL context).
    InstancedRenderer();
    /// Frees them again. RAII: the GPU resources live exactly as long as this object.
    ~InstancedRenderer();

    // GPU handles must not be duplicated (two owners would free them twice), so this type
    // can't be copied or moved. Rule of five: we declared a destructor, so we decide these too.
    InstancedRenderer(const InstancedRenderer&) = delete;
    InstancedRenderer& operator=(const InstancedRenderer&) = delete;
    InstancedRenderer(InstancedRenderer&&) = delete;
    InstancedRenderer& operator=(InstancedRenderer&&) = delete;

    /// Draws all bodies. Call inside BeginMode3D/EndMode3D.
    void draw(const phys::World& world);

private:
    Mesh cube_{};
    Mesh sphere_{};
    Shader shader_{};
    Material material_{};

    // Reused every frame: clear() keeps the capacity, so after the first frames there are no
    // heap allocations in the render loop.
    std::vector<Matrix> box_transforms_;
    std::vector<Matrix> sphere_transforms_;
};

}  // namespace sandbox
