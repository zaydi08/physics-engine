#include "instanced_renderer.hpp"

#include <raymath.h>

#include "scene.hpp"

namespace sandbox {

namespace {

// ---------------------------------------------------------------------------------------------
// Shaders (GLSL 3.30, the version raylib uses on desktop).
//
// Trick: each body needs a transform AND a color, but raylib's instancing only passes one
// mat4 per instance. A transform made of scale, rotation and translation always has a
// bottom row of (0, 0, 0, 1), so those four numbers carry no information. We store the
// body's RGB color in the first three, a shape flag (1 = box, 2 = sphere) in the fourth, and
// the vertex shader restores the real bottom row before using the matrix.
// ---------------------------------------------------------------------------------------------

constexpr const char* kVertexShader = R"(
#version 330
in vec3 vertexPosition;
in vec3 vertexNormal;
in mat4 instanceTransform;

uniform mat4 mvp;

out vec3 fragNormal;
out vec3 fragColor;
out vec3 localPos;
flat out float shapeFlag;

void main() {
    mat4 m = instanceTransform;
    fragColor = vec3(m[0][3], m[1][3], m[2][3]);  // color hidden in the bottom row
    shapeFlag = m[3][3];
    m[0][3] = 0.0; m[1][3] = 0.0; m[2][3] = 0.0; m[3][3] = 1.0;  // restore (0,0,0,1)

    // Normals must use the inverse-transpose so they stay perpendicular under stretching.
    fragNormal = normalize(transpose(inverse(mat3(m))) * vertexNormal);
    localPos = vertexPosition;
    gl_Position = mvp * m * vec4(vertexPosition, 1.0);
}
)";

constexpr const char* kFragmentShader = R"(
#version 330
in vec3 fragNormal;
in vec3 fragColor;
in vec3 localPos;
flat in float shapeFlag;

uniform vec3 lightDir;

out vec4 finalColor;

void main() {
    vec3 n = normalize(fragNormal);
    float sun = max(dot(n, -lightDir), 0.0);    // direct light (Lambert)
    float sky = 0.5 + 0.5 * n.y;                // brighter on top, like light from the sky
    vec3 color = fragColor * (0.30 + 0.20 * sky + 0.60 * sun);

    if (shapeFlag > 1.5) {
        // Sphere: two dark bands so you can see it spin.
        if (abs(localPos.x) < 0.08 || abs(localPos.z) < 0.08) color *= 0.72;
    } else {
        // Box: darken pixels near two faces at once, i.e. along the edges: cheap outlines.
        vec3 a = abs(localPos);
        float near_faces = step(0.47, a.x) + step(0.47, a.y) + step(0.47, a.z);
        if (near_faces >= 2.0) color *= 0.6;
    }
    finalColor = vec4(color, 1.0);
}
)";

/// scale -> rotate -> translate, with the color and shape flag packed into the bottom row.
Matrix instance_transform(const phys::Body& body, Vector3 scale, float shape_flag) {
    const Quaternion q{
        static_cast<float>(body.orientation.x), static_cast<float>(body.orientation.y),
        static_cast<float>(body.orientation.z), static_cast<float>(body.orientation.w)};
    Matrix m = MatrixMultiply(
        MatrixMultiply(MatrixScale(scale.x, scale.y, scale.z), QuaternionToMatrix(q)),
        MatrixTranslate(static_cast<float>(body.position.x), static_cast<float>(body.position.y),
                        static_cast<float>(body.position.z)));
    const Color c = unpack_color(body.user_data);
    m.m3 = static_cast<float>(c.r) / 255.0f;
    m.m7 = static_cast<float>(c.g) / 255.0f;
    m.m11 = static_cast<float>(c.b) / 255.0f;
    m.m15 = shape_flag;
    return m;
}

}  // namespace

InstancedRenderer::InstancedRenderer()
    : cube_{GenMeshCube(1.0f, 1.0f, 1.0f)},  // unit cube, scaled per body
      sphere_{GenMeshSphere(1.0f, 16, 24)},  // unit sphere, scaled by radius
      shader_{LoadShaderFromMemory(kVertexShader, kFragmentShader)},
      material_{LoadMaterialDefault()} {
    // Tell raylib which vertex attribute receives the per-instance matrix.
    shader_.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocationAttrib(shader_, "instanceTransform");
    const Vector3 sun = Vector3Normalize({-0.4f, -1.0f, -0.3f});
    SetShaderValue(shader_, GetShaderLocation(shader_, "lightDir"), &sun, SHADER_UNIFORM_VEC3);
    material_.shader = shader_;
}

InstancedRenderer::~InstancedRenderer() {
    // UnloadMaterial would also unload the shader, which we free ourselves, so free only the
    // material's own allocation (its texture-map array) here.
    UnloadShader(shader_);
    MemFree(material_.maps);
    UnloadMesh(sphere_);
    UnloadMesh(cube_);
}

void InstancedRenderer::draw(const phys::World& world) {
    box_transforms_.clear();
    sphere_transforms_.clear();
    for (const phys::Body& b : world.bodies()) {
        std::visit(phys::Overloaded{
                       [&](const phys::Sphere& s) {
                           const auto r = static_cast<float>(s.radius);
                           sphere_transforms_.push_back(instance_transform(b, {r, r, r}, 2.0f));
                       },
                       [&](const phys::Box& box) {
                           const Vector3 size{static_cast<float>(box.half_extents.x * 2),
                                              static_cast<float>(box.half_extents.y * 2),
                                              static_cast<float>(box.half_extents.z * 2)};
                           box_transforms_.push_back(instance_transform(b, size, 1.0f));
                       },
                   },
                   b.shape);
    }
    if (!box_transforms_.empty()) {
        DrawMeshInstanced(cube_, material_, box_transforms_.data(),
                          static_cast<int>(box_transforms_.size()));
    }
    if (!sphere_transforms_.empty()) {
        DrawMeshInstanced(sphere_, material_, sphere_transforms_.data(),
                          static_cast<int>(sphere_transforms_.size()));
    }
}

}  // namespace sandbox
