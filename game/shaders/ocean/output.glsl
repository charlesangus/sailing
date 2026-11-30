#[compute]
#version 450

// The transformed fields to textures, one layer per cascade, in Godot's world frame (frames.hpp):
// texel (u, v) is the undisplaced point at Godot (x, z) = (u, v) * patch / N, i.e. core grid row
// (N - v) mod N, so a material samples at world.xz / patch with no frame change of its own.
//   displacement: (east, up, south) displacement in m, the height in .y
//   slope: dh/dx and dh/dz in Godot axes
//   jacobian: det of the horizontal map x -> x + D(x); below 1 where the surface compresses

layout(local_size_x = 16, local_size_y = 16, local_size_z = 1) in;

const uint N = 256u;
const uint CELLS = N * N;
const uint FIELDS = 4u;

layout(set = 0, binding = 0, std430) restrict readonly buffer Spectra {
    vec2 spectrum[];
};

layout(set = 0, binding = 1, rgba32f) uniform restrict writeonly image2DArray displacement_image;
layout(set = 0, binding = 2, rg32f) uniform restrict writeonly image2DArray slope_image;
layout(set = 0, binding = 3, r32f) uniform restrict writeonly image2DArray jacobian_image;

void main() {
    const uint u = gl_GlobalInvocationID.x;
    const uint v = gl_GlobalInvocationID.y;
    const uint cascade = gl_GlobalInvocationID.z;
    const uint row = (N - v) & (N - 1u);

    const uint at = cascade * FIELDS * CELLS + row * N + u;
    const vec2 displacement = spectrum[at];
    const vec2 height_dxdy = spectrum[at + CELLS];
    const vec2 slope = spectrum[at + 2u * CELLS];
    const vec2 dxdx_dydy = spectrum[at + 3u * CELLS];

    const float jacobian = (1.0 + dxdx_dydy.x) * (1.0 + dxdx_dydy.y) - height_dxdy.y * height_dxdy.y;

    const ivec3 texel = ivec3(int(u), int(v), int(cascade));
    imageStore(displacement_image, texel, vec4(displacement.x, height_dxdy.x, -displacement.y, 0.0));
    imageStore(slope_image, texel, vec4(slope.x, -slope.y, 0.0, 0.0));
    imageStore(jacobian_image, texel, vec4(jacobian, 0.0, 0.0, 0.0));
}
