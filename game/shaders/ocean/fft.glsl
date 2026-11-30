#[compute]
#version 450

// In-place unnormalised inverse transform, sum_m X[m] e^(+2 pi i m n / N), of every line of every
// packed spectrum: one workgroup per line, radix-2 Stockham passes in shared memory. Each
// workgroup reads its whole line before it writes, so lines never overlap and in place is safe.

layout(local_size_x = 128, local_size_y = 1, local_size_z = 1) in;

const uint N = 256u;
const uint HALF = N / 2u;
const uint CELLS = N * N;
const uint FIELDS = 4u;
const float PI = 3.14159265358979323846;

layout(set = 0, binding = 0, std430) restrict buffer Spectra {
    vec2 spectrum[];
};

layout(push_constant, std430) uniform Params {
    // 0 transforms along each row (x), 1 along each column (y).
    uint vertical;
    uint pad0;
    uint pad1;
    uint pad2;
} params;

shared vec2 lines[2][N];

vec2 cmul(vec2 a, vec2 b) {
    return vec2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

void main() {
    const uint t = gl_LocalInvocationID.x;
    const uint line = gl_WorkGroupID.x;
    const uint base = (gl_WorkGroupID.z * FIELDS + gl_WorkGroupID.y) * CELLS;
    const uint stride = params.vertical != 0u ? N : 1u;
    const uint start = base + (params.vertical != 0u ? line : line * N);

    lines[0][t] = spectrum[start + t * stride];
    lines[0][t + HALF] = spectrum[start + (t + HALF) * stride];

    uint src = 0u;
    for (uint p = 1u; p < N; p <<= 1u) {
        memoryBarrierShared();
        barrier();
        const uint k = t & (p - 1u);
        const float angle = PI * float(k) / float(p);
        const vec2 u0 = lines[src][t];
        const vec2 u1 = cmul(lines[src][t + HALF], vec2(cos(angle), sin(angle)));
        const uint j = (t << 1u) - k;
        lines[1u - src][j] = u0 + u1;
        lines[1u - src][j + p] = u0 - u1;
        src = 1u - src;
    }
    memoryBarrierShared();
    barrier();

    spectrum[start + t * stride] = lines[src][t];
    spectrum[start + (t + HALF) * stride] = lines[src][t + HALF];
}
