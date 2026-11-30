#[compute]
#version 450

// h(k, t) = h0(k) e^(-i omega t) + conj(h0(-k)) e^(i omega t) for every cell of every cascade,
// read from the centred h0 grid and written in FFT order as four packed spectra per cascade, each
// the transform of two real fields A + iB:
//   0: x and y displacement   1: height and d(Dx)/dy   2: dh/dx and dh/dy   3: d(Dx)/dx and d(Dy)/dy
// in core axes (x east, y north), with the displacement and its sign as in heightfield.cpp.

layout(local_size_x = 16, local_size_y = 16, local_size_z = 1) in;

const uint N = 256u;
const uint CELLS = N * N;
const uint FIELDS = 4u;
const float TAU = 6.28318530717958647692;

layout(set = 0, binding = 0, std430) restrict readonly buffer Amplitudes {
    vec2 h0[];
};

layout(set = 0, binding = 1, std430) restrict writeonly buffer Spectra {
    vec2 spectrum[];
};

layout(push_constant, std430) uniform Params {
    vec4 patch_m;
    // The time arrives split into whole and fractional seconds so the phase can be reduced to one
    // cycle before sin and cos, whose precision collapses on large arguments on many GPUs.
    float time_whole;
    float time_frac;
    float choppiness;
    float gravity;
} params;

vec2 cmul(vec2 a, vec2 b) {
    return vec2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

void main() {
    const uint col = gl_GlobalInvocationID.x;
    const uint row = gl_GlobalInvocationID.y;
    const uint cascade = gl_GlobalInvocationID.z;

    const float dk = TAU / params.patch_m[cascade];
    const vec2 k = vec2(float(int(col) - int(N / 2u)), float(int(row) - int(N / 2u))) * dk;
    const float k_len = length(k);

    const uint base = cascade * CELLS;
    const vec2 a = h0[base + row * N + col];
    const vec2 m = h0[base + ((N - row) & (N - 1u)) * N + ((N - col) & (N - 1u))];
    const vec2 b = vec2(m.x, -m.y);

    const float cycles_per_s = sqrt(params.gravity * k_len) / TAU;
    const float whole = cycles_per_s * params.time_whole;
    const float whole_error = fma(cycles_per_s, params.time_whole, -whole);
    const float phase = TAU * fract(fract(whole) + whole_error + cycles_per_s * params.time_frac);
    const vec2 rot = vec2(cos(phase), sin(phase));

    const vec2 h = cmul(a, vec2(rot.x, -rot.y)) + cmul(b, rot);
    const vec2 khat = k_len > 0.0 ? k / k_len : vec2(0.0);
    const float chop = params.choppiness;
    const float chop_over_k = k_len > 0.0 ? chop / k_len : 0.0;

    const uint fft_index = ((row + N / 2u) & (N - 1u)) * N + ((col + N / 2u) & (N - 1u));
    const uint out_base = (cascade * FIELDS) * CELLS + fft_index;
    spectrum[out_base] = cmul(chop * h, vec2(-khat.y, khat.x));
    spectrum[out_base + CELLS] = cmul(h, vec2(1.0, -chop_over_k * k.x * k.y));
    spectrum[out_base + 2u * CELLS] = cmul(h, vec2(-k.y, k.x));
    spectrum[out_base + 3u * CELLS] = cmul(h, -chop_over_k * vec2(k.x * k.x, k.y * k.y));
}
