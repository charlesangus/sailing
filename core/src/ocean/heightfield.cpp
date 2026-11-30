#include "sail/ocean/heightfield.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <numbers>
#include <stdexcept>

// A small plan cache keeps the twiddle factors across updates; the transform length never varies.
#define POCKETFFT_CACHE_SIZE 2
#include <pocketfft_hdronly.h>

#include <Eigen/Core>

#include "sail/gravity.hpp"

namespace sail::ocean {

namespace {

constexpr int kN = kPhysicsBlock;
constexpr int kHalf = kN / 2;
constexpr std::size_t kCells = static_cast<std::size_t>(kN) * kN;
// Surface lanes per slot: height, vertical velocity, x and y displacement; flow lanes: x and y
// velocity. Each lane pair is one packed complex transform's output.
constexpr int kSurfaceLanes = 4;
constexpr int kFlowLanes = 2;
constexpr int kPackedArrays = 3;
static_assert((kN & (kN - 1)) == 0, "grid indices wrap by masking with kN - 1");
constexpr int kInversionIterations = 2;
// Phasors are re-anchored to an exactly computed value every this many updates, and a jump steps
// forward from the same anchor, so the field at update n is a pure function of n while most updates
// still cost one complex multiply per cell rather than a sincos.
constexpr std::int64_t kAnchorInterval = 50;

enum SurfaceLane { kHeight = 0, kVerticalVelocity, kDisplacementX, kDisplacementY };
enum FlowLane { kVelocityX = 0, kVelocityY };

void require(bool ok, const char* what) {
    if (!ok) throw std::invalid_argument(what);
}

std::int64_t floor_div(std::int64_t a, std::int64_t b) {
    const std::int64_t q = a / b;
    return (a % b != 0 && (a < 0) != (b < 0)) ? q - 1 : q;
}

// std::complex's operator* handles inf/nan through a library call; the amplitudes are finite, so
// the plain product is exact enough and several times faster in the per-cell loops.
std::complex<double> mul(std::complex<double> a, std::complex<double> b) {
    return {a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()};
}

using SurfaceValue = Eigen::Array4f;
using FlowValue = Eigen::Array2f;

// The four grid points around a query and its fractional position between them.
struct Footprint {
    std::array<std::size_t, 4> point{};
    float tx = 0.0f;
    float ty = 0.0f;
};

// The grid line at or just below u, |u| < 2^50, and u's position past it. Adding 1.5 * 2^52
// rounds u - 1/2 to an integer left in the low mantissa bits, which keeps the slow
// float-integer conversions off the inversion's dependency chain. At an integer u either
// neighbour interpolates to the same value.
struct LowerLine {
    std::uint64_t index = 0;
    float t = 0.0f;
};

LowerLine lower_line(double u) {
    constexpr double kShift = 6755399441055744.0;
    const double shifted = (u - 0.5) + kShift;
    std::uint64_t bits = 0;
    std::memcpy(&bits, &shifted, sizeof bits);
    return {bits, static_cast<float>(u - (shifted - kShift))};
}

Footprint footprint(double x, double y, double cells_per_m) {
    const LowerLine lu = lower_line(x * cells_per_m);
    const LowerLine lv = lower_line(y * cells_per_m);
    // The shifted bits hold the line plus a multiple of kN, which the mask drops.
    const auto x0 = static_cast<int>(lu.index & (kN - 1));
    const auto y0 = static_cast<int>(lv.index & (kN - 1));
    const int x1 = (x0 + 1) & (kN - 1);
    const int y1 = (y0 + 1) & (kN - 1);
    Footprint f;
    f.point = {static_cast<std::size_t>(y0 * kN + x0), static_cast<std::size_t>(y0 * kN + x1),
               static_cast<std::size_t>(y1 * kN + x0), static_cast<std::size_t>(y1 * kN + x1)};
    f.tx = lu.t;
    f.ty = lv.t;
    return f;
}

template <typename Value, typename Fetch>
Value interpolate(const Footprint& f, Fetch fetch) {
    const Value low = (1.0f - f.tx) * fetch(f.point[0]) + f.tx * fetch(f.point[1]);
    const Value high = (1.0f - f.tx) * fetch(f.point[2]) + f.tx * fetch(f.point[3]);
    return (1.0f - f.ty) * low + f.ty * high;
}

// The time blend of one grid point's two slots. The cached blend and a query that blends on the
// fly both go through this, so a query's result never depends on whether its time was cached.
template <typename Value>
Value blend(const float* start, const float* end, float wa, float wb) {
    return wa * Eigen::Map<const Value>(start) + wb * Eigen::Map<const Value>(end);
}

}  // namespace

OceanHeightfield::OceanHeightfield(const OceanAmplitudes& amplitudes, const HeightfieldParams& params)
    : OceanHeightfield({amplitudes.central_block(0), amplitudes.central_block(1)},
                       {amplitudes.bands()[0].patch_m, amplitudes.bands()[1].patch_m}, params) {}

OceanHeightfield::OceanHeightfield(const std::array<std::vector<float>, kPhysicsCascades>& blocks,
                                   const std::array<double, kPhysicsCascades>& patch_m,
                                   const HeightfieldParams& params)
    : params_(params),
      spectra_(static_cast<std::size_t>(kPhysicsCascades) * kPackedArrays * kCells),
      transformed_(spectra_.size()) {
    require(params.update_rate_hz > 0.0, "heightfield update rate must be positive");
    require(params.choppiness >= 0.0, "heightfield choppiness must be non-negative");
    for (int i = 0; i < kPhysicsCascades; ++i) {
        build_cascade(i, blocks[static_cast<std::size_t>(i)], patch_m[static_cast<std::size_t>(i)]);
    }
    set_phasors(0);
    transform(0);
    step_phasors(1);
    transform(1);
    cache_blend(0.0);
}

void OceanHeightfield::build_cascade(int index, const std::vector<float>& block, double patch_m) {
    require(block.size() == 2 * kCells, "heightfield block must hold kPhysicsBlock^2 amplitudes");
    require(patch_m > 0.0, "heightfield patch side must be positive");
    Cascade& c = cascades_[static_cast<std::size_t>(index)];
    c.cells_per_m = kN / patch_m;
    const double dk = 2.0 * std::numbers::pi / patch_m;

    auto amplitude = [&](int row, int col) {
        const std::size_t i = 2 * (static_cast<std::size_t>(row) * kN + col);
        return std::complex<double>(block[i], block[i + 1]);
    };

    double variance = 0.0;
    double weighted_k = 0.0;
    for (int row = 0; row < kN; ++row) {
        for (int col = 0; col < kN; ++col) {
            const std::complex<double> h0 = amplitude(row, col);
            const int mx = col - kHalf;
            const int my = row - kHalf;
            if (row == 0 || col == 0 || (mx == 0 && my == 0)) {
                require(h0 == 0.0, "heightfield amplitude set on the k = 0 or Nyquist cell");
                continue;
            }
            const std::complex<double> mirror = amplitude(kN - row, kN - col);
            if (h0 == 0.0 && mirror == 0.0) continue;

            const double kx = mx * dk;
            const double ky = my * dk;
            const double k = std::hypot(kx, ky);
            ActiveCell cell;
            cell.index = static_cast<std::uint32_t>(((my + kN) % kN) * kN + (mx + kN) % kN);
            cell.h0 = h0;
            cell.h0_mirror_conj = std::conj(mirror);
            cell.khat_x = kx / k;
            cell.khat_y = ky / k;
            cell.omega = std::sqrt(kGravity * k);
            c.cells.push_back(cell);
            const std::complex<double> step = std::polar(1.0, -cell.omega / params_.update_rate_hz);
            c.step_re.push_back(step.real());
            c.step_im.push_back(step.imag());

            variance += std::norm(h0);
            weighted_k += std::norm(h0) * k;
        }
    }
    c.decay_k = variance > 0.0 ? weighted_k / variance : 0.0;
    c.phasor_re.assign(c.cells.size(), 1.0);
    c.phasor_im.assign(c.cells.size(), 0.0);
    c.surface.assign(kCells * 2 * kSurfaceLanes, 0.0f);
    c.flow.assign(kCells * 2 * kFlowLanes, 0.0f);
    c.blended.assign(kCells * kSurfaceLanes, 0.0f);
    any_waves_ = any_waves_ || !c.cells.empty();
}

void OceanHeightfield::set_phasors(std::int64_t update) {
    const std::int64_t anchor = floor_div(update, kAnchorInterval) * kAnchorInterval;
    const double t = static_cast<double>(anchor) / params_.update_rate_hz;
    for (Cascade& c : cascades_) {
        for (std::size_t i = 0; i < c.cells.size(); ++i) {
            std::complex<double> p = std::polar(1.0, -c.cells[i].omega * t);
            const std::complex<double> step(c.step_re[i], c.step_im[i]);
            for (std::int64_t n = anchor; n < update; ++n) p = mul(p, step);
            c.phasor_re[i] = p.real();
            c.phasor_im[i] = p.imag();
        }
    }
}

void OceanHeightfield::step_phasors(std::int64_t update) {
    if (floor_div(update, kAnchorInterval) * kAnchorInterval == update) {
        set_phasors(update);
        return;
    }
    for (Cascade& c : cascades_) {
        double* __restrict re = c.phasor_re.data();
        double* __restrict im = c.phasor_im.data();
        const double* __restrict sr = c.step_re.data();
        const double* __restrict si = c.step_im.data();
        const std::size_t n = c.cells.size();
        for (std::size_t i = 0; i < n; ++i) {
            const double r = re[i] * sr[i] - im[i] * si[i];
            im[i] = re[i] * si[i] + im[i] * sr[i];
            re[i] = r;
        }
    }
}

void OceanHeightfield::transform(int slot) {
    if (!any_waves_) return;
    const double chop = params_.choppiness;
    for (std::size_t ci = 0; ci < cascades_.size(); ++ci) {
        const Cascade& c = cascades_[ci];
        std::complex<float>* packed_height = spectra_.data() + ci * kPackedArrays * kCells;
        std::complex<float>* packed_displacement = packed_height + kCells;
        std::complex<float>* packed_velocity = packed_height + 2 * kCells;
        for (std::size_t i = 0; i < c.cells.size(); ++i) {
            const ActiveCell& cell = c.cells[i];
            const std::complex<double> p(c.phasor_re[i], c.phasor_im[i]);
            const std::complex<double> forward = mul(cell.h0, p);
            const std::complex<double> backward = mul(cell.h0_mirror_conj, std::conj(p));
            const std::complex<double> h = forward + backward;
            // h_t = -i omega g: the two halves rotate in opposite senses.
            const std::complex<double> g = forward - backward;
            const std::complex<double> og = cell.omega * g;
            // Each real field's spectrum is Hermitian, so two of them share one complex transform
            // as A + iB. Displacement i khat h makes crests sharpen (Gerstner) for positive chop.
            packed_height[cell.index] = std::complex<float>(h + og);
            packed_displacement[cell.index] = std::complex<float>(
                mul(chop * h, std::complex<double>(-cell.khat_y, cell.khat_x)));
            packed_velocity[cell.index] =
                std::complex<float>(mul(og, std::complex<double>(cell.khat_x, cell.khat_y)));
        }
    }

    constexpr auto item = static_cast<std::ptrdiff_t>(sizeof(std::complex<float>));
    const pocketfft::shape_t shape{static_cast<std::size_t>(kPhysicsCascades) * kPackedArrays,
                                   static_cast<std::size_t>(kN), static_cast<std::size_t>(kN)};
    const pocketfft::stride_t stride{item * static_cast<std::ptrdiff_t>(kCells), item * kN, item};
    pocketfft::c2c(shape, stride, stride, {1, 2}, pocketfft::BACKWARD, spectra_.data(),
                   transformed_.data(), 1.0f);

    for (std::size_t ci = 0; ci < cascades_.size(); ++ci) {
        const std::complex<float>* packed = transformed_.data() + ci * kPackedArrays * kCells;
        float* surface = cascades_[ci].surface.data() + static_cast<std::size_t>(slot) * kSurfaceLanes;
        float* flow = cascades_[ci].flow.data() + static_cast<std::size_t>(slot) * kFlowLanes;
        for (std::size_t p = 0; p < kCells; ++p) {
            float* o = surface + p * 2 * kSurfaceLanes;
            o[kHeight] = packed[p].real();
            o[kVerticalVelocity] = packed[p].imag();
            o[kDisplacementX] = packed[kCells + p].real();
            o[kDisplacementY] = packed[kCells + p].imag();
            float* f = flow + p * 2 * kFlowLanes;
            f[kVelocityX] = packed[2 * kCells + p].real();
            f[kVelocityY] = packed[2 * kCells + p].imag();
        }
    }
    blend_weight_ = -1.0;
}

void OceanHeightfield::cache_blend(double t) {
    const double w = blend_weight(t);
    if (!any_waves_ || w == blend_weight_) return;
    const auto wb = static_cast<float>(w);
    const float wa = 1.0f - wb;
    const std::size_t a = static_cast<std::size_t>(start_slot_) * kSurfaceLanes;
    const std::size_t b = kSurfaceLanes - a;
    for (Cascade& c : cascades_) {
        if (c.cells.empty()) continue;
        for (std::size_t p = 0; p < kCells; ++p) {
            const float* cell = c.surface.data() + p * 2 * kSurfaceLanes;
            Eigen::Map<SurfaceValue>(c.blended.data() + p * kSurfaceLanes) =
                blend<SurfaceValue>(cell + a, cell + b, wa, wb);
        }
    }
    blend_weight_ = w;
}

double OceanHeightfield::blend_weight(double t) const {
    return std::clamp(t * params_.update_rate_hz - static_cast<double>(update_), 0.0, 1.0);
}

void OceanHeightfield::advance_to(double t) {
    // An update time such as 0.06 s times 50 Hz can land just below its integer; snapping it keeps
    // a step that reaches an update time from forcing a full recompute of the bracket.
    const double u = t * params_.update_rate_hz;
    const double nearest = std::round(u);
    const auto n = static_cast<std::int64_t>(std::abs(u - nearest) < 1e-9 ? nearest : std::floor(u));
    if (n == update_ + 1) {
        step_phasors(n + 1);
        transform(start_slot_);
        start_slot_ = 1 - start_slot_;
        update_ = n;
    } else if (n != update_) {
        set_phasors(n);
        transform(0);
        step_phasors(n + 1);
        transform(1);
        start_slot_ = 0;
        update_ = n;
    }
    cache_blend(t);
}

double OceanHeightfield::bracket_start() const {
    return static_cast<double>(update_) / params_.update_rate_hz;
}

double OceanHeightfield::bracket_end() const {
    return static_cast<double>(update_ + 1) / params_.update_rate_hz;
}

double OceanHeightfield::decay_wavenumber(int cascade) const {
    require(cascade >= 0 && cascade < kPhysicsCascades, "heightfield cascade index out of range");
    return cascades_[static_cast<std::size_t>(cascade)].decay_k;
}

WaveSample OceanHeightfield::evaluate(double x, double y, double t, double z, bool with_velocity,
                                      bool with_pressure) const {
    if (!any_waves_) return {};
    const double w = blend_weight(t);
    const auto wb = static_cast<float>(w);
    const float wa = 1.0f - wb;
    const auto a = static_cast<std::size_t>(start_slot_);
    const std::size_t b = 1 - a;
    if (w == blend_weight_) {
        return evaluate_with(x, y, z, with_velocity, with_pressure, wa, wb,
                             [](const Cascade& c, std::size_t p) {
            return SurfaceValue(Eigen::Map<const SurfaceValue>(c.blended.data() + p * kSurfaceLanes));
        });
    }
    return evaluate_with(x, y, z, with_velocity, with_pressure, wa, wb,
                         [a, b, wa, wb](const Cascade& c, std::size_t p) {
        const float* cell = c.surface.data() + p * 2 * kSurfaceLanes;
        return blend<SurfaceValue>(cell + a * kSurfaceLanes, cell + b * kSurfaceLanes, wa, wb);
    });
}

template <typename Fetch>
WaveSample OceanHeightfield::evaluate_with(double x, double y, double z, bool with_velocity,
                                           bool with_pressure, float wa, float wb,
                                           Fetch fetch) const {
    // The grid stores the surface by the undisplaced position x0 of each point, which lands at
    // x0 + D(x0); the fixed point x0 = x - D(x0) finds the point that lands on the query.
    double qx = x;
    double qy = y;
    if (params_.choppiness > 0.0) {
        for (int it = 0; it < kInversionIterations; ++it) {
            double dx = 0.0;
            double dy = 0.0;
            for (const Cascade& c : cascades_) {
                if (c.cells.empty()) continue;
                const SurfaceValue v = interpolate<SurfaceValue>(
                    footprint(qx, qy, c.cells_per_m), [&](std::size_t p) { return fetch(c, p); });
                dx += v[kDisplacementX];
                dy += v[kDisplacementY];
            }
            qx = x - dx;
            qy = y - dy;
        }
    }

    WaveSample s;
    const double depth = std::min(z, 0.0);
    const auto a = static_cast<std::size_t>(start_slot_);
    const std::size_t b = 1 - a;
    std::array<double, kPhysicsCascades> heights{};
    for (std::size_t ci = 0; ci < cascades_.size(); ++ci) {
        const Cascade& c = cascades_[ci];
        if (c.cells.empty()) continue;
        const Footprint f = footprint(qx, qy, c.cells_per_m);
        const SurfaceValue v = interpolate<SurfaceValue>(f, [&](std::size_t p) { return fetch(c, p); });
        heights[ci] = v[kHeight];
        s.height += heights[ci];
        if (!with_velocity) continue;
        const FlowValue u = interpolate<FlowValue>(f, [&](std::size_t p) {
            const float* cell = c.flow.data() + p * 2 * kFlowLanes;
            return blend<FlowValue>(cell + a * kFlowLanes, cell + b * kFlowLanes, wa, wb);
        });
        const double decay = depth < 0.0 ? std::exp(c.decay_k * depth) : 1.0;
        s.velocity.x() += decay * u[kVelocityX];
        s.velocity.y() += decay * u[kVelocityY];
        s.velocity.z() += decay * v[kVerticalVelocity];
    }
    if (with_pressure) {
        // Summed in the height's order, so that on the surface, where every decay is one, the
        // dynamic head equals the height bit for bit.
        const double stretched = std::min(z - s.height, 0.0);
        for (std::size_t ci = 0; ci < cascades_.size(); ++ci) {
            const Cascade& c = cascades_[ci];
            if (c.cells.empty()) continue;
            s.dynamic_head += heights[ci] * std::exp(c.decay_k * stretched);
        }
    }
    return s;
}

WaveSample OceanHeightfield::sample(double x, double y, double t, double z) const {
    return evaluate(x, y, t, z, true, true);
}

double OceanHeightfield::height(double x, double y, double t) const {
    return evaluate(x, y, t, 0.0, false, false).height;
}

double OceanHeightfield::height_and_velocity(const Vec3& world_point, double t,
                                             Vec3& velocity) const {
    const WaveSample s = evaluate(world_point.x(), world_point.y(), t, world_point.z(), true, false);
    velocity = s.velocity;
    return s.height;
}

double OceanHeightfield::height_and_pressure(const Vec3& world_point, double t,
                                             double& pressure_head, Vec3* velocity) const {
    const WaveSample s =
        evaluate(world_point.x(), world_point.y(), t, world_point.z(), velocity != nullptr, true);
    if (velocity) *velocity = s.velocity;
    pressure_head = s.dynamic_head - world_point.z();
    return s.height;
}

Vec3 OceanHeightfield::velocity(const Vec3& world_point, double t) const {
    return evaluate(world_point.x(), world_point.y(), t, world_point.z(), true, false).velocity;
}

}  // namespace sail::ocean
