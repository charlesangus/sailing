#include "sailvis/telltale.hpp"

#include <algorithm>
#include <cmath>

namespace sailvis {

namespace {

constexpr float kStiffness = 500.0f;
constexpr float kDamping = 0.88f;
constexpr int kConstraintSweeps = 2;

Vec3f normalised(Vec3f a, Vec3f fallback) {
    const float len = length(a);
    return len > 1e-6f ? a * (1.0f / len) : fallback;
}

// Where point i of the ribbon wants to be, as an offset from the root.
Vec3f target_offset(const RibbonFrame& f, TelltaleState state, float span_len, float phase, int i) {
    const float t = static_cast<float>(i) / static_cast<float>(kRibbonSegments);
    const float reach = span_len * t;
    const float k = static_cast<float>(i);
    switch (state) {
        case TelltaleState::streaming: {
            const float a = 0.12f * reach;
            return f.chord * reach + f.normal * (a * std::sin(phase + 0.9f * k)) +
                   f.span * (0.5f * a * std::sin(1.3f * phase + 0.7f * k));
        }
        case TelltaleState::lifting: {
            const Vec3f dir = f.chord * 0.35f + f.span * 0.65f + f.normal * 0.55f;
            const float spin = 2.0f * phase + 2.5f * t;
            const float r = 0.45f * reach;
            return dir * reach + f.normal * (r * std::cos(spin)) + f.chord * (r * std::sin(spin));
        }
        case TelltaleState::stalling: {
            const Vec3f dir = f.chord * 0.25f - f.span * 0.6f;
            const float r = 0.6f * reach;
            return dir * reach + f.chord * (r * std::sin(0.7f * phase + 1.1f * k)) +
                   f.normal * (r * std::cos(0.5f * phase + 1.3f * k));
        }
        case TelltaleState::curling: {
            const float theta = 2.2f * t + 0.25f * std::sin(2.0f * phase);
            const float radius = span_len / 2.2f;
            return f.chord * (radius * std::sin(theta)) -
                   f.normal * (radius * (1.0f - std::cos(theta)));
        }
    }
    return f.chord * reach;
}

}  // namespace

double lift_below(const TelltaleBands& b) { return b.luff_aoa + 0.5 * (b.design_aoa - b.luff_aoa); }
double stall_above(const TelltaleBands& b) { return b.design_aoa + 0.5 * b.stall_width; }
double curl_above(const TelltaleBands& b) { return b.design_aoa + b.stall_width; }

TelltaleState telltale_state(TelltaleRole role, bool windward, double aoa,
                             const TelltaleBands& bands) {
    const double a = std::abs(aoa);
    if (windward) return a < lift_below(bands) ? TelltaleState::lifting : TelltaleState::streaming;
    if (role == TelltaleRole::main_leech) {
        return a > curl_above(bands) ? TelltaleState::curling : TelltaleState::streaming;
    }
    return a > stall_above(bands) ? TelltaleState::stalling : TelltaleState::streaming;
}

double strip_value_at(std::span<const double> strips, double v) {
    if (strips.empty()) return 0.0;
    const double n = static_cast<double>(strips.size());
    const double s = std::clamp(v * n - 0.5, 0.0, n - 1.0);
    const std::size_t k0 = std::min(static_cast<std::size_t>(s), strips.size() - 1);
    const std::size_t k1 = std::min(k0 + 1, strips.size() - 1);
    const double f = s - static_cast<double>(k0);
    return strips[k0] + f * (strips[k1] - strips[k0]);
}

RibbonFrame make_ribbon_frame(Vec3f root, Vec3f chord_hint, Vec3f span_hint, Vec3f surface_normal,
                              float side) {
    RibbonFrame f;
    f.root = root;
    f.normal = normalised(surface_normal, {0.0f, 1.0f, 0.0f}) * (side < 0.0f ? -1.0f : 1.0f);
    f.chord = normalised(chord_hint - f.normal * dot(chord_hint, f.normal), {-1.0f, 0.0f, 0.0f});
    Vec3f span = cross(f.normal, f.chord);
    if (dot(span, span_hint) < 0.0f) span = span * -1.0f;
    f.span = normalised(span, {0.0f, 0.0f, 1.0f});
    return f;
}

void reset_ribbon(Ribbon& ribbon, const RibbonFrame& frame, float span_len) {
    for (int i = 0; i <= kRibbonSegments; ++i) {
        const Vec3f p = frame.root + frame.chord * (span_len * static_cast<float>(i) /
                                                    static_cast<float>(kRibbonSegments));
        ribbon.x[static_cast<std::size_t>(i)] = p;
        ribbon.prev[static_cast<std::size_t>(i)] = p;
    }
}

void step_ribbon(Ribbon& ribbon, const RibbonFrame& frame, TelltaleState state, float span_len,
                 float phase, float dt) {
    ribbon.x[0] = frame.root;
    ribbon.prev[0] = frame.root;
    const float gain = kStiffness * dt * dt;
    for (int i = 1; i <= kRibbonSegments; ++i) {
        const auto idx = static_cast<std::size_t>(i);
        const Vec3f target = frame.root + target_offset(frame, state, span_len, phase, i);
        const Vec3f x = ribbon.x[idx];
        const Vec3f next = x + (x - ribbon.prev[idx]) * kDamping + (target - x) * gain;
        ribbon.prev[idx] = x;
        ribbon.x[idx] = next;
    }
    const float rest = span_len / static_cast<float>(kRibbonSegments);
    for (int sweep = 0; sweep < kConstraintSweeps; ++sweep) {
        for (int i = 1; i <= kRibbonSegments; ++i) {
            const auto idx = static_cast<std::size_t>(i);
            const Vec3f d = ribbon.x[idx] - ribbon.x[idx - 1];
            const float len = length(d);
            if (len < 1e-8f) continue;
            const Vec3f correction = d * ((len - rest) / len);
            if (i == 1) {
                ribbon.x[idx] -= correction;
            } else {
                ribbon.x[idx] -= correction * 0.5f;
                ribbon.x[idx - 1] += correction * 0.5f;
            }
        }
    }
}

}  // namespace sailvis
