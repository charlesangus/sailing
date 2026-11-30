#include "sailvis/cloth.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace sailvis {

namespace {

constexpr float kTiny = 1e-12f;

struct HalfEdge {
    std::uint64_t key;
    std::uint32_t opposite;
};

std::uint64_t edge_key(std::uint32_t a, std::uint32_t b) {
    const std::uint32_t lo = std::min(a, b);
    const std::uint32_t hi = std::max(a, b);
    return (static_cast<std::uint64_t>(lo) << 32) | hi;
}

// Signed dihedral angle about the edge x3->x4, zero when the two triangles are coplanar and
// unfolded. atan2 keeps it well conditioned at flat, where an acos form has a singular gradient.
float dihedral(Vec3f p1, Vec3f p2, Vec3f p3, Vec3f p4) {
    const Vec3f e = p4 - p3;
    const Vec3f n1 = cross(p1 - p3, p1 - p4);
    const Vec3f n2 = cross(p2 - p4, p2 - p3);
    const float el = length(e);
    if (el < kTiny) return 0.0f;
    const float s = dot(cross(n1, n2), e) / el;
    const float c = dot(n1, n2);
    return std::atan2(s, c);
}

// Within 1e-5 rad of std::atan2 and several times cheaper; the bend solve calls it once per
// interior edge per substep, which makes it the hottest transcendental in the step. Selects rather
// than branches, so a batch of calls vectorises.
inline float fast_atan2(float y, float x) {
    constexpr float pi = std::numbers::pi_v<float>;
    const float ax = std::abs(x);
    const float ay = std::abs(y);
    const float hi = std::max(ax, ay);
    const float a = std::min(ax, ay) / (hi > 0.0f ? hi : 1.0f);
    const float s = a * a;
    float r = ((((-0.0117212f * s + 0.05265332f) * s - 0.11643287f) * s + 0.19354346f) * s -
               0.33262347f) * s + 0.99997726f;
    r *= a;
    r = ay > ax ? 0.5f * pi - r : r;
    r = x < 0.0f ? pi - r : r;
    return y < 0.0f ? -r : r;
}

// For a difference of two angles in [-pi, pi], which one turn always brings back into range.
inline float wrap_angle(float a) {
    constexpr float pi = std::numbers::pi_v<float>;
    a = a > pi ? a - 2.0f * pi : a;
    return a < -pi ? a + 2.0f * pi : a;
}

bool finite(Vec3f a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

// Reorders constraints into greedy colour classes, no two in a class sharing a particle. In mesh
// order neighbouring constraints share particles, so each one's solve waits on the stores of the
// one before; within a class they are independent and the CPU overlaps them.
template <typename Constraint, typename Particles>
std::vector<std::size_t> colour_order(std::vector<Constraint>& constraints, std::size_t particles,
                                      Particles of) {
    std::vector<std::uint64_t> used(particles, 0);
    std::vector<std::pair<int, std::size_t>> order(constraints.size());
    for (std::size_t c = 0; c < constraints.size(); ++c) {
        std::uint64_t taken = 0;
        for (std::uint32_t p : of(constraints[c])) taken |= used[p];
        const int colour = taken == ~std::uint64_t{0} ? 63 : std::countr_one(taken);
        for (std::uint32_t p : of(constraints[c])) used[p] |= std::uint64_t{1} << colour;
        order[c] = {colour, c};
    }
    std::stable_sort(order.begin(), order.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<Constraint> sorted;
    std::vector<std::size_t> ends;
    sorted.reserve(constraints.size());
    for (std::size_t k = 0; k < order.size(); ++k) {
        if (k > 0 && order[k].first != order[k - 1].first) ends.push_back(k);
        sorted.push_back(constraints[order[k].second]);
    }
    if (!order.empty()) ends.push_back(order.size());
    constraints = std::move(sorted);
    return ends;
}

}  // namespace

Cloth::Cloth(const ClothMesh& mesh, std::span<const std::uint32_t> pinned,
             const ClothParams& params)
    : params_(params), x_(mesh.positions), triangles_(mesh.triangles) {
    const std::size_t n = x_.size();
    for (const auto& t : triangles_) {
        for (std::uint32_t i : t) {
            if (i >= n) throw std::invalid_argument("cloth triangle index out of range");
        }
        if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) {
            throw std::invalid_argument("cloth triangle repeats a vertex");
        }
    }

    prev_ = x_;
    v_.assign(n, Vec3f{});
    force_.assign(n, Vec3f{});
    pressure_.assign(triangles_.size(), 0.0f);

    std::vector<float> mass(n, 0.0f);
    for (const auto& t : triangles_) {
        const float area =
            0.5f * length(cross(x_[t[1]] - x_[t[0]], x_[t[2]] - x_[t[0]]));
        const float share = params_.areal_density * area / 3.0f;
        for (std::uint32_t i : t) mass[i] += share;
    }
    w_.resize(n);
    for (std::size_t i = 0; i < n; ++i) w_[i] = mass[i] > 0.0f ? 1.0f / mass[i] : 0.0f;

    for (std::uint32_t p : pinned) {
        if (p >= n) throw std::invalid_argument("cloth pin index out of range");
    }
    pinned_.assign(pinned.begin(), pinned.end());
    for (std::uint32_t p : pinned_) w_[p] = 0.0f;
    pin_from_.resize(pinned_.size());
    for (std::size_t k = 0; k < pinned_.size(); ++k) pin_from_[k] = x_[pinned_[k]];
    pin_to_ = pin_from_;

    std::vector<HalfEdge> half;
    half.reserve(triangles_.size() * 3);
    for (const auto& t : triangles_) {
        half.push_back({edge_key(t[0], t[1]), t[2]});
        half.push_back({edge_key(t[1], t[2]), t[0]});
        half.push_back({edge_key(t[2], t[0]), t[1]});
    }
    std::sort(half.begin(), half.end(),
              [](const HalfEdge& a, const HalfEdge& b) { return a.key < b.key; });

    for (std::size_t k = 0; k < half.size();) {
        std::size_t end = k + 1;
        while (end < half.size() && half[end].key == half[k].key) ++end;
        const auto i = static_cast<std::uint32_t>(half[k].key >> 32);
        const auto j = static_cast<std::uint32_t>(half[k].key & 0xffffffffu);
        edges_.push_back({i, j, length(x_[j] - x_[i])});
        // A non-manifold edge with more than two faces gets bending only between its first pair.
        if (end - k >= 2) {
            const std::uint32_t a = half[k].opposite;
            const std::uint32_t b = half[k + 1].opposite;
            if (a != b) {
                bends_.push_back({a, b, i, j, dihedral(x_[a], x_[b], x_[i], x_[j])});
            }
        }
        k = end;
    }
    colour_order(edges_, n, [](const Edge& e) { return std::array{e.i, e.j}; });
    colour_order(bends_, n, [](const Bend& b) { return std::array{b.x1, b.x2, b.x3, b.x4}; });
}

void Cloth::set_pins(std::span<const Vec3f> targets) {
    if (targets.size() != pinned_.size()) {
        throw std::invalid_argument("cloth pin target count does not match the pin set");
    }
    std::copy(targets.begin(), targets.end(), pin_to_.begin());
}

void Cloth::set_pressure(std::span<const float> pascals) {
    if (pascals.size() != pressure_.size()) {
        throw std::invalid_argument("cloth pressure count does not match the triangle count");
    }
    any_pressure_ = false;
    for (std::size_t t = 0; t < pressure_.size(); ++t) {
        const float p = std::isfinite(pascals[t]) ? pascals[t] : 0.0f;
        pressure_[t] = p;
        any_pressure_ = any_pressure_ || p != 0.0f;
    }
}

void Cloth::set_uniform_pressure(float pascals) {
    const float p = std::isfinite(pascals) ? pascals : 0.0f;
    std::fill(pressure_.begin(), pressure_.end(), p);
    any_pressure_ = p != 0.0f;
}

void Cloth::set_colliders(std::span<const Capsule> capsules) {
    colliders_.assign(capsules.begin(), capsules.end());
}

int Cloth::substeps_for(float dt) const {
    if (!(dt > 0.0f)) return 0;
    const int cap = std::max(1, params_.max_substeps);
    const float wanted = std::ceil(dt * params_.substep_hz);
    if (!(wanted < static_cast<float>(cap))) return cap;
    return std::max(1, static_cast<int>(wanted));
}

float Cloth::simulated_dt(float dt) const {
    if (!(dt > 0.0f)) return 0.0f;
    const float longest = static_cast<float>(std::max(1, params_.max_substeps)) /
                          std::max(params_.substep_hz, kTiny);
    return std::min(dt, longest);
}

void Cloth::step(float dt) {
    const int n = substeps_for(dt);
    if (n == 0) {
        pin_from_ = pin_to_;
        return;
    }
    const float h = simulated_dt(dt) / static_cast<float>(n);
    for (int s = 0; s < n; ++s) {
        substep(h, static_cast<float>(s) / n, static_cast<float>(s + 1) / n);
    }
    std::copy(pin_to_.begin(), pin_to_.end(), pin_from_.begin());
}

void Cloth::accumulate_pressure() {
    std::fill(force_.begin(), force_.end(), Vec3f{});
    if (!any_pressure_) return;
    for (std::size_t t = 0; t < triangles_.size(); ++t) {
        const float p = pressure_[t];
        if (p == 0.0f) continue;
        const auto& tri = triangles_[t];
        // Half the cross product is the area-weighted normal, so a third of it goes to each corner.
        const Vec3f an = cross(x_[tri[1]] - x_[tri[0]], x_[tri[2]] - x_[tri[0]]);
        const Vec3f f = an * (p / 6.0f);
        force_[tri[0]] += f;
        force_[tri[1]] += f;
        force_[tri[2]] += f;
    }
}

void Cloth::substep(float h, float pin_t0, float pin_t1) {
    accumulate_pressure();

    const Vec3f g = params_.gravity;
    const float vmax = params_.max_speed;
    const float vmax2 = vmax * vmax;
    const std::size_t n = x_.size();
    for (std::size_t i = 0; i < n; ++i) {
        prev_[i] = x_[i];
        const float w = w_[i];
        if (w == 0.0f) continue;
        Vec3f v = v_[i] + (g + force_[i] * w) * h;
        const float v2 = dot(v, v);
        if (v2 > vmax2) v = v * (vmax / std::sqrt(v2));
        v_[i] = v;
        x_[i] += v * h;
    }

    for (std::size_t k = 0; k < pinned_.size(); ++k) {
        const std::uint32_t p = pinned_[k];
        const Vec3f d = pin_to_[k] - pin_from_[k];
        prev_[p] = pin_from_[k] + d * pin_t0;
        x_[p] = pin_from_[k] + d * pin_t1;
    }

    const float inv_h2 = 1.0f / (h * h);
    const int sweeps = std::max(1, params_.stretch_iterations);
    for (int k = 0; k < sweeps; ++k) solve_edges(params_.stretch_compliance * inv_h2);
    solve_bends(params_.bend_compliance * inv_h2);
    solve_collisions();

    const float inv_h = 1.0f / h;
    const float keep = std::max(0.0f, 1.0f - params_.damping * h);
    for (std::size_t i = 0; i < n; ++i) {
        Vec3f v = (x_[i] - prev_[i]) * inv_h;
        if (w_[i] != 0.0f) {
            v = v * keep;
            const float v2 = dot(v, v);
            if (v2 > vmax2) v = v * (vmax / std::sqrt(v2));
            if (!finite(v) || !finite(x_[i])) {
                x_[i] = prev_[i];
                v = Vec3f{};
            }
        }
        v_[i] = v;
    }
}

void Cloth::solve_edges(float alpha) {
    for (const Edge& e : edges_) {
        const float wsum = w_[e.i] + w_[e.j];
        if (wsum == 0.0f) continue;
        const Vec3f d = x_[e.j] - x_[e.i];
        const float len = length(d);
        if (len < kTiny) continue;
        const float c = len - e.rest;
        const float lambda = -c / (wsum + alpha);
        const Vec3f corr = d * (lambda / len);
        x_[e.i] -= corr * w_[e.i];
        x_[e.j] += corr * w_[e.j];
    }
}

void Cloth::solve_bends(float alpha) {
    for (const Bend& b : bends_) {
        const float w1 = w_[b.x1];
        const float w2 = w_[b.x2];
        const float w3 = w_[b.x3];
        const float w4 = w_[b.x4];
        const Vec3f p1 = x_[b.x1];
        const Vec3f p2 = x_[b.x2];
        const Vec3f p3 = x_[b.x3];
        const Vec3f p4 = x_[b.x4];

        const Vec3f e = p4 - p3;
        const Vec3f n1 = cross(p1 - p3, p1 - p4);
        const Vec3f n2 = cross(p2 - p4, p2 - p3);
        const float el2 = dot(e, e);
        const float n1l2 = dot(n1, n1);
        const float n2l2 = dot(n2, n2);
        // Sliver triangles give near-infinite gradients, so they are left to the edge constraints.
        // The test zeroes lambda rather than branching: slivers are rare, and a branch here would
        // stall the overlap of neighbouring constraints, which colouring keeps independent.
        const bool ok = (el2 >= kTiny) & (n1l2 >= kTiny * el2) & (n2l2 >= kTiny * el2);
        const float inv_n1 = 1.0f / (ok ? n1l2 : 1.0f);
        const float inv_n2 = 1.0f / (ok ? n2l2 : 1.0f);
        const float el = std::sqrt(ok ? el2 : 1.0f);
        const float inv_el = 1.0f / el;

        const float theta = fast_atan2(dot(cross(n1, n2), e) * inv_el, dot(n1, n2));
        const float c = wrap_angle(theta - b.rest);

        const Vec3f m1 = n1 * inv_n1;
        const Vec3f m2 = n2 * inv_n2;
        const Vec3f g1 = m1 * (-el);
        const Vec3f g2 = m2 * (-el);
        const Vec3f g3 = (m1 * dot(p1 - p4, e) + m2 * dot(p2 - p4, e)) * (-inv_el);
        const Vec3f g4 = (m1 * dot(p1 - p3, e) + m2 * dot(p2 - p3, e)) * inv_el;
        // |g1|^2 and |g2|^2 reduce to el2 / |n|^2.
        const float denom =
            el2 * (w1 * inv_n1 + w2 * inv_n2) + w3 * dot(g3, g3) + w4 * dot(g4, g4) + alpha;
        const bool solve = ok & (denom >= kTiny);
        const float quotient = -c / (solve ? denom : 1.0f);
        const float lambda = solve ? quotient : 0.0f;
        x_[b.x1] += g1 * (lambda * w1);
        x_[b.x2] += g2 * (lambda * w2);
        x_[b.x3] += g3 * (lambda * w3);
        x_[b.x4] += g4 * (lambda * w4);
    }
}

void Cloth::solve_collisions() {
    if (colliders_.empty()) return;
    const float margin = params_.collision_margin;
    const float friction = std::clamp(params_.collision_friction, 0.0f, 1.0f);
    const std::size_t n = x_.size();
    for (const Capsule& cap : colliders_) {
        const Vec3f axis = cap.b - cap.a;
        const float axis2 = dot(axis, axis);
        const float inv_axis2 = axis2 > kTiny ? 1.0f / axis2 : 0.0f;
        const float r = cap.radius + margin;
        const float r2 = r * r;
        for (std::size_t i = 0; i < n; ++i) {
            if (w_[i] == 0.0f) continue;
            const Vec3f x = x_[i];
            const float t = std::clamp(dot(x - cap.a, axis) * inv_axis2, 0.0f, 1.0f);
            const Vec3f off = x - (cap.a + axis * t);
            const float d2 = dot(off, off);
            if (d2 >= r2) continue;

            // Pushing out along the side the particle came from, not the side it is now on,
            // keeps a particle that overshot the axis in one substep from passing through.
            const Vec3f px = prev_[i];
            const float pt = std::clamp(dot(px - cap.a, axis) * inv_axis2, 0.0f, 1.0f);
            const Vec3f poff = px - (cap.a + axis * pt);
            const float pd2 = dot(poff, poff);
            Vec3f dir = pd2 > kTiny && dot(poff, off) < 0.0f ? poff : off;
            float dl = length(dir);
            if (dl < kTiny) {
                dir = pd2 > kTiny ? poff : Vec3f{0.0f, 0.0f, 1.0f};
                dl = length(dir);
            }
            const Vec3f n = dir * (1.0f / dl);
            const Vec3f pushed = cap.a + axis * t + n * r;
            const Vec3f moved = pushed - px;
            const Vec3f tangential = moved - n * dot(moved, n);
            x_[i] = pushed - tangential * friction;
        }
    }
}

}  // namespace sailvis
