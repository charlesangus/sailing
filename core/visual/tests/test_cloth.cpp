#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

#include "sailvis/cloth.hpp"

namespace {

using sailvis::Capsule;
using sailvis::Cloth;
using sailvis::ClothMesh;
using sailvis::ClothParams;
using sailvis::Vec3f;

constexpr float kDt = 1.0f / 60.0f;

// A width x height grid in the x-z plane with y as its normal, (nx+1)*(nz+1) particles,
// row-major with x varying fastest.
ClothMesh grid(float width, float height, int nx, int nz) {
    ClothMesh m;
    for (int k = 0; k <= nz; ++k) {
        for (int i = 0; i <= nx; ++i) {
            m.positions.push_back({width * i / nx, 0.0f, height * k / nz});
        }
    }
    const auto id = [nx](int i, int k) { return static_cast<std::uint32_t>(k * (nx + 1) + i); };
    for (int k = 0; k < nz; ++k) {
        for (int i = 0; i < nx; ++i) {
            // Alternating diagonals avoid a grain direction that would bias the drape.
            if ((i + k) % 2 == 0) {
                m.triangles.push_back({id(i, k), id(i + 1, k), id(i + 1, k + 1)});
                m.triangles.push_back({id(i, k), id(i + 1, k + 1), id(i, k + 1)});
            } else {
                m.triangles.push_back({id(i, k), id(i + 1, k), id(i, k + 1)});
                m.triangles.push_back({id(i + 1, k), id(i + 1, k + 1), id(i, k + 1)});
            }
        }
    }
    return m;
}

bool all_finite(const Cloth& c) {
    for (Vec3f p : c.positions()) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    }
    for (Vec3f v : c.velocities()) {
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) return false;
    }
    return true;
}

float max_speed(const Cloth& c) {
    float m = 0.0f;
    for (Vec3f v : c.velocities()) m = std::max(m, sailvis::length(v));
    return m;
}

float max_strain(const Cloth& c, const ClothMesh& rest) {
    float m = 0.0f;
    for (const auto& t : c.triangles()) {
        for (int e = 0; e < 3; ++e) {
            const auto a = t[e];
            const auto b = t[(e + 1) % 3];
            const float l0 = sailvis::length(rest.positions[b] - rest.positions[a]);
            const float l = sailvis::length(c.positions()[b] - c.positions()[a]);
            m = std::max(m, std::abs(l - l0) / l0);
        }
    }
    return m;
}

float mean_strain(const Cloth& c, const ClothMesh& rest) {
    float sum = 0.0f;
    int count = 0;
    for (const auto& t : c.triangles()) {
        for (int e = 0; e < 3; ++e) {
            const auto a = t[e];
            const auto b = t[(e + 1) % 3];
            const float l0 = sailvis::length(rest.positions[b] - rest.positions[a]);
            const float l = sailvis::length(c.positions()[b] - c.positions()[a]);
            sum += std::abs(l - l0) / l0;
            ++count;
        }
    }
    return sum / static_cast<float>(count);
}

float distance_to_segment(Vec3f p, Vec3f a, Vec3f b) {
    const Vec3f ab = b - a;
    const float t = std::clamp(sailvis::dot(p - a, ab) / sailvis::dot(ab, ab), 0.0f, 1.0f);
    return sailvis::length(p - (a + ab * t));
}

}  // namespace

TEST_CASE("cloth builds one distance constraint per edge and one bend per interior edge") {
    const ClothMesh m = grid(1.0f, 1.0f, 4, 3);
    const Cloth c(m, {});
    // A grid of nx*nz quads has nx(nz+1) + nz(nx+1) + nx*nz edges, of which the boundary
    // 2(nx+nz) are not shared by two triangles.
    CHECK(c.particle_count() == 20);
    CHECK(c.triangle_count() == 24);
    CHECK(c.edge_count() == 4 * 4 + 3 * 5 + 12);
    CHECK(c.bend_count() == c.edge_count() - 2 * (4 + 3));
}

TEST_CASE("cloth rejects inconsistent input sizes") {
    const ClothMesh m = grid(1.0f, 1.0f, 2, 2);
    const std::uint32_t pins[] = {0, 2};
    Cloth c(m, pins);
    const Vec3f one_target[] = {{0.0f, 0.0f, 0.0f}};
    CHECK_THROWS(c.set_pins(one_target));
    const float short_pressure[] = {1.0f};
    CHECK_THROWS(c.set_pressure(short_pressure));
    const std::uint32_t bad_pins[] = {99};
    CHECK_THROWS(Cloth(m, bad_pins));
}

TEST_CASE("cloth pinned at two corners drapes to a stable state") {
    const ClothMesh m = grid(1.0f, 1.0f, 16, 16);
    const std::uint32_t pins[] = {16 * 17, 16 * 17 + 16};
    Cloth c(m, pins);

    for (int s = 0; s < 600; ++s) c.step(kDt);
    REQUIRE(all_finite(c));

    std::vector<Vec3f> before(c.positions().begin(), c.positions().end());
    for (int s = 0; s < 60; ++s) c.step(kDt);
    float drift = 0.0f;
    for (std::size_t i = 0; i < before.size(); ++i) {
        drift = std::max(drift, sailvis::length(c.positions()[i] - before[i]));
    }

    CHECK(drift < 0.01f);
    CHECK(max_speed(c) < 0.05f);
    CHECK(max_strain(c, m) < 0.1f);
    CHECK(c.positions()[pins[0]].z == doctest::Approx(1.0f));
    CHECK(c.positions()[pins[1]].x == doctest::Approx(1.0f));
    float lowest = 1.0f;
    for (Vec3f p : c.positions()) lowest = std::min(lowest, p.z);
    CHECK(lowest < 0.1f);
}

TEST_CASE("cloth bending flattens a folded hinge back to its rest shape") {
    ClothMesh m;
    m.positions = {{0.5f, 0.0f, 1.0f}, {0.5f, 0.0f, -1.0f}, {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}};
    m.triangles = {{{2, 3, 0}}, {{3, 2, 1}}};
    const std::uint32_t pins[] = {0, 2, 3};
    ClothParams p;
    p.gravity = {};
    p.damping = 5.0f;
    p.bend_compliance = 1e-3f;
    Cloth c(m, pins, p);
    REQUIRE(c.bend_count() == 1);

    // The rest angle is taken from the mesh, so the hinge is folded by rotating the pinned
    // triangle 60 degrees about the shared edge; flat means the free vertex follows it.
    const float a = std::numbers::pi_v<float> / 3.0f;
    const float half = 1.0f;
    for (int s = 0; s < 120; ++s) {
        const float t = std::min(1.0f, s / 30.0f);
        const Vec3f top{0.5f, half * std::sin(a * t), half * std::cos(a * t)};
        const Vec3f targets[] = {top, {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}};
        c.set_pins(targets);
        c.step(kDt);
    }
    REQUIRE(all_finite(c));
    const Vec3f top = c.positions()[0];
    const Vec3f bottom = c.positions()[1];
    CHECK(bottom.y == doctest::Approx(-top.y).epsilon(0.05));
    CHECK(bottom.z == doctest::Approx(-top.z).epsilon(0.05));
}

TEST_CASE("cloth under uniform pressure inflates to a bounded camber") {
    const float width = 1.0f;
    const float height = 1.0f;
    const int nx = 20;
    const int nz = 20;
    const ClothMesh m = grid(width, height, nx, nz);

    std::vector<std::uint32_t> pins;
    std::vector<Vec3f> targets;
    const float chord = 0.9f * width;
    for (int k = 0; k <= nz; ++k) {
        const auto left = static_cast<std::uint32_t>(k * (nx + 1));
        pins.push_back(left);
        targets.push_back(m.positions[left]);
        pins.push_back(left + nx);
        targets.push_back({chord, 0.0f, m.positions[left].z});
    }
    ClothParams p;
    p.gravity = {};
    Cloth c(m, pins, p);
    c.set_pins(targets);
    // The grid's counter-clockwise normal is -y, so this pushes the cloth toward -y.
    c.set_uniform_pressure(20.0f);

    for (int s = 0; s < 600; ++s) c.step(kDt);
    REQUIRE(all_finite(c));

    float depth = 0.0f;
    for (Vec3f q : c.positions()) depth = std::max(depth, -q.y);
    const float camber = depth / chord;
    // An inextensible arc 1/0.9 times its chord has a camber of about 0.2; stretch only adds to
    // it, and the pinned edges bound how much.
    CHECK(camber > 0.15f);
    CHECK(camber < 0.3f);
    CHECK(max_strain(c, m) < 0.1f);
    CHECK(max_speed(c) < 0.05f);
    for (Vec3f q : c.positions()) CHECK(q.y < 1e-3f);
}

TEST_CASE("cloth flogging in 20 kn for 1000 steps stays finite, bounded and off the mast") {
    const float foot = 2.0f;
    const float luff = 4.0f;
    const int nx = 24;
    const int nz = 48;
    const ClothMesh m = grid(foot, luff, nx, nz);

    std::vector<std::uint32_t> pins;
    std::vector<Vec3f> targets;
    for (int k = 0; k <= nz; ++k) {
        const auto i = static_cast<std::uint32_t>(k * (nx + 1));
        pins.push_back(i);
        targets.push_back(m.positions[i]);
    }
    Cloth c(m, pins);
    const Capsule mast{{-0.06f, 0.0f, -1.0f}, {-0.06f, 0.0f, luff + 1.0f}, 0.05f};
    c.set_colliders({&mast, 1});

    // Dynamic pressure of 20 kn apparent wind, as a travelling wave that flips sign across the
    // sail the way a luffing sail's load does, with a gusting heave of the luff on top.
    const float v = 20.0f * 1852.0f / 3600.0f;
    const float q = 0.5f * 1.225f * v * v;
    std::vector<float> pressure(c.triangle_count());
    std::vector<Vec3f> centroid_x(c.triangle_count());
    for (std::size_t t = 0; t < c.triangle_count(); ++t) {
        const auto& tri = c.triangles()[t];
        centroid_x[t] = (m.positions[tri[0]] + m.positions[tri[1]] + m.positions[tri[2]]) *
                        (1.0f / 3.0f);
    }

    const float reach = std::hypot(foot, luff) * 1.2f;
    bool finite = true;
    bool inside_box = true;
    float closest_to_mast = 1e9f;
    for (int s = 0; s < 1000; ++s) {
        const float time = s * kDt;
        for (std::size_t t = 0; t < pressure.size(); ++t) {
            const Vec3f x = centroid_x[t];
            pressure[t] = 1.5f * q *
                          std::sin(2.0f * std::numbers::pi_v<float> * 4.0f * time - 3.0f * x.x +
                                   1.3f * x.z);
        }
        c.set_pressure(pressure);
        const float sway = 0.15f * std::sin(2.0f * std::numbers::pi_v<float> * 1.5f * time);
        for (std::size_t k = 0; k < pins.size(); ++k) {
            targets[k] = {m.positions[pins[k]].x, sway, m.positions[pins[k]].z};
        }
        c.set_pins(targets);
        const Capsule moved{{mast.a.x, sway, mast.a.z}, {mast.b.x, sway, mast.b.z}, mast.radius};
        c.set_colliders({&moved, 1});
        c.step(kDt);

        finite = finite && all_finite(c);
        for (std::size_t i = 0; i < c.particle_count(); ++i) {
            const Vec3f x = c.positions()[i];
            inside_box = inside_box && x.x > -reach && x.x < reach && x.y > -reach &&
                         x.y < reach && x.z > -reach && x.z < luff + reach;
            if (i % (nx + 1) != 0) {
                closest_to_mast = std::min(closest_to_mast,
                                           distance_to_segment(x, moved.a, moved.b));
            }
        }
    }
    CHECK(finite);
    CHECK(inside_box);
    CHECK(closest_to_mast >= mast.radius);
    // Where the mast pushes the cloth near the luff, collisions win over stretch locally, so
    // only the sail as a whole is held to a strain bound.
    CHECK(mean_strain(c, m) < 0.1f);
}

TEST_CASE("cloth step caps substeps and survives a long frame hitch") {
    const ClothMesh m = grid(1.0f, 1.0f, 8, 8);
    const std::uint32_t pins[] = {72, 80};
    Cloth c(m, pins);
    CHECK(c.substeps_for(kDt) == 8);
    CHECK(c.substeps_for(1.0f) == c.params().max_substeps);
    CHECK(c.simulated_dt(1.0f) ==
          doctest::Approx(c.params().max_substeps / c.params().substep_hz));
    CHECK(c.substeps_for(0.0f) == 0);

    c.set_uniform_pressure(1e4f);
    for (int s = 0; s < 20; ++s) c.step(0.5f);
    CHECK(all_finite(c));
    CHECK(max_speed(c) <= c.params().max_speed * 1.01f);
}

TEST_CASE("cloth dropped onto a thin capsule does not tunnel through it") {
    const ClothMesh m = grid(1.0f, 1.0f, 16, 16);
    ClothMesh flat = m;
    for (Vec3f& p : flat.positions) p = {p.x - 0.5f, p.z - 0.5f, 1.0f};
    Cloth c(flat, {});
    const Capsule bar{{-2.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, 0.02f};
    c.set_colliders({&bar, 1});

    float closest = 1e9f;
    float centre_at_half_second = 0.0f;
    for (int s = 0; s < 240; ++s) {
        c.step(kDt);
        if (s == 29) centre_at_half_second = c.positions()[8 * 17 + 8].z;
        for (Vec3f x : c.positions()) {
            closest = std::min(closest, distance_to_segment(x, bar.a, bar.b));
        }
    }
    REQUIRE(all_finite(c));
    CHECK(closest >= bar.radius);
    // Falling freely, the centre would be 0.2 m below the bar by now; the bar has to have held it.
    CHECK(centre_at_half_second > 0.0f);
}
