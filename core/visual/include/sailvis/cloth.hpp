#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

namespace sailvis {

struct Vec3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

inline Vec3f operator+(Vec3f a, Vec3f b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3f operator-(Vec3f a, Vec3f b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3f operator*(Vec3f a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3f operator*(float s, Vec3f a) { return a * s; }
inline Vec3f& operator+=(Vec3f& a, Vec3f b) { return a = a + b; }
inline Vec3f& operator-=(Vec3f& a, Vec3f b) { return a = a - b; }
inline float dot(Vec3f a, Vec3f b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3f cross(Vec3f a, Vec3f b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(Vec3f a) { return std::sqrt(dot(a, a)); }

struct ClothMesh {
    std::vector<Vec3f> positions;
    std::vector<std::array<std::uint32_t, 3>> triangles;
};

// A capsule is the set of points within `radius` of the segment a-b.
struct Capsule {
    Vec3f a;
    Vec3f b;
    float radius = 0.0f;
};

struct ClothParams {
    // kg/m^2; particle masses are lumped from the rest-state triangle areas.
    float areal_density = 0.25f;
    // XPBD compliances. Stretch is m/N per edge; bending is rad/(N*m) per interior edge.
    float stretch_compliance = 0.0f;
    float bend_compliance = 1.0f;
    // 1/s, applied to every free particle's velocity each substep.
    float damping = 1.0f;
    Vec3f gravity{0.0f, 0.0f, -9.81f};
    // Substeps are sized to this rate, but never more than `max_substeps` per step(); a longer
    // dt is truncated so that each substep stays short enough for the solver and the colliders.
    float substep_hz = 480.0f;
    int max_substeps = 16;
    // Distance-constraint sweeps per substep. Bending is swept once; stretch is the error that
    // shows, so it gets the extra iterations.
    int stretch_iterations = 2;
    // m/s. Bounds per-substep travel so a particle cannot cross a thin collider in one substep.
    float max_speed = 30.0f;
    // m, kept between the cloth and every capsule surface.
    float collision_margin = 0.005f;
    // Fraction of a contacting particle's tangential motion removed per substep, 0 to 1.
    float collision_friction = 0.3f;
};

class Cloth {
public:
    // Particles listed in `pinned` follow the targets given to set_pins() and are never moved by
    // the solver; until set_pins() is called they hold their mesh positions.
    Cloth(const ClothMesh& mesh, std::span<const std::uint32_t> pinned,
          const ClothParams& params = {});

    // One target per pinned particle, in the order given to the constructor. The next step()
    // moves the pins linearly from their previous targets to these over its substeps.
    void set_pins(std::span<const Vec3f> targets);

    // Pa per triangle, pushing along the triangle's right-handed (counter-clockwise) normal.
    void set_pressure(std::span<const float> pascals);
    void set_uniform_pressure(float pascals);

    void set_colliders(std::span<const Capsule> capsules);

    // Allocation-free once constructed, except when set_colliders() grows the collider list.
    void step(float dt);

    int substeps_for(float dt) const;
    // The time step(dt) actually advances: dt, truncated when it would need more substeps than
    // the cap allows.
    float simulated_dt(float dt) const;

    std::span<const Vec3f> positions() const { return x_; }
    std::span<const Vec3f> velocities() const { return v_; }
    std::span<const std::array<std::uint32_t, 3>> triangles() const { return triangles_; }
    std::span<const std::uint32_t> pinned() const { return pinned_; }
    std::size_t particle_count() const { return x_.size(); }
    std::size_t triangle_count() const { return triangles_.size(); }
    std::size_t edge_count() const { return edges_.size(); }
    std::size_t bend_count() const { return bends_.size(); }
    const ClothParams& params() const { return params_; }
    ClothParams& params() { return params_; }

private:
    struct Edge {
        std::uint32_t i;
        std::uint32_t j;
        float rest;
    };
    // x1 and x2 are the vertices opposite the shared edge x3-x4.
    struct Bend {
        std::uint32_t x1;
        std::uint32_t x2;
        std::uint32_t x3;
        std::uint32_t x4;
        float rest;
    };

    void substep(float h, float pin_t0, float pin_t1);
    void accumulate_pressure();
    void solve_edges(float alpha);
    void solve_bends(float alpha);
    void solve_collisions();

    ClothParams params_;
    std::vector<Vec3f> x_;
    std::vector<Vec3f> prev_;
    std::vector<Vec3f> v_;
    std::vector<Vec3f> force_;
    std::vector<float> w_;
    std::vector<std::array<std::uint32_t, 3>> triangles_;
    std::vector<float> pressure_;
    std::vector<Edge> edges_;
    std::vector<Bend> bends_;
    std::vector<std::uint32_t> pinned_;
    std::vector<Vec3f> pin_from_;
    std::vector<Vec3f> pin_to_;
    std::vector<Capsule> colliders_;
    bool any_pressure_ = false;
};

}  // namespace sailvis
