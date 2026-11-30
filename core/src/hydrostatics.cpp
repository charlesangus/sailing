#include "sail/hydrostatics.hpp"

#include <utility>

namespace sail {

namespace {

// Surface integrals over the wetted (sub)triangles, all positions relative to the reference
// point's world position. With d the depth, p the pressure head and n the outward normal:
//   pressure_area   = sum of  integral p n dA          (force   = -rho g pressure_area)
//   pressure_moment = sum of  integral p (r x n) dA    (moment  = -rho g pressure_moment)
//   volume, first_moment follow from the divergence theorem with fields chosen to vanish where
//   d = 0, so the unmeshed free-surface cap contributes nothing.
struct Accumulator {
    Vec3 pressure_area = Vec3::Zero();
    Vec3 pressure_moment = Vec3::Zero();
    Vec3 first_moment = Vec3::Zero();
    double volume = 0.0;
    double cap_area = 0.0;
};

// Exact for d and p linear over the triangle. For linear f, g on a triangle of area A with vertex
// values f_i, g_i:  integral f g dA = A/12 (sum f_i g_i + sum f_i * sum g_i).
//   volume:        div(-d z^)            = 1   ->  V        = -integral d n_z dA
//   x, y moments:  div(-x d z^)          = x   ->  int x dV = -integral x d n_z dA
//   z moment:      div(-(z d + d^2/2) z^) = z  ->  int z dV = -integral (z d + d^2/2) n_z dA
// using dd/dz = -1, which holds for any surface height field. Without a separate pressure, p is d.
template <bool kSeparatePressure>
inline void add_triangle(const Vec3& a, const Vec3& b, const Vec3& c, const double* d,
                         const double* p, Accumulator& acc) {
    const Vec3 area = 0.5 * (b - a).cross(c - a);
    const double sum_d = d[0] + d[1] + d[2];
    const double mean_d = sum_d / 3.0;
    const Vec3 mean_rd = (d[0] * a + d[1] * b + d[2] * c + sum_d * (a + b + c)) / 12.0;
    const double mean_dd = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] + sum_d * sum_d) / 12.0;

    if constexpr (kSeparatePressure) {
        const double sum_p = p[0] + p[1] + p[2];
        const Vec3 mean_rp = (p[0] * a + p[1] * b + p[2] * c + sum_p * (a + b + c)) / 12.0;
        acc.pressure_area += (sum_p / 3.0) * area;
        acc.pressure_moment += mean_rp.cross(area);
    } else {
        acc.pressure_area += mean_d * area;
        acc.pressure_moment += mean_rd.cross(area);
    }
    acc.volume -= mean_d * area.z();
    acc.first_moment.x() -= mean_rd.x() * area.z();
    acc.first_moment.y() -= mean_rd.y() * area.z();
    acc.first_moment.z() -= (mean_rd.z() + 0.5 * mean_dd) * area.z();
    acc.cap_area -= area.z();
}

// Clips a triangle with at least one vertex above and one below the surface to its submerged
// part, the polygon on the d > 0 side. That polygon is a triangle (one vertex under) or a
// quadrilateral (two under), the two cases of Kerner's waterline split; the quadrilateral is fanned
// into two triangles. The waterline points have d = 0 and, being on the surface, p = 0 exactly.
template <bool kSeparatePressure>
inline void add_cut_triangle(const Vec3* r, const double* d, const double* p, Accumulator& acc) {
    Vec3 poly[4];
    double depth[4];
    double pressure[4];
    int n = 0;
    for (int i = 0; i < 3; ++i) {
        const int j = i == 2 ? 0 : i + 1;
        const bool in_i = d[i] > 0.0;
        if (in_i) {
            poly[n] = r[i];
            depth[n] = d[i];
            pressure[n] = p[i];
            ++n;
        }
        if (in_i != (d[j] > 0.0)) {
            const double s = d[i] / (d[i] - d[j]);
            poly[n] = r[i] + s * (r[j] - r[i]);
            depth[n] = 0.0;
            pressure[n] = 0.0;
            ++n;
        }
    }
    for (int k = 1; k + 1 < n; ++k) {
        const double dk[3] = {depth[0], depth[k], depth[k + 1]};
        const double pk[3] = {pressure[0], pressure[k], pressure[k + 1]};
        add_triangle<kSeparatePressure>(poly[0], poly[k], poly[k + 1], dk, pk, acc);
    }
}

// vertex_depth(r, i, pressure) returns vertex i's depth and, with kSeparatePressure, sets its
// pressure head.
template <bool kSeparatePressure, typename VertexDepth, typename DepthAt>
HydrostaticResult integrate(const TriMesh& mesh, const State& pose, const HydrostaticParams& params,
                            HydrostaticScratch& scratch, VertexDepth vertex_depth,
                            DepthAt depth_at) {
    const Mat3 rot = pose.rotation();
    const std::size_t nv = mesh.vertices.size();
    scratch.offsets.resize(nv);
    scratch.depths.resize(nv);
    scratch.pressure_heads.resize(nv);
    for (std::size_t i = 0; i < nv; ++i) {
        const Vec3 r = rot * (mesh.vertices[i] - params.reference_point);
        scratch.offsets[i] = r;
        double pressure = 0.0;
        scratch.depths[i] = vertex_depth(r, i, pressure);
        scratch.pressure_heads[i] = kSeparatePressure ? pressure : scratch.depths[i];
    }

    HydrostaticResult result;
    Accumulator acc;
    for (const auto& tri : mesh.triangles) {
        const double d[3] = {scratch.depths[tri[0]], scratch.depths[tri[1]], scratch.depths[tri[2]]};
        if (d[0] <= 0.0 && d[1] <= 0.0 && d[2] <= 0.0) continue;
        const double ph[3] = {scratch.pressure_heads[tri[0]], scratch.pressure_heads[tri[1]],
                              scratch.pressure_heads[tri[2]]};
        const Vec3 r[3] = {scratch.offsets[tri[0]], scratch.offsets[tri[1]], scratch.offsets[tri[2]]};
        if (d[0] >= 0.0 && d[1] >= 0.0 && d[2] >= 0.0) {
            add_triangle<kSeparatePressure>(r[0], r[1], r[2], d, ph, acc);
            ++result.submerged_triangles;
        } else {
            add_cut_triangle<kSeparatePressure>(r, d, ph, acc);
            ++result.cut_triangles;
        }
    }

    const double rho_g = params.density * params.gravity;
    Vec3 force = -rho_g * acc.pressure_area;
    Vec3 moment = -rho_g * acc.pressure_moment;
    double volume = acc.volume;
    Vec3 first_moment = acc.first_moment;

    for (const VolumeCorrection& c : params.corrections) {
        const Vec3 r = rot * (c.centroid - params.reference_point);
        if (depth_at(r) <= 0.0) continue;
        const Vec3 lift(0.0, 0.0, rho_g * c.volume);
        force -= lift;
        moment -= r.cross(lift);
        volume -= c.volume;
        first_moment -= c.volume * r;
        result.correction_volume += c.volume;
    }

    result.volume = volume;
    result.centre_of_buoyancy =
        volume > 0.0 ? Vec3(pose.position + first_moment / volume) : pose.position;
    result.waterplane_area = acc.cap_area;
    result.force_world = force;
    result.moment_world = moment;
    result.wrench.force = rot.transpose() * force;
    result.wrench.moment = rot.transpose() * moment;
    return result;
}

}  // namespace

HydrostaticResult compute_hydrostatics(const TriMesh& mesh, const State& pose,
                                       const WaterSurface& water, double t,
                                       const HydrostaticParams& params,
                                       HydrostaticScratch& scratch) {
    if (const auto* flat = dynamic_cast<const FlatWater*>(&water)) {
        scratch.has_velocities = false;
        const double head = flat->level() - pose.position.z();
        const auto depth = [head](const Vec3& r) { return head - r.z(); };
        return integrate<false>(
            mesh, pose, params, scratch,
            [&depth](const Vec3& r, std::size_t, double&) { return depth(r); }, depth);
    }
    const Vec3 origin = pose.position;
    const auto depth = [&water, &origin, t](const Vec3& r) {
        return water.height(origin.x() + r.x(), origin.y() + r.y(), t) - (origin.z() + r.z());
    };
    const bool with_velocity = scratch.sample_velocities;
    scratch.has_velocities = with_velocity;
    if (with_velocity) scratch.velocities.resize(mesh.vertices.size());
    return integrate<true>(
        mesh, pose, params, scratch,
        [&water, &origin, &scratch, t, with_velocity](const Vec3& r, std::size_t i,
                                                      double& pressure) {
            const Vec3 p = origin + r;
            return water.height_and_pressure(p, t, pressure,
                                             with_velocity ? &scratch.velocities[i] : nullptr) -
                   p.z();
        },
        depth);
}

HydrostaticResult compute_hydrostatics(const TriMesh& mesh, const State& pose, double water_level,
                                       const HydrostaticParams& params) {
    HydrostaticScratch scratch;
    return compute_hydrostatics(mesh, pose, FlatWater(water_level), 0.0, params, scratch);
}

HydrostaticsModule::HydrostaticsModule(TriMesh mesh, HydrostaticParams params,
                                       std::shared_ptr<const WaterSurface> water)
    : mesh_(std::move(mesh)),
      params_(std::move(params)),
      water_(water ? std::move(water) : std::make_shared<const FlatWater>(0.0)) {
    scratch_.offsets.resize(mesh_.vertices.size());
    scratch_.depths.resize(mesh_.vertices.size());
    scratch_.pressure_heads.resize(mesh_.vertices.size());
}

void HydrostaticsModule::set_water(std::shared_ptr<const WaterSurface> water) {
    water_ = water ? std::move(water) : std::make_shared<const FlatWater>(0.0);
}

void HydrostaticsModule::accumulate(const State& state, double t, Wrench& wrench) {
    last_ = compute_hydrostatics(mesh_, state, *water_, t, params_, scratch_);
    evaluated_ = true;
    last_t_ = t;
    last_position_ = state.position;
    last_orientation_ = state.orientation;
    wrench += last_.wrench;
}

bool HydrostaticsModule::evaluated_at(const State& state, double t) const {
    return evaluated_ && t == last_t_ && state.position == last_position_ &&
           state.orientation.coeffs() == last_orientation_.coeffs();
}

}  // namespace sail
