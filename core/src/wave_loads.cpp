#include "sail/wave_loads.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "dossier_json.hpp"

namespace sail {

namespace {

using dossier::Document;
using dossier::Node;
using dossier::read_document;

double non_negative(const Node& entry) {
    const double v = entry.value();
    if (!(v >= 0.0)) entry.at("value").fail("expected a non-negative number");
    return v;
}

// A polygon corner: offset from the reference point (world frame), depth, water velocity.
struct Corner {
    Vec3 r;
    double d;
    Vec3 u;
};

// The polygon a convex polygon leaves on the side of depth `level` that `deeper` selects
// (d > level, or d < level). At most one more corner than it had.
int clip(const Corner* in, int n, double level, bool deeper, Corner* out) {
    int m = 0;
    for (int i = 0; i < n; ++i) {
        const Corner& a = in[i];
        const Corner& b = in[i + 1 == n ? 0 : i + 1];
        const bool keep_a = deeper ? a.d > level : a.d < level;
        const bool keep_b = deeper ? b.d > level : b.d < level;
        if (keep_a) out[m++] = a;
        if (keep_a != keep_b) {
            const double s = (a.d - level) / (a.d - b.d);
            out[m++] = {a.r + s * (b.r - a.r), level, a.u + s * (b.u - a.u)};
        }
    }
    return m;
}

// Area, centroid and area-mean water velocity of a planar convex polygon.
struct Patch {
    double area = 0.0;
    Vec3 centroid = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
};

Patch patch(const Corner* p, int n) {
    Patch out;
    for (int k = 1; k + 1 < n; ++k) {
        const double a = 0.5 * (p[k].r - p[0].r).cross(p[k + 1].r - p[0].r).norm();
        out.area += a;
        out.centroid += a * (p[0].r + p[k].r + p[k + 1].r);
        out.velocity += a * (p[0].u + p[k].u + p[k + 1].u);
    }
    if (out.area > 0.0) {
        out.centroid /= 3.0 * out.area;
        out.velocity /= 3.0 * out.area;
    }
    return out;
}

}  // namespace

WaveLoadParams load_wave_load_params(const std::filesystem::path& boat_dir, double mass,
                                     double gravity) {
    const Document doc = read_document(boat_dir / "wave_loads.json");
    const Document res_doc = read_document(boat_dir / "hull_resistance.json");
    const Node root = doc.root();
    const Node drag = root.at("pressure_drag");
    const Node slam = root.at("slamming");
    WaveLoadParams p;
    p.density = res_doc.root().at("water").at("density").positive_value();
    p.linear = non_negative(drag.at("linear"));
    p.quadratic = non_negative(drag.at("quadratic"));
    p.slam_coefficient = non_negative(slam.at("coefficient"));
    p.slam_threshold_speed = non_negative(slam.at("threshold_speed"));
    p.slam_band_depth = slam.at("band_depth").positive_value();
    p.slam_max_pressure = non_negative(slam.at("max_pressure"));
    p.slam_max_force = non_negative(slam.at("max_force_weight_ratio")) * mass * gravity;
    return p;
}

WaveLoadModule::WaveLoadModule(HydrostaticsModule& hydrostatics, WaveLoadParams params,
                               std::shared_ptr<const WaterCurrent> current)
    : hydrostatics_(hydrostatics), params_(std::move(params)), current_(std::move(current)) {
    hydrostatics_.set_velocity_sampling(true);
}

void WaveLoadModule::accumulate(const State& state, double t, Wrench& wrench) {
    if (!hydrostatics_.evaluated_at(state, t)) {
        Wrench unused;
        hydrostatics_.accumulate(state, t, unused);
    }
    const HydrostaticScratch& scratch = hydrostatics_.scratch();
    const TriMesh& mesh = hydrostatics_.mesh();
    const Mat3 rot = state.rotation();
    const Vec3 omega = rot * state.angular_velocity;
    const Vec3 omega_h(omega.x(), omega.y(), 0.0);
    const Vec3 heave(0.0, 0.0, state.world_linear_velocity().z());

    const bool moving_water = scratch.has_velocities;
    Vec3 uniform = Vec3::Zero();
    if (moving_water && current_) {
        const Vec3 at = state.position +
                        rot * (params_.current_reference_point -
                               hydrostatics_.params().reference_point);
        const Vec3 u = current_->velocity(at, t);
        uniform = Vec3(u.x(), u.y(), 0.0);
    }

    const double band = params_.slam_band_depth;
    const double threshold2 = params_.slam_threshold_speed * params_.slam_threshold_speed;
    const double half_rho_c = 0.5 * params_.density * params_.slam_coefficient;
    const auto drag = [this](double w) {
        return params_.linear * w + params_.quadratic * std::abs(w) * w;
    };

    WaveLoadResult result;
    Vec3 drag_force = Vec3::Zero();
    Vec3 drag_moment = Vec3::Zero();
    Vec3 slam_force = Vec3::Zero();
    Vec3 slam_moment = Vec3::Zero();

    const std::size_t count = std::min(params_.triangle_count, mesh.triangles.size());
    for (std::size_t k = 0; k < count; ++k) {
        const auto& tri = mesh.triangles[k];
        const double d[3] = {scratch.depths[tri[0]], scratch.depths[tri[1]], scratch.depths[tri[2]]};
        if (d[0] <= 0.0 && d[1] <= 0.0 && d[2] <= 0.0) continue;
        const bool submerged = d[0] >= 0.0 && d[1] >= 0.0 && d[2] >= 0.0;
        const bool in_band = d[0] < band || d[1] < band || d[2] < band;
        if (!moving_water && !in_band) continue;

        Corner corners[3];
        for (int i = 0; i < 3; ++i) {
            const auto v = static_cast<std::size_t>(tri[static_cast<std::size_t>(i)]);
            corners[i] = {scratch.offsets[v], d[i],
                          moving_water ? Vec3(scratch.velocities[v] - uniform) : Vec3::Zero()};
        }
        const Vec3 area_vector =
            0.5 * (corners[1].r - corners[0].r).cross(corners[2].r - corners[0].r);
        const double tri_area = area_vector.norm();
        if (!(tri_area > 1e-12)) continue;
        const Vec3 n = area_vector / tri_area;

        Corner wet[4];
        int wet_n = 3;
        if (submerged) {
            std::copy(corners, corners + 3, wet);
        } else {
            wet_n = clip(corners, 3, 0.0, true, wet);
        }

        if (moving_water) {
            const Patch p = patch(wet, wet_n);
            if (p.area > 0.0) {
                const double w0 = n.dot(heave + omega_h.cross(p.centroid));
                const double w = w0 - n.dot(p.velocity);
                const Vec3 f = -(p.area * (drag(w) - drag(w0))) * n;
                drag_force += f;
                drag_moment += p.centroid.cross(f);
            }
        }

        if (!in_band || !(half_rho_c > 0.0)) continue;
        Corner shallow[5];
        const int shallow_n = clip(wet, wet_n, band, false, shallow);
        const Patch p = patch(shallow, shallow_n);
        if (!(p.area > 0.0)) continue;
        const double w = n.dot(heave + omega_h.cross(p.centroid) - p.velocity);
        if (!(w > params_.slam_threshold_speed)) continue;
        const double pressure = std::min(half_rho_c * (w * w - threshold2), params_.slam_max_pressure);
        const Vec3 f = -(pressure * p.area) * n;
        slam_force += f;
        slam_moment += p.centroid.cross(f);
        ++result.slamming_triangles;
    }

    result.slam_force_uncapped = slam_force.norm();
    if (result.slam_force_uncapped > params_.slam_max_force) {
        const double scale = params_.slam_max_force / result.slam_force_uncapped;
        slam_force *= scale;
        slam_moment *= scale;
    }

    const Mat3 to_body = rot.transpose();
    result.pressure_drag.force = to_body * drag_force;
    result.pressure_drag.moment = to_body * drag_moment;
    result.slam.force = to_body * slam_force;
    result.slam.moment = to_body * slam_moment;
    result.wrench = result.pressure_drag;
    result.wrench += result.slam;
    wrench += result.wrench;
    last_ = result;
}

}  // namespace sail
