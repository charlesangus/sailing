#include "sail/mass_model.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

namespace sail {

namespace {

// Thin uniform shell over the six faces of an a x b x c box. Each face contributes its own
// plate inertia plus the parallel-axis term for its offset from the centre.
Mat3 shell_box_inertia(double m, const Vec3& d) {
    const double a = d.x();
    const double b = d.y();
    const double c = d.z();
    const double ax = b * c;
    const double ay = a * c;
    const double az = a * b;
    const double area = 2.0 * (ax + ay + az);
    const double sigma = m / area;
    const double ixx = ax * (b * b + c * c) / 12.0 + ay * (c * c / 12.0 + b * b / 4.0) +
                       az * (b * b / 12.0 + c * c / 4.0);
    const double iyy = ay * (a * a + c * c) / 12.0 + ax * (c * c / 12.0 + a * a / 4.0) +
                       az * (a * a / 12.0 + c * c / 4.0);
    const double izz = az * (a * a + b * b) / 12.0 + ax * (b * b / 12.0 + a * a / 4.0) +
                       ay * (a * a / 12.0 + b * b / 4.0);
    return (2.0 * sigma * Vec3(ixx, iyy, izz)).asDiagonal();
}

struct Segment {
    // Section-plane (y, z), counter-clockwise about the immersed body seen from ahead.
    Eigen::Vector2d a;
    Eigen::Vector2d b;
};

struct Station {
    double x = 0.0;
    std::vector<Segment> outline;
};

std::vector<Station> slice(const TriMesh& mesh, int count) {
    double lo = mesh.vertices.front().x();
    double hi = lo;
    for (const Vec3& v : mesh.vertices) {
        lo = std::min(lo, v.x());
        hi = std::max(hi, v.x());
    }
    std::vector<Station> stations(static_cast<std::size_t>(count));
    const double dx = (hi - lo) / count;
    for (int i = 0; i < count; ++i) stations[static_cast<std::size_t>(i)].x = lo + (i + 0.5) * dx;
    for (const auto& tri : mesh.triangles) {
        const Vec3& p0 = mesh.vertices[tri[0]];
        const Vec3& p1 = mesh.vertices[tri[1]];
        const Vec3& p2 = mesh.vertices[tri[2]];
        const Vec3 n = (p1 - p0).cross(p2 - p0);
        const Eigen::Vector2d tangent(-n.z(), n.y());
        const double tlo = std::min({p0.x(), p1.x(), p2.x()});
        const double thi = std::max({p0.x(), p1.x(), p2.x()});
        for (Station& st : stations) {
            if (st.x < tlo || st.x >= thi) continue;
            Eigen::Vector2d hits[2];
            int found = 0;
            const Vec3* corners[3] = {&p0, &p1, &p2};
            for (int e = 0; e < 3 && found < 2; ++e) {
                const Vec3& u = *corners[e];
                const Vec3& w = *corners[(e + 1) % 3];
                if ((u.x() >= st.x) == (w.x() >= st.x)) continue;
                const double f = (st.x - u.x()) / (w.x() - u.x());
                const Vec3 q = u + f * (w - u);
                hits[found++] = Eigen::Vector2d(q.y(), q.z());
            }
            if (found < 2) continue;
            if ((hits[1] - hits[0]).dot(tangent) < 0.0) std::swap(hits[0], hits[1]);
            st.outline.push_back({hits[0], hits[1]});
        }
    }
    return stations;
}

struct Immersed {
    double area = 0.0;
    double breadth = 0.0;
};

// The part of the section below the waterline k . r = level, k = (sin heel, cos heel). With the
// origin on the waterline the closing chord adds nothing to the shoelace area, and the outline
// below it spans the chord, so their sums give the area and the waterline breadth.
Immersed immerse(const Station& st, double heel, double level) {
    const Eigen::Vector2d k(std::sin(heel), std::cos(heel));
    const Eigen::Vector2d along(k.y(), -k.x());
    const Eigen::Vector2d origin = level * k;
    double twice_area = 0.0;
    double chord = 0.0;
    for (const Segment& seg : st.outline) {
        Eigen::Vector2d a = seg.a - origin;
        Eigen::Vector2d b = seg.b - origin;
        const double da = k.dot(a);
        const double db = k.dot(b);
        if (da >= 0.0 && db >= 0.0) continue;
        const Eigen::Vector2d crossing = a + da / (da - db) * (b - a);
        if (da > 0.0) a = crossing;
        if (db > 0.0) b = crossing;
        twice_area += a.x() * b.y() - a.y() * b.x();
        chord += (b - a).dot(along);
    }
    return {0.5 * twice_area, std::abs(chord)};
}

Immersed immersed_sum(const std::vector<Station>& stations, double heel, double level) {
    Immersed sum;
    for (const Station& st : stations) {
        const Immersed im = immerse(st, heel, level);
        sum.area += im.area;
        sum.breadth += im.breadth;
    }
    return sum;
}

// The area sum grows with the level at the rate of the breadth sum; Newton steps that leave the
// bracket fall back to bisection.
double waterline_level(const std::vector<Station>& stations, double heel, double target) {
    double lo = -10.0;
    double hi = 10.0;
    double level = 0.0;
    for (int i = 0; i < 100; ++i) {
        const Immersed sum = immersed_sum(stations, heel, level);
        const double error = sum.area - target;
        if (std::abs(error) <= 1e-12 * target) break;
        (error < 0.0 ? lo : hi) = level;
        const double newton = sum.breadth > 0.0 ? level - error / sum.breadth : lo - 1.0;
        level = newton > lo && newton < hi ? newton : 0.5 * (lo + hi);
    }
    return level;
}

// Unnormalised (surge, sway, heave, roll, pitch, yaw) strip sums at `heel`, each station's
// immersed section replaced by the half-ellipse of the same waterline breadth and area.
Vec6 strip_sums(const std::vector<Station>& stations, double heel, double target) {
    const double level = waterline_level(stations, heel, target);
    Vec6 sums = Vec6::Zero();
    sums[0] = 1.0;
    for (const Station& st : stations) {
        const Immersed im = immerse(st, heel, level);
        const double b = 0.5 * im.breadth;
        if (!(im.area > 0.0) || b < 1e-3) continue;
        const double t = 2.0 * im.area / (std::numbers::pi * b);
        const double b2 = b * b;
        const double t2 = t * t;
        const double x2 = st.x * st.x;
        sums[1] += t2;
        sums[2] += b2;
        sums[3] += (b2 - t2) * (b2 - t2);
        sums[4] += b2 * x2;
        sums[5] += t2 * x2;
    }
    return sums;
}

}  // namespace

Mat3 item_inertia(const MassItem& item) {
    const Vec3& d = item.dims;
    switch (item.shape) {
        case MassShape::point:
            return Mat3::Zero();
        case MassShape::box:
            return (item.mass / 12.0 *
                    Vec3(d.y() * d.y() + d.z() * d.z(), d.x() * d.x() + d.z() * d.z(),
                         d.x() * d.x() + d.y() * d.y()))
                .asDiagonal();
        case MassShape::shell_box:
            return shell_box_inertia(item.mass, d);
    }
    return Mat3::Zero();
}

MassProperties combine(std::span<const MassItem> items) {
    MassProperties out;
    Vec3 moment = Vec3::Zero();
    for (const MassItem& item : items) {
        out.mass += item.mass;
        moment += item.mass * item.cg;
    }
    if (!(out.mass > 0.0)) throw std::invalid_argument("combine: total mass is not positive");
    out.cg = moment / out.mass;
    for (const MassItem& item : items) {
        const Vec3 r = item.cg - out.cg;
        out.inertia += item_inertia(item) +
                       item.mass * (r.squaredNorm() * Mat3::Identity() - r * r.transpose());
    }
    return out;
}

Mat6 strip_added_mass(const HullDims& hull, const AddedMassCoefficients& coeffs, double density,
                      double rigid_mass) {
    const double factor = coeffs.length_factor.value_or(hull.cp);
    const double length = factor * hull.lwl;
    if (!(length > 0.0 && hull.bwl > 0.0 && hull.tc > 0.0 && density > 0.0)) {
        throw std::invalid_argument("strip_added_mass: hull dimensions must be positive");
    }
    const double pi = std::numbers::pi;
    const double b2 = 0.25 * hull.bwl * hull.bwl;
    const double t2 = hull.tc * hull.tc;
    const double sway = density * pi * t2 / 2.0 * length;
    const double heave = density * pi * b2 / 2.0 * length;
    const double roll = density * pi * (b2 - t2) * (b2 - t2) / 16.0 * length;
    const double gyradius2 = length * length / 12.0;

    Vec6 diag;
    diag << coeffs.surge_fraction * rigid_mass, coeffs.sway_scale * sway,
        coeffs.heave_scale * heave, coeffs.roll_scale * roll,
        coeffs.pitch_scale * heave * gyradius2, coeffs.yaw_scale * sway * gyradius2;
    return diag.asDiagonal();
}

std::vector<Vec6> heel_added_mass_scale(const TriMesh& canoe, int samples, int stations) {
    if (canoe.vertices.empty() || samples < 2 || stations < 1) {
        throw std::invalid_argument("heel_added_mass_scale: empty mesh or too few samples");
    }
    const std::vector<Station> sections = slice(canoe, stations);
    const double target = immersed_sum(sections, 0.0, 0.0).area;
    if (!(target > 0.0)) {
        throw std::invalid_argument("heel_added_mass_scale: mesh has no volume below z = 0");
    }
    const Vec6 upright = strip_sums(sections, 0.0, target);
    std::vector<Vec6> table;
    table.reserve(static_cast<std::size_t>(samples));
    for (int i = 0; i < samples; ++i) {
        const double heel = std::numbers::pi * i / (samples - 1);
        table.push_back(strip_sums(sections, heel, target).cwiseQuotient(upright));
    }
    return table;
}

MassModel::MassModel(BoatData data, MassConfiguration configuration)
    : data_(std::move(data)), configuration_(configuration) {
    crew_.name = "crew";
    crew_.in_displacement = false;
    const std::filesystem::path canoe = data_.directory / "hull_physics.obj";
    if (!data_.directory.empty() && std::filesystem::exists(canoe)) {
        heel_scale_ = heel_added_mass_scale(load_obj(canoe));
    }
    set_configuration(configuration);
}

MassModel MassModel::load(const std::filesystem::path& boat_dir, MassConfiguration configuration) {
    return MassModel(load_boat_data(boat_dir), configuration);
}

void MassModel::set_configuration(MassConfiguration configuration) {
    configuration_ = configuration;
    const CrewData& crew = data_.crew;
    crew_.cg = Vec3(crew.x, 0.0, data_.sheer_z(crew.x) + crew.height_above_sheer);
    switch (configuration) {
        case MassConfiguration::measurement_trim:
            crew_.mass = 0.0;
            break;
        case MassConfiguration::sailing:
            crew_.mass = crew.sailing_mass;
            break;
        case MassConfiguration::orc_stability:
            crew_.mass = crew.orc_stability_mass;
            crew_.cg.z() = crew.orc_stability_z;
            break;
    }
    recompute();
}

void MassModel::set_crew_position(double y, double z) {
    crew_.cg.y() = y;
    crew_.cg.z() = z;
    recompute();
}

void MassModel::set_crew_mass(double mass) {
    if (!(mass >= 0.0)) throw std::invalid_argument("MassModel: crew mass must be non-negative");
    crew_.mass = mass;
    recompute();
}

void MassModel::recompute() {
    const bool carried = configuration_ == MassConfiguration::sailing;
    std::vector<MassItem> items;
    items.reserve(data_.items.size() + 1);
    for (const MassItem& item : data_.items) {
        if (item.in_displacement || carried) items.push_back(item);
    }
    if (crew_.mass > 0.0) items.push_back(crew_);
    total_ = combine(items);
}

Mat6 MassModel::added_mass() const {
    return strip_added_mass(data_.hull, data_.added_mass, data_.density, total_.mass);
}

BodyProperties MassModel::body_properties() const {
    BodyProperties body;
    body.mass = total_.mass;
    body.inertia = total_.inertia;
    body.added_mass = added_mass();
    body.heel_scale = heel_scale_;
    return body;
}

}  // namespace sail
