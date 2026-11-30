#include "sail/rigid_body.hpp"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <numbers>

namespace sail {

namespace {

Mat3 skew(const Vec3& a) {
    Mat3 s;
    s << 0.0, -a.z(), a.y(), a.z(), 0.0, -a.x(), -a.y(), a.x(), 0.0;
    return s;
}

Mat6 gyroscopic_jacobian(const Mat6& m, const Vec6& nu) {
    const Vec6 p = m * nu;
    const Mat3 pl = skew(p.head<3>());
    Mat6 by_velocity = Mat6::Zero();
    by_velocity.topRightCorner<3, 3>() = -pl;
    by_velocity.bottomLeftCorner<3, 3>() = -pl;
    by_velocity.bottomRightCorner<3, 3>() = -skew(p.tail<3>());
    Mat6 by_momentum = Mat6::Zero();
    by_momentum.topLeftCorner<3, 3>() = skew(nu.tail<3>());
    by_momentum.bottomLeftCorner<3, 3>() = skew(nu.head<3>());
    by_momentum.bottomRightCorner<3, 3>() = skew(nu.tail<3>());
    return by_velocity + by_momentum * m;
}

constexpr int kMaxNewtonIterations = 8;
constexpr double kNewtonTolerance = 1e-13;
constexpr double kMinHeelScale = 1e-6;

struct HeelScale {
    Vec6 value;
    Vec6 slope;
};

// Catmull-Rom through the table, which is even about 0 and pi, so the slope is 0 at both ends.
HeelScale interpolate_heel_scale(const std::vector<Vec6>& table, double heel) {
    const int last = static_cast<int>(table.size()) - 1;
    const double step = std::numbers::pi / last;
    const double a = std::min(std::abs(heel), std::numbers::pi);
    const int i = std::min(static_cast<int>(a / step), last - 1);
    const double t = a / step - i;
    const auto at = [&](int j) -> const Vec6& {
        if (j < 0) j = -j;
        if (j > last) j = 2 * last - j;
        return table[static_cast<std::size_t>(j)];
    };
    const Vec6& p0 = at(i - 1);
    const Vec6& p1 = at(i);
    const Vec6& p2 = at(i + 1);
    const Vec6& p3 = at(i + 2);
    const Vec6 c1 = p2 - p0;
    const Vec6 c2 = 2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3;
    const Vec6 c3 = -p0 + 3.0 * p1 - 3.0 * p2 + p3;
    HeelScale out;
    out.value = p1 + 0.5 * t * (c1 + t * (c2 + t * c3));
    out.slope = 0.5 * (c1 + t * (2.0 * c2 + 3.0 * t * c3)) / step;
    if (heel < 0.0) out.slope = -out.slope;
    return out;
}

struct HeelMass {
    // Body-frame M and dM/dheel.
    Mat6 mass;
    Mat6 slope;
    // dheel/dtheta for a small body-frame rotation theta.
    Vec3 gradient;
};

HeelMass heel_mass(const BodyProperties& body, const Mat3& rotation) {
    const double heel = heel_angle(rotation);
    const HeelScale scale = interpolate_heel_scale(body.heel_scale, heel);
    // A roll term (b^2 - T^2)^2 can reach 0 and the spline can undershoot it, so the scale is
    // floored, flat below the floor, to keep the square root and its slope finite.
    Vec6 root;
    Vec6 root_slope;
    for (int j = 0; j < 6; ++j) {
        const bool floored = !(scale.value[j] > kMinHeelScale);
        root[j] = std::sqrt(floored ? kMinHeelScale : scale.value[j]);
        root_slope[j] = floored ? 0.0 : 0.5 * scale.slope[j] / root[j];
    }
    const Mat6 heeled = root.asDiagonal() * body.added_mass * root.asDiagonal();
    const Mat6 heeled_slope = root_slope.asDiagonal() * body.added_mass * root.asDiagonal() +
                              root.asDiagonal() * body.added_mass * root_slope.asDiagonal();

    const double c = std::cos(heel);
    const double s = std::sin(heel);
    Mat3 rx;
    rx << 1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c;
    Mat3 rx_slope;
    rx_slope << 0.0, 0.0, 0.0, 0.0, -s, -c, 0.0, c, -s;
    Mat6 t = Mat6::Zero();
    t.topLeftCorner<3, 3>() = rx;
    t.bottomRightCorner<3, 3>() = rx;
    Mat6 t_slope = Mat6::Zero();
    t_slope.topLeftCorner<3, 3>() = rx_slope;
    t_slope.bottomRightCorner<3, 3>() = rx_slope;

    HeelMass out;
    out.mass = body.rigid_mass() + t.transpose() * heeled * t;
    const Mat6 half = t_slope.transpose() * heeled * t;
    out.slope = half + half.transpose() + t.transpose() * heeled_slope * t;

    // World up in the body frame is k; heel = atan2(k.y, k.z) and dk = k x dtheta.
    const Vec3 k = rotation.row(2).transpose();
    const double yz = k.y() * k.y() + k.z() * k.z();
    out.gradient = yz > 0.0 ? Vec3(1.0, -k.x() * k.y() / yz, -k.x() * k.z() / yz) : Vec3::UnitX();
    return out;
}

Vec6 heel_force(const HeelMass& h, const Vec6& nu) {
    Vec6 f = Vec6::Zero();
    f.tail<3>() = 0.5 * nu.dot(h.slope * nu) * h.gradient;
    return f;
}

// The heel frame's y axis in the body frame, the axis the heeled added mass's pitch terms are
// about.
Vec3 pitch_axis(const BodyProperties& body, const Mat3& rotation) {
    if (body.heel_scale.empty()) return Vec3::UnitY();
    const double heel = heel_angle(rotation);
    return Vec3(0.0, std::cos(heel), -std::sin(heel));
}

// The pitch Munk correction P(nu) and its Jacobian, for the body-frame added mass `added`.
struct PitchMunk {
    Mat6 added;
    Vec3 axis;
    double fraction = 0.0;

    Vec6 operator()(const Vec6& nu) const {
        Vec6 out = Vec6::Zero();
        if (fraction == 0.0) return out;
        const Vec3 p = added.topRows<3>() * nu;
        const Vec3 v = nu.head<3>();
        out.head<3>() = fraction * axis.dot(nu.tail<3>()) * axis.cross(p);
        out.tail<3>() = fraction * axis.dot(v.cross(p)) * axis;
        return out;
    }

    Mat6 jacobian(const Vec6& nu) const {
        Mat6 out = Mat6::Zero();
        if (fraction == 0.0) return out;
        const Eigen::Matrix<double, 3, 6> by_nu = added.topRows<3>();
        const Vec3 p = by_nu * nu;
        const Mat3 e = skew(axis);
        Eigen::Matrix<double, 1, 6> spin = Eigen::Matrix<double, 1, 6>::Zero();
        spin.tail<3>() = axis.transpose();
        Eigen::Matrix<double, 3, 6> cross_by_nu = skew(nu.head<3>()) * by_nu;
        cross_by_nu.leftCols<3>() -= skew(p);
        out.topRows<3>() = fraction * ((e * p) * spin + axis.dot(nu.tail<3>()) * e * by_nu);
        out.bottomRows<3>() = fraction * axis * (axis.transpose() * cross_by_nu);
        return out;
    }
};

PitchMunk pitch_munk(const BodyProperties& body, const Mat3& rotation, const Mat6& mass) {
    PitchMunk out;
    out.added = mass - body.rigid_mass();
    out.axis = pitch_axis(body, rotation);
    out.fraction = body.pitch_munk_correction;
    return out;
}

}  // namespace

Vec6 gyroscopic(const Mat6& m, const Vec6& nu) {
    const Vec6 p = m * nu;
    const Vec3 v = nu.head<3>();
    const Vec3 w = nu.tail<3>();
    Vec6 c;
    c.head<3>() = w.cross(p.head<3>());
    c.tail<3>() = w.cross(p.tail<3>()) + v.cross(p.head<3>());
    return c;
}

Mat6 BodyProperties::rigid_mass() const {
    Mat6 m = Mat6::Zero();
    m.topLeftCorner<3, 3>() = mass * Mat3::Identity();
    m.bottomRightCorner<3, 3>() = inertia;
    return m;
}

Mat6 BodyProperties::generalised_mass() const { return rigid_mass() + added_mass; }

Mat6 BodyProperties::generalised_mass(const Mat3& rotation) const {
    if (heel_scale.empty()) return generalised_mass();
    return heel_mass(*this, rotation).mass;
}

Vec6 gyroscopic(const BodyProperties& body, const Mat3& rotation, const Vec6& nu) {
    const Mat6 m = body.generalised_mass(rotation);
    return gyroscopic(m, nu) - pitch_munk(body, rotation, m)(nu);
}

Vec6 heel_force(const BodyProperties& body, const Mat3& rotation, const Vec6& nu) {
    if (body.heel_scale.empty()) return Vec6::Zero();
    return heel_force(heel_mass(body, rotation), nu);
}

Vec6 inertial_force(const BodyProperties& body, const Mat3& rotation, const Vec6& nu,
                    const WaterFlow& flow) {
    const Vec3 current = rotation.transpose() * flow.velocity;
    const Vec3 acceleration = rotation.transpose() * flow.acceleration;
    Vec6 relative = nu;
    relative.head<3>() -= current;
    Vec6 frame = Vec6::Zero();
    frame.head<3>() = body.mass * acceleration;
    Vec6 current_rate = Vec6::Zero();
    current_rate.head<3>() = acceleration - nu.tail<3>().cross(current);
    return body.generalised_mass(rotation) * current_rate - frame -
           gyroscopic(body, rotation, relative) + heel_force(body, rotation, relative);
}

void integrate_step(const BodyProperties& body, const Wrench& wrench, double dt, State& state,
                    const WaterFlow& flow) {
    const Mat3 rotation = state.rotation();
    Vec6 nu;
    nu << state.linear_velocity - rotation.transpose() * flow.velocity, state.angular_velocity;
    Vec6 tau;
    tau << wrench.force - body.mass * (rotation.transpose() * flow.acceleration), wrench.moment;
    const bool heeled = !body.heel_scale.empty();
    HeelMass h;
    if (heeled) {
        h = heel_mass(body, rotation);
    } else {
        h.mass = body.generalised_mass();
    }
    const Mat6& m = h.mass;
    const PitchMunk munk = pitch_munk(body, rotation, m);
    const auto configuration_force = [&](const Vec6& x) {
        return heeled ? heel_force(h, x) : Vec6::Zero().eval();
    };
    const auto coriolis = [&](const Vec6& x) { return (gyroscopic(m, x) - munk(x)).eval(); };

    // An explicit gyroscopic term pumps energy into any spin off a principal axis. At the
    // midpoint velocity it does no work, nu_mid . C(nu_mid) nu_mid = 0, so kinetic energy and
    // the momentum norms are conserved to the Newton tolerance. The heel force is taken at nu'
    // and the starting pose, as symplectic Euler takes dH/dq.
    Vec6 next = nu + dt * m.ldlt().solve(tau - coriolis(nu) + configuration_force(nu));
    for (int i = 0; i < kMaxNewtonIterations; ++i) {
        const Vec6 mid = 0.5 * (nu + next);
        const Vec6 residual =
            m * (next - nu) + dt * (coriolis(mid) - tau - configuration_force(next));
        Mat6 jacobian = m + 0.5 * dt * (gyroscopic_jacobian(m, mid) - munk.jacobian(mid));
        if (heeled) jacobian.bottomRows<3>() -= dt * h.gradient * (h.slope * next).transpose();
        const Vec6 delta = jacobian.partialPivLu().solve(residual);
        next -= delta;
        if (delta.norm() <= kNewtonTolerance * (1.0 + next.norm())) break;
    }
    const Vec3 v_new = next.head<3>();
    const Vec3 w_new = next.tail<3>();

    const Vec3 current_end = flow.velocity + dt * flow.acceleration;
    state.position += dt * (state.orientation * v_new + current_end);

    // Body-frame angular velocity composes on the right; the exact exponential keeps the
    // update a pure rotation for any step size.
    const double angle = w_new.norm() * dt;
    if (angle > 0.0) {
        const Quat dq(Eigen::AngleAxisd(angle, w_new.normalized()));
        state.orientation = state.orientation * dq;
    }
    state.orientation.normalize();

    Vec6 carried = next;
    if (heeled) {
        const Vec6 p = m * next;
        carried = heel_mass(body, state.rotation()).mass.ldlt().solve(p);
        // H's work over the step misses the kinetic energy the carried momentum gains or loses
        // at the end pose by O(dt^2) per step. Left in, that wanders by tens of percent in a
        // long tumble and blows up near 90 deg pitch.
        const double kinetic = 0.5 * p.dot(carried);
        const double error =
            dt * (0.5 * (nu + next)).dot(heel_force(h, next)) + kinetic - 0.5 * p.dot(next);
        if (kinetic > 0.0) carried *= std::sqrt(std::max(0.0, 1.0 - error / kinetic));
    }
    state.linear_velocity = carried.head<3>() + state.rotation().transpose() * current_end;
    state.angular_velocity = carried.tail<3>();
}

}  // namespace sail
