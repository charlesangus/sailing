#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "sail/gravity.hpp"
#include "sail/rigid_body.hpp"
#include "sail/simulation.hpp"

namespace {

using sail::BodyProperties;
using sail::ForceModule;
using sail::Simulation;
using sail::State;
using sail::Vec3;
using sail::Wrench;

constexpr double kG = sail::kGravity;


Vec3 world_angular_momentum(const BodyProperties& body, const State& s) {
    return s.rotation() * (body.inertia * s.angular_velocity);
}

void run_seconds(Simulation& sim, double seconds) {
    const auto steps = static_cast<int>(std::llround(seconds / Simulation::kFixedDt));
    for (int i = 0; i < steps; ++i) sim.step();
}

}  // namespace

TEST_CASE("free fall under a gravity module matches g t^2 / 2") {
    BodyProperties body;
    body.mass = 1200.0;
    State initial;
    initial.position = Vec3(3.0, -2.0, 100.0);
    Simulation sim(body, initial);
    sim.add_module(std::make_unique<sail::GravityModule>(body.mass));

    // Semi-implicit Euler overshoots the drop by a factor (1 + 1/n) after n steps, so the run
    // must exceed 1000 steps for the 0.1% bound to hold.
    const double t = 10.0;
    run_seconds(sim, t);

    REQUIRE(sim.time() == doctest::Approx(t));
    const double expected_drop = 0.5 * kG * t * t;
    const double drop = initial.position.z() - sim.state().position.z();
    CHECK(std::abs(drop - expected_drop) / expected_drop < 1e-3);
    CHECK(sim.state().position.x() == doctest::Approx(3.0));
    CHECK(sim.state().position.y() == doctest::Approx(-2.0));
}

TEST_CASE("torque-free spin about a principal axis conserves angular momentum") {
    BodyProperties body;
    body.mass = 50.0;
    body.inertia = Vec3(2.0, 3.0, 5.0).asDiagonal();

    for (int axis = 0; axis < 3; ++axis) {
        CAPTURE(axis);
        State initial;
        initial.orientation = sail::Quat(Eigen::AngleAxisd(0.3, Vec3(1.0, 2.0, 3.0).normalized()));
        initial.angular_velocity = Vec3::Zero();
        initial.angular_velocity[axis] = 4.0;
        Simulation sim(body, initial);

        const Vec3 l0 = world_angular_momentum(body, sim.state());
        double worst = 0.0;
        const int steps = static_cast<int>(std::llround(60.0 / Simulation::kFixedDt));
        for (int i = 0; i < steps; ++i) {
            sim.step();
            const double err = (world_angular_momentum(body, sim.state()) - l0).norm() / l0.norm();
            if (err > worst) worst = err;
        }
        CHECK(worst < 1e-3);
        CHECK(std::abs(sim.state().orientation.norm() - 1.0) < 1e-12);
    }
}

TEST_CASE("torque-free spin about a non-principal axis conserves |L| and kinetic energy") {
    BodyProperties body;
    body.mass = 10.0;
    body.inertia = Vec3(1.0, 2.0, 3.0).asDiagonal();

    State initial;
    initial.orientation = sail::Quat(Eigen::AngleAxisd(0.4, Vec3(-1.0, 0.5, 2.0).normalized()));
    initial.angular_velocity = Vec3(1.0, 1.0, 1.0);
    Simulation sim(body, initial);

    const auto energy = [&] {
        const Vec3& w = sim.state().angular_velocity;
        return 0.5 * w.dot(body.inertia * w);
    };
    const Vec3 l0 = world_angular_momentum(body, sim.state());
    const double e0 = energy();
    double worst_norm = 0.0;
    double worst_vector = 0.0;
    double worst_energy = 0.0;
    const int steps = static_cast<int>(std::llround(60.0 / Simulation::kFixedDt));
    for (int i = 0; i < steps; ++i) {
        sim.step();
        const Vec3 l = world_angular_momentum(body, sim.state());
        worst_norm = std::max(worst_norm, std::abs(l.norm() / l0.norm() - 1.0));
        worst_vector = std::max(worst_vector, (l - l0).norm() / l0.norm());
        worst_energy = std::max(worst_energy, std::abs(energy() / e0 - 1.0));
    }
    MESSAGE("non-principal spin over 60 s: |L| drift " << worst_norm << ", L direction drift "
                                                       << worst_vector << ", energy drift "
                                                       << worst_energy);
    CHECK(worst_norm < 5e-3);
    CHECK(worst_energy < 5e-3);
    CHECK(worst_vector < 5e-3);
}

TEST_CASE("torque-free motion with added mass conserves kinetic energy and momentum norms") {
    BodyProperties body;
    body.mass = 1500.0;
    body.inertia << 2500.0, 0.0, -120.0, 0.0, 6000.0, 0.0, -120.0, 0.0, 7000.0;
    sail::Mat6 added = sail::Mat6::Zero();
    added.diagonal() << 75.0, 900.0, 2600.0, 400.0, 9000.0, 3000.0;
    added(1, 5) = added(5, 1) = 150.0;
    added(2, 4) = added(4, 2) = -300.0;
    body.added_mass = added;
    const sail::Mat6 m = body.generalised_mass();

    State initial;
    initial.linear_velocity = Vec3(3.0, 0.4, -0.2);
    initial.angular_velocity = Vec3(0.6, -0.3, 0.5);
    Simulation sim(body, initial);

    const auto momentum = [&] {
        sail::Vec6 nu;
        nu << sim.state().linear_velocity, sim.state().angular_velocity;
        return sail::Vec6(m * nu);
    };
    const auto energy = [&] {
        sail::Vec6 nu;
        nu << sim.state().linear_velocity, sim.state().angular_velocity;
        return 0.5 * nu.dot(m * nu);
    };
    const double e0 = energy();
    const sail::Vec6 p0 = momentum();
    const double lin0 = p0.head<3>().norm();
    const double cross0 = p0.head<3>().dot(p0.tail<3>());
    double worst_energy = 0.0;
    double worst_linear = 0.0;
    double worst_cross = 0.0;
    const int steps = static_cast<int>(std::llround(60.0 / Simulation::kFixedDt));
    for (int i = 0; i < steps; ++i) {
        sim.step();
        const sail::Vec6 p = momentum();
        worst_energy = std::max(worst_energy, std::abs(energy() / e0 - 1.0));
        worst_linear = std::max(worst_linear, std::abs(p.head<3>().norm() / lin0 - 1.0));
        worst_cross = std::max(worst_cross, std::abs(p.head<3>().dot(p.tail<3>()) - cross0) /
                                                (lin0 * p0.tail<3>().norm()));
    }
    MESSAGE("added-mass motion over 60 s: energy drift " << worst_energy << ", |p_lin| drift "
                                                         << worst_linear << ", p_lin.p_ang drift "
                                                         << worst_cross);
    CHECK(worst_energy < 5e-3);
    CHECK(worst_linear < 5e-3);
    CHECK(worst_cross < 5e-3);
}

namespace {

// Sway grows and heave and roll shrink with heel by factors of 3 to 5, as a heeled hull's sections
// do.
BodyProperties heeling_body() {
    BodyProperties body;
    body.mass = 1800.0;
    body.inertia = Vec3(2000.0, 6000.0, 7000.0).asDiagonal();
    body.added_mass.diagonal() << 90.0, 340.0, 5200.0, 500.0, 5700.0, 380.0;
    constexpr int kSamples = 37;
    for (int i = 0; i < kSamples; ++i) {
        const double s = std::sin(std::numbers::pi * i / (kSamples - 1));
        body.heel_scale.push_back((sail::Vec6() << 1.0, 1.0 + 2.0 * s * s, 1.0 - 0.7 * s * s,
                                   1.0 - 0.8 * s * s, 1.0 - 0.5 * s * s, 1.0 + 4.0 * s * s)
                                      .finished());
    }
    return body;
}

struct Drift {
    double energy = 0.0;
    double linear = 0.0;
    double angular = 0.0;
    double heel_travel = 0.0;
};

Drift heeling_drift(const Vec3& v, const Vec3& w, double seconds) {
    const BodyProperties body = heeling_body();
    State initial;
    initial.orientation = sail::Quat(Eigen::AngleAxisd(0.4, Vec3::UnitZ()));
    initial.linear_velocity = v;
    initial.angular_velocity = w;
    Simulation sim(body, initial);

    // World momentum about the world origin: p_lin and p_ang + r x p_lin. Only the vertical part
    // of the angular momentum is conserved, as M changes with any rotation but a yaw.
    const auto momentum = [&] {
        const State& s = sim.state();
        sail::Vec6 nu;
        nu << s.linear_velocity, s.angular_velocity;
        const sail::Vec6 p = body.generalised_mass(s.rotation()) * nu;
        const Vec3 lin = s.rotation() * p.head<3>();
        return std::pair{lin, Vec3(s.rotation() * p.tail<3>() + s.position.cross(lin))};
    };
    const auto energy = [&] {
        const State& s = sim.state();
        sail::Vec6 nu;
        nu << s.linear_velocity, s.angular_velocity;
        return 0.5 * nu.dot(body.generalised_mass(s.rotation()) * nu);
    };
    const double e0 = energy();
    const auto [lin0, ang0] = momentum();
    Drift d;
    double heel = sail::heel_angle(sim.state().rotation());
    const int steps = static_cast<int>(std::llround(seconds / Simulation::kFixedDt));
    for (int i = 0; i < steps; ++i) {
        sim.step();
        const auto [lin, ang] = momentum();
        d.energy = std::max(d.energy, std::abs(energy() / e0 - 1.0));
        if (lin0.norm() > 0.0) d.linear = std::max(d.linear, (lin - lin0).norm() / lin0.norm());
        d.angular = std::max(d.angular, std::abs(ang.z() - ang0.z()) / ang0.norm());
        const double next = sail::heel_angle(sim.state().rotation());
        d.heel_travel += std::abs(std::remainder(next - heel, 2.0 * std::numbers::pi));
        heel = next;
    }
    return d;
}

}  // namespace

TEST_CASE("torque-free roll with heel-dependent added mass conserves energy and momentum") {
    // Rolling through every heel. Pitch stays far from 90 deg, where heel is undefined.
    const Drift spin = heeling_drift(Vec3::Zero(), Vec3(0.9, 0.02, 0.03), 60.0);
    // With leeway and heave as well, briefly: a moving body in ideal fluid soon turns broadside
    // by the Munk moment and pitches up through 90 deg.
    const Drift moving = heeling_drift(Vec3(3.0, 0.3, -0.1), Vec3(0.9, 0.02, 0.03), 3.0);
    MESSAGE("heel-dependent added mass: spin over 60 s, energy drift "
            << spin.energy << ", world angular momentum drift " << spin.angular
            << "; moving over 3 s, energy drift " << moving.energy << ", p_lin drift "
            << moving.linear);
    CHECK(spin.heel_travel > 10.0 * std::numbers::pi);
    CHECK(spin.energy < 1e-9);
    CHECK(spin.angular < 5e-3);
    CHECK(moving.heel_travel > 2.0);
    CHECK(moving.energy < 1e-9);
    CHECK(moving.linear < 5e-3);
}

TEST_CASE("heel-dependent added mass keeps its heave term vertical") {
    BodyProperties body;
    body.mass = 1000.0;
    body.added_mass.diagonal() << 50.0, 300.0, 5000.0, 400.0, 6000.0, 400.0;
    body.heel_scale.assign(2, sail::Vec6::Ones());
    const double heel = 0.5;
    const sail::Mat3 r = (Eigen::AngleAxisd(1.1, Vec3::UnitZ()) *
                          Eigen::AngleAxisd(0.05, Vec3::UnitY()) *
                          Eigen::AngleAxisd(heel, Vec3::UnitX()))
                             .toRotationMatrix();
    REQUIRE(sail::heel_angle(r) == doctest::Approx(heel));
    const sail::Mat6 m = body.generalised_mass(r);
    const sail::Mat3 rx = Eigen::AngleAxisd(heel, Vec3::UnitX()).toRotationMatrix();
    const sail::Mat3 linear = rx * m.topLeftCorner<3, 3>() * rx.transpose();
    CHECK((linear - sail::Mat3(Vec3(1050.0, 1300.0, 6000.0).asDiagonal())).norm() < 1e-9);
    CHECK((m - m.transpose()).norm() < 1e-9);

    body.heel_scale.clear();
    CHECK(body.generalised_mass(r) == body.generalised_mass());
}

TEST_CASE("intermediate-axis spin tumbles (Dzhanibekov effect)") {
    BodyProperties body;
    body.mass = 10.0;
    body.inertia = Vec3(1.0, 2.0, 3.0).asDiagonal();

    State initial;
    initial.angular_velocity = Vec3(1e-3, 5.0, 1e-3);
    Simulation sim(body, initial);

    const Vec3 initial_axis_world = sim.state().rotation().col(1);
    bool body_rate_flipped = false;
    bool axis_flipped = false;
    const int steps = static_cast<int>(std::llround(20.0 / Simulation::kFixedDt));
    for (int i = 0; i < steps; ++i) {
        sim.step();
        if (sim.state().angular_velocity.y() < 0.0) body_rate_flipped = true;
        if (sim.state().rotation().col(1).dot(initial_axis_world) < -0.9) axis_flipped = true;
    }
    CHECK(body_rate_flipped);
    CHECK(axis_flipped);
}

TEST_CASE("accumulator gives the same state regardless of how real time is sliced") {
    BodyProperties body;
    body.mass = 80.0;
    body.inertia = Vec3(4.0, 6.0, 9.0).asDiagonal();
    State initial;
    initial.linear_velocity = Vec3(2.0, 0.5, 3.0);
    initial.angular_velocity = Vec3(0.2, 1.5, -0.4);

    Simulation coarse(body, initial);
    Simulation fine(body, initial);
    coarse.add_module(std::make_unique<sail::GravityModule>(body.mass));
    fine.add_module(std::make_unique<sail::GravityModule>(body.mass));

    int coarse_steps = 0;
    for (int i = 0; i < 100; ++i) coarse_steps += coarse.advance(0.01);
    int fine_steps = 0;
    for (int i = 0; i < 1000; ++i) fine_steps += fine.advance(0.001);

    CHECK(coarse_steps == 200);
    CHECK(fine_steps == 200);
    CHECK(coarse.step_count() == fine.step_count());
    CHECK(coarse.alpha() == fine.alpha());
    CHECK((coarse.state().position - fine.state().position).norm() < 1e-12);
    CHECK(coarse.state().orientation.angularDistance(fine.state().orientation) < 1e-12);
    CHECK((coarse.state().linear_velocity - fine.state().linear_velocity).norm() < 1e-12);
    CHECK((coarse.state().angular_velocity - fine.state().angular_velocity).norm() < 1e-12);
}

TEST_CASE("a large frame hitch runs at most 20 substeps and drops the rest") {
    BodyProperties body;
    Simulation sim(body, State{});
    sim.add_module(std::make_unique<sail::GravityModule>(body.mass));

    CHECK(sim.advance(1.0) == Simulation::kMaxSubsteps);
    CHECK(sim.step_count() == 20);
    CHECK(sim.time() == doctest::Approx(0.1));
    CHECK(sim.alpha() == 0.0);

    CHECK(sim.advance(0.0025) == 0);
    CHECK(sim.alpha() == doctest::Approx(0.5));
    CHECK(sim.advance(0.0025) == 1);
    CHECK(sim.step_count() == 21);
    CHECK(sim.alpha() == doctest::Approx(0.0));
}

TEST_CASE("advance calls the before-step hook once ahead of each fixed step") {
    BodyProperties body;
    Simulation sim(body, State{});
    sim.add_module(std::make_unique<sail::GravityModule>(body.mass));

    std::vector<std::uint64_t> seen;
    const auto hook = [&] { seen.push_back(sim.step_count()); };
    CHECK(sim.advance(Simulation::kFixedDt * 3.5, hook) == 3);
    CHECK(sim.advance(Simulation::kFixedDt * 0.25, hook) == 0);
    CHECK(sim.advance(1.0, hook) == Simulation::kMaxSubsteps);
    REQUIRE(seen.size() == 3 + Simulation::kMaxSubsteps);
    for (std::size_t i = 0; i < seen.size(); ++i) CHECK(seen[i] == i);
}

TEST_CASE("previous and current states bracket the latest step") {
    BodyProperties body;
    State initial;
    initial.position = Vec3(0.0, 0.0, 10.0);
    Simulation sim(body, initial);
    sim.add_module(std::make_unique<sail::GravityModule>(body.mass));

    sim.advance(Simulation::kFixedDt * 3.5);
    CHECK(sim.step_count() == 3);
    CHECK(sim.alpha() >= 0.0);
    CHECK(sim.alpha() < 1.0);
    CHECK(sim.previous_state().position.z() > sim.state().position.z());
}

TEST_CASE("heel-dependent added mass stays finite where the scale table reaches zero") {
    BodyProperties body;
    body.mass = 1000.0;
    body.added_mass.diagonal() << 50.0, 300.0, 5000.0, 400.0, 6000.0, 400.0;
    // Roll's scale is 0 at 90 deg and the spline dips to about -0.27 at 104 deg.
    body.heel_scale.assign(5, sail::Vec6::Ones());
    body.heel_scale[1][3] = 4.0;
    body.heel_scale[2][3] = 0.0;
    body.heel_scale[3][3] = 0.2;
    State initial;
    initial.linear_velocity = Vec3(3.0, 0.3, 0.0);
    initial.angular_velocity = Vec3(0.4, 0.0, 0.0);
    for (const double heel : {0.5 * std::numbers::pi, 0.5775 * std::numbers::pi}) {
        const sail::Mat3 r = Eigen::AngleAxisd(heel, Vec3::UnitX()).toRotationMatrix();
        CHECK(body.generalised_mass(r).allFinite());
        sail::Vec6 nu;
        nu << initial.linear_velocity, initial.angular_velocity;
        CHECK(sail::heel_force(body, r, nu).allFinite());
    }
    initial.orientation = sail::Quat(Eigen::AngleAxisd(0.4 * std::numbers::pi, Vec3::UnitX()));
    Simulation sim(body, initial);
    run_seconds(sim, 2.0);
    const State& s = sim.state();
    CHECK(s.linear_velocity.allFinite());
    CHECK(s.angular_velocity.allFinite());
    CHECK(s.orientation.coeffs().allFinite());
}

namespace {

sail::Vec6 stacked(const State& s) {
    sail::Vec6 nu;
    nu << s.linear_velocity, s.angular_velocity;
    return nu;
}

State tumbling_state() {
    State s;
    s.position = Vec3(1.0, -2.0, 0.3);
    s.orientation = sail::Quat(Eigen::AngleAxisd(0.4, Vec3::UnitZ()) *
                               Eigen::AngleAxisd(0.35, Vec3::UnitX()) *
                               Eigen::AngleAxisd(-0.05, Vec3::UnitY()));
    s.linear_velocity = Vec3(3.2, 0.4, -0.25);
    s.angular_velocity = Vec3(0.3, -0.2, 0.15);
    return s;
}

Wrench test_wrench() {
    Wrench w;
    w.force = Vec3(-400.0, 1500.0, -900.0);
    w.moment = Vec3(2500.0, -1800.0, 600.0);
    return w;
}

}  // namespace

TEST_CASE("rigid_body: a uniform constant current is the Galilean shift of the body velocity") {
    for (const double fraction : {0.0, 0.5}) {
        for (const bool heeled : {false, true}) {
            CAPTURE(fraction);
            CAPTURE(heeled);
            BodyProperties body = heeling_body();
            if (!heeled) body.heel_scale.clear();
            body.pitch_munk_correction = fraction;
            const Vec3 c(0.6, -0.9, 0.2);
            const double dt = Simulation::kFixedDt;

            State moving = tumbling_state();
            moving.linear_velocity += moving.rotation().transpose() * c;
            sail::WaterFlow flow;
            flow.velocity = c;
            State shifted = tumbling_state();
            const sail::Vec6 before = stacked(shifted);

            sail::integrate_step(body, test_wrench(), dt, moving, flow);
            sail::integrate_step(body, test_wrench(), dt, shifted);

            sail::Vec6 relative = stacked(moving);
            relative.head<3>() -= moving.rotation().transpose() * c;
            const sail::Vec6 relative_rate = (relative - before) / dt;
            const sail::Vec6 shifted_rate = (stacked(shifted) - before) / dt;
            CHECK(shifted_rate.norm() > 0.1);
            CHECK((relative_rate - shifted_rate).cwiseAbs().maxCoeff() <= 1e-9);
            CHECK(moving.orientation.coeffs().isApprox(shifted.orientation.coeffs(), 1e-14));
            CHECK((moving.position - shifted.position - dt * c).norm() <= 1e-12);
        }
    }
}

TEST_CASE("rigid_body: in a current, C_rb acts on the absolute and C_A on the relative velocity") {
    BodyProperties body = heeling_body();
    body.heel_scale.clear();
    const State s = tumbling_state();
    const sail::Mat3 r = s.rotation();
    sail::WaterFlow flow;
    flow.velocity = Vec3(0.6, -0.9, 0.2);
    flow.acceleration = Vec3(0.8, 0.3, -1.1);

    // Fossen (2011) ch. 10: M_rb nu' + C_rb(nu) nu + M_A nu_r' + C_A(nu_r) nu_r = tau, with the
    // body-frame current rate nu_c' = (R^T a - omega x R^T V, 0).
    const sail::Vec6 nu = stacked(s);
    const Vec3 v = s.linear_velocity;
    const Vec3 w = s.angular_velocity;
    const Vec3 vc = r.transpose() * flow.velocity;
    sail::Vec6 nu_r = nu;
    nu_r.head<3>() -= vc;
    sail::Vec6 nu_c_rate = sail::Vec6::Zero();
    nu_c_rate.head<3>() = r.transpose() * flow.acceleration - w.cross(vc);
    sail::Vec6 c_rb;
    c_rb << body.mass * w.cross(v), w.cross(body.inertia * w);
    const Wrench wrench = test_wrench();
    sail::Vec6 tau;
    tau << wrench.force, wrench.moment;
    const sail::Vec6 rhs = tau - c_rb - sail::gyroscopic(body.added_mass, nu_r) +
                           body.added_mass * nu_c_rate;
    const sail::Vec6 expected = body.generalised_mass().ldlt().solve(rhs);

    State stepped = s;
    const double dt = 1e-6;
    sail::integrate_step(body, wrench, dt, stepped, flow);
    const sail::Vec6 rate = (stacked(stepped) - nu) / dt;
    CHECK((rate - expected).norm() <= 1e-5 * expected.norm());

    const sail::Vec6 inertial = sail::inertial_force(body, r, nu, flow);
    const sail::Vec6 direct = rhs - tau;
    CHECK((inertial - direct).norm() <= 1e-9 * direct.norm());
}

TEST_CASE("rigid_body: the pitch Munk moment scales by one less the configured correction") {
    for (const bool heeled : {false, true}) {
        CAPTURE(heeled);
        BodyProperties body = heeling_body();
        if (!heeled) body.heel_scale.clear();
        const double heel = heeled ? 0.4 : 0.0;
        const sail::Mat3 r = sail::Quat(Eigen::AngleAxisd(heel, Vec3::UnitX())).toRotationMatrix();
        // u forward and w along the heel frame's z axis, which is vertical here.
        const double u = 3.6;
        const double w = 0.2;
        const Vec3 axis(0.0, std::cos(heel), -std::sin(heel));
        sail::Vec6 nu = sail::Vec6::Zero();
        nu.head<3>() = r.transpose() * Vec3(u, 0.0, w);
        const sail::Mat6 added = body.generalised_mass(r) - body.rigid_mass();
        const sail::Vec6 heel_frame_added = [&] {
            sail::Mat6 t = sail::Mat6::Zero();
            t.topLeftCorner<3, 3>() = r;
            t.bottomRightCorner<3, 3>() = r;
            return sail::Vec6((t * added * t.transpose()).diagonal());
        }();
        const double ideal = (heel_frame_added(2) - heel_frame_added(0)) * u * w;

        const auto pitch_moment = [&](double fraction) {
            body.pitch_munk_correction = fraction;
            return -axis.dot(sail::gyroscopic(body, r, nu).tail<3>());
        };
        CHECK(pitch_moment(0.0) == doctest::Approx(ideal).epsilon(1e-12));
        CHECK(pitch_moment(0.0) > 0.0);
        for (const double fraction : {0.25, 0.5, 0.9}) {
            CAPTURE(fraction);
            CHECK(pitch_moment(fraction) == doctest::Approx((1.0 - fraction) * ideal).epsilon(1e-12));
        }

        body.pitch_munk_correction = 0.5;
        sail::Vec6 any;
        any << 2.5, -0.4, 0.6, 0.3, -0.5, 0.2;
        CHECK(std::abs(any.dot(sail::gyroscopic(body, r, any))) <= 1e-9);
    }
}

TEST_CASE("rigid_body: torque-free motion with the pitch Munk correction conserves energy") {
    for (const bool heeled : {false, true}) {
        CAPTURE(heeled);
        BodyProperties body = heeling_body();
        if (!heeled) body.heel_scale.clear();
        body.pitch_munk_correction = 0.5;
        Simulation sim(body, tumbling_state());
        const auto energy = [&] {
            const State& s = sim.state();
            const sail::Vec6 nu = stacked(s);
            return 0.5 * nu.dot(body.generalised_mass(s.rotation()) * nu);
        };
        const double e0 = energy();
        double worst = 0.0;
        const int steps = static_cast<int>(std::llround(20.0 / Simulation::kFixedDt));
        for (int i = 0; i < steps; ++i) {
            sim.step();
            worst = std::max(worst, std::abs(energy() / e0 - 1.0));
        }
        MESSAGE("energy drift over 20 s: " << worst);
        CHECK(worst < 5e-3);
    }
}
