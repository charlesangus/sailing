#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <numbers>
#include <optional>
#include <vector>

#include "sail/boat_sim.hpp"
#include "sail/foil.hpp"
#include "sail/gravity.hpp"
#include "sail/harness/autopilot.hpp"
#include "sail/ocean/heightfield.hpp"
#include "sail/ocean/spectrum.hpp"
#include "sail/wave_loads.hpp"

namespace {

using sail::BoatSim;
using sail::State;
using sail::Vec3;
using sail::Wrench;
using namespace sail::ocean;

const std::filesystem::path kDataDir(SAIL_TEST_DATA_DIR);
const std::filesystem::path kBoatDir = kDataDir / "boats" / "j80";
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kKnot = 1852.0 / 3600.0;

std::unique_ptr<BoatSim> make_boat() {
    static const auto section = std::make_shared<const sail::FoilSection>(
        sail::FoilSection::load(kDataDir / "foils" / "naca0012.csv"));
    return BoatSim::load(kBoatDir, section);
}

std::shared_ptr<OceanHeightfield> zero_ocean() {
    const std::size_t n = static_cast<std::size_t>(2 * kPhysicsBlock * kPhysicsBlock);
    return std::make_shared<OceanHeightfield>(
        std::array<std::vector<float>, kPhysicsCascades>{std::vector<float>(n, 0.0f),
                                                         std::vector<float>(n, 0.0f)},
        std::array<double, kPhysicsCascades>{512.0, 128.0});
}

// Level water at z = 0 flowing uniformly at `velocity`.
class FlowingLevel final : public sail::WaterSurface {
public:
    explicit FlowingLevel(const Vec3& velocity) : velocity_(velocity) {}
    double height(double, double, double) const override { return 0.0; }
    double height_and_velocity(const Vec3&, double, Vec3& velocity) const override {
        velocity = velocity_;
        return 0.0;
    }

private:
    Vec3 velocity_;
};

Wrench wave_wrench(BoatSim& boat, const State& state, double t) {
    Wrench unused;
    boat.hydrostatics().accumulate(state, t, unused);
    Wrench w;
    boat.wave_loads().accumulate(state, t, w);
    return w;
}

double magnitude(const Wrench& w) { return std::max(w.force.norm(), w.moment.norm()); }

double pitch_angle(const sail::Mat3& rot) { return std::asin(std::clamp(-rot(2, 0), -1.0, 1.0)); }

}  // namespace

TEST_CASE("wave_loads: zero for steady heeled sailing with leeway in still flat water") {
    auto boat = make_boat();
    boat->set_aero(false);
    sail::EquilibriumRequest request;
    request.heel = 20.0 * kDeg;
    State state = boat->equilibrium(request).pose;
    state.orientation =
        Eigen::Quaterniond(Eigen::AngleAxisd(0.4, Vec3::UnitZ())) * state.orientation;
    const double leeway = 4.0 * kDeg;
    const Vec3 world_velocity =
        3.0 * Vec3(std::cos(0.4 + leeway), std::sin(0.4 + leeway), 0.0);
    state.linear_velocity = state.rotation().transpose() * world_velocity;

    State turning = state;
    turning.angular_velocity = turning.rotation().transpose() * Vec3(0.0, 0.0, 0.3);

    for (const bool with_ocean : {false, true}) {
        boat->set_ocean(with_ocean ? zero_ocean() : nullptr);
        CAPTURE(with_ocean);
        CHECK(magnitude(wave_wrench(*boat, state, 1.0)) <= 1e-9);
        CHECK(magnitude(wave_wrench(*boat, turning, 1.0)) <= 1e-9);
    }
    boat->set_ocean(nullptr);
}

TEST_CASE("wave_loads: no extra damping of the hull's own heave, roll and pitch in still water") {
    auto boat = make_boat();
    boat->set_ocean(zero_ocean());
    State state = boat->equilibrium().pose;
    state.linear_velocity = state.rotation().transpose() * Vec3(2.0, 0.0, -0.3);
    state.angular_velocity = state.rotation().transpose() * Vec3(0.2, -0.1, 0.05);
    const Wrench w = wave_wrench(*boat, state, 0.5);
    CHECK(magnitude(w) <= 1e-9);
    CHECK(boat->wave_loads().last_result().slamming_triangles == 0);
}

TEST_CASE("wave_loads: rising water drags the hull up and sinking water pulls it down") {
    auto boat = make_boat();
    const State state = boat->equilibrium().pose;
    const sail::WaveLoadParams& p = boat->wave_loads().params();
    const double speed = 0.5;

    boat->hydrostatics().set_water(std::make_shared<FlowingLevel>(Vec3(0.0, 0.0, speed)));
    const Wrench up = wave_wrench(*boat, state, 0.0);
    boat->hydrostatics().set_water(std::make_shared<FlowingLevel>(Vec3(0.0, 0.0, -speed)));
    const Wrench down = wave_wrench(*boat, state, 0.0);
    boat->hydrostatics().set_water(nullptr);

    const Vec3 up_world = state.rotation() * up.force;
    const Vec3 down_world = state.rotation() * down.force;
    // The wetted canoe body's sum of A n_z^2 is about 9.3 m^2, and of A |n_z|^3 about 8.8 m^2.
    const double expected = p.linear * speed * 9.3 + p.quadratic * speed * speed * 8.8;
    MESSAGE("vertical pressure drag in a 0.5 m/s rising flow " << up_world.z() << " N, expected about "
                                                              << expected);
    CHECK(up_world.z() > 0.0);
    CHECK(up_world.z() == doctest::Approx(expected).epsilon(0.1));
    CHECK(down_world.z() == doctest::Approx(-up_world.z()).epsilon(1e-9));
    CHECK(std::abs(up_world.x()) < 0.1 * up_world.z());
    CHECK(std::abs(up_world.y()) < 0.05 * up_world.z());
}

TEST_CASE("wave_loads: a hull dropped from above the water falls freely until it touches") {
    auto boat = make_boat();
    boat->set_aero(false);
    State dropped = boat->equilibrium().pose;
    dropped.position.z() += 3.0;
    sail::Simulation& sim = boat->start(dropped);
    const double drop_time = 0.3;
    const int steps = static_cast<int>(std::lround(drop_time * 200.0));
    for (int i = 0; i < steps; ++i) boat->step();
    const double fall_speed = -sim.state().world_linear_velocity().z();
    // The integrator's heave added mass is constant, so the fall is g M / (M + A) with nothing
    // else braking it.
    const sail::BodyProperties& body = boat->body();
    const double expected_speed =
        sail::kGravity * body.mass / body.generalised_mass()(2, 2) * sim.time();
    MESSAGE("after " << sim.time() << " s of fall: " << fall_speed << " m/s, expected "
                     << expected_speed << " m/s, immersion factor "
                     << boat->damping().immersion_fraction());
    CHECK(boat->hydrostatics().last_result().volume == 0.0);
    CHECK(boat->damping().immersion_fraction() == 0.0);
    CHECK(fall_speed == doctest::Approx(expected_speed).epsilon(0.03));
}

TEST_CASE("wave_loads: damping is at full strength at rest and in calm water") {
    auto boat = make_boat();
    boat->set_aero(false);
    sail::Simulation& sim = boat->start(boat->equilibrium().pose);
    for (int i = 0; i < 200; ++i) boat->step();
    CHECK(boat->damping().immersion_fraction() == 1.0);
    CHECK(sim.state().position.allFinite());
}

TEST_CASE("wave_loads: a hull re-entering flat water fast slams, capped, and settles") {
    auto boat = make_boat();
    boat->set_aero(false);
    const State rest = boat->equilibrium().pose;
    State dropped = rest;
    dropped.position.z() += 0.3;
    dropped.orientation =
        Eigen::Quaterniond(Eigen::AngleAxisd(4.0 * kDeg, Vec3::UnitY())) * dropped.orientation;
    dropped.linear_velocity = dropped.rotation().transpose() * Vec3(0.0, 0.0, -6.0);
    sail::Simulation& sim = boat->start(dropped);
    const double cap = boat->wave_loads().params().slam_max_force;
    REQUIRE(cap > 0.0);

    double max_slam = 0.0;
    double max_uncapped = 0.0;
    bool finite = true;
    for (int i = 0; i < 20 * 200; ++i) {
        boat->step();
        const sail::WaveLoadResult& r = boat->wave_loads().last_result();
        max_slam = std::max(max_slam, r.slam.force.norm());
        max_uncapped = std::max(max_uncapped, r.slam_force_uncapped);
        const State& s = sim.state();
        finite = finite && s.position.allFinite() && s.linear_velocity.allFinite() &&
                 s.angular_velocity.allFinite();
    }
    MESSAGE("slam force peak " << max_slam << " N, uncapped " << max_uncapped << " N, cap " << cap
                               << " N");
    CHECK(finite);
    CHECK(max_uncapped > cap);
    CHECK(max_slam <= cap * (1.0 + 1e-12));
    CHECK(max_slam > 0.5 * cap);
    CHECK(std::abs(sim.state().position.z() - rest.position.z()) < 0.05);
    CHECK(boat->wave_loads().last_result().slamming_triangles == 0);
}

TEST_CASE("wave_loads_slow: ten minutes reaching at Hs 3 m stay finite and bounded") {
    WindSeaParams sea;
    sea.wind_speed_mps = 12.0;
    sea.from_direction_deg = 200.0;
    sea.hs_override_m = 3.0;
    const OceanAmplitudes amplitudes(OceanSpectrum(sea, std::nullopt), 17);
    REQUIRE(amplitudes.significant_height() == doctest::Approx(3.0).epsilon(0.02));
    const auto ocean = std::make_shared<OceanHeightfield>(amplitudes);

    auto boat = make_boat();
    sail::Controls c;
    c.mainsheet = 0.7620;
    c.traveler = 0.0183;
    c.jib_sheet_port = 0.6180;
    c.jib_sheet_starboard = 0.6180;
    c.jib_car = 0.4638;
    boat->set_controls(c);
    boat->set_ocean(ocean);
    State initial = boat->equilibrium().pose;
    initial.linear_velocity = Vec3(3.0, 0.0, 0.0);
    boat->appendages().rudder().reset(0.0);
    sail::Simulation& sim = boat->start(initial);
    const sail::BodyProperties& body = boat->body();
    const auto wind = std::make_shared<const sail::UniformWind>(10.0 * kKnot, 90.0 + 90.0);
    boat->set_wind(wind);
    sail::harness::Autopilot pilot;
    pilot.set_target(90.0 * kDeg);
    const double design_volume = body.mass / boat->hydrostatics().params().density;

    bool finite = true;
    double max_speed = 0.0;
    double max_rate = 0.0;
    double max_energy = 0.0;
    double max_heel = 0.0;
    double max_pitch = 0.0;
    double min_immersion = 1e9;
    double max_immersion = 0.0;
    int dry_steps = 0;
    double max_drag = 0.0;
    double max_slam = 0.0;
    double sum_speed = 0.0;
    constexpr int kSteps = 10 * 60 * 200;
    for (int i = 0; i < kSteps; ++i) {
        {
            const State& m = sim.state();
            c.tiller = pilot.update(sail::Simulation::kFixedDt,
                                    sail::harness::course_true_wind_angle(m, *wind, sim.time()),
                                    (m.rotation() * m.angular_velocity).z());
            boat->appendages().set_controls(c);
        }
        boat->step();
        const State& s = sim.state();
        if (!(s.position.allFinite() && s.linear_velocity.allFinite() &&
              s.angular_velocity.allFinite() && s.orientation.coeffs().allFinite())) {
            finite = false;
            break;
        }
        const sail::Mat3 rot = s.rotation();
        const double energy =
            0.5 * body.mass * s.linear_velocity.squaredNorm() +
            0.5 * s.angular_velocity.dot(body.inertia * s.angular_velocity);
        const double immersion = boat->hydrostatics().last_result().volume / design_volume;
        max_speed = std::max(max_speed, s.linear_velocity.norm());
        max_rate = std::max(max_rate, s.angular_velocity.norm());
        max_energy = std::max(max_energy, energy);
        max_heel = std::max(max_heel, std::abs(sail::heel_angle(rot)));
        max_pitch = std::max(max_pitch, std::abs(pitch_angle(rot)));
        min_immersion = std::min(min_immersion, immersion);
        max_immersion = std::max(max_immersion, immersion);
        if (immersion < 0.1) ++dry_steps;
        const sail::WaveLoadResult& r = boat->wave_loads().last_result();
        max_drag = std::max(max_drag, r.pressure_drag.force.norm());
        max_slam = std::max(max_slam, r.slam.force.norm());
        sum_speed += s.linear_velocity.x();
    }
    MESSAGE("Hs 3 m: max speed " << max_speed << " m/s, mean surge " << sum_speed / kSteps
                                 << " m/s, max rate " << max_rate << " rad/s, max energy "
                                 << max_energy << " J, max heel " << max_heel / kDeg
                                 << " deg, max pitch " << max_pitch / kDeg
                                 << " deg, immersion " << min_immersion << " to "
                                 << max_immersion << ", steps below 0.1 "
                                 << 100.0 * dry_steps / kSteps << " %, max pressure drag " << max_drag << " N, max slam "
                                 << max_slam << " N");
    REQUIRE(finite);
    CHECK(max_speed < 8.0);
    CHECK(max_rate < 2.0);
    CHECK(max_energy < 0.5 * body.mass * 8.0 * 8.0);
    CHECK(max_heel < 55.0 * kDeg);
    CHECK(max_pitch < 35.0 * kDeg);
    CHECK(max_immersion < 3.0);
    CHECK(dry_steps < 0.05 * kSteps);
    CHECK(max_slam <= boat->wave_loads().params().slam_max_force * (1.0 + 1e-12));
    CHECK(max_drag > 0.0);
}
