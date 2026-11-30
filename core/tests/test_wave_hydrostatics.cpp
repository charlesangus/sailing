#include <doctest/doctest.h>

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <numbers>
#include <vector>

#include "sail/boat_data.hpp"
#include "sail/boat_sim.hpp"
#include "sail/foil.hpp"
#include "sail/ocean/heightfield.hpp"

namespace {

using sail::BoatSim;
using sail::State;
using sail::Vec3;
using namespace sail::ocean;

const std::filesystem::path kDataDir(SAIL_TEST_DATA_DIR);
const std::filesystem::path kBoatDir = kDataDir / "boats" / "j80";

constexpr int kP = kPhysicsBlock;
constexpr double kPatch0 = 512.0;
constexpr double kPatch1 = 128.0;

BoatSim& j80() {
    static const std::unique_ptr<BoatSim> boat = [] {
        auto section = std::make_shared<const sail::FoilSection>(
            sail::FoilSection::load(kDataDir / "foils" / "naca0012.csv"));
        return BoatSim::load(kBoatDir, section);
    }();
    return *boat;
}

std::vector<float> empty_block() { return std::vector<float>(2 * kP * kP, 0.0f); }

// A single swell on cascade 0 along +x: cell (cells, 0) has wavelength kPatch0 / cells.
std::shared_ptr<OceanHeightfield> swell(int cells, double amplitude) {
    std::vector<float> block = empty_block();
    const std::size_t i = 2 * (static_cast<std::size_t>(kP / 2) * kP + (cells + kP / 2));
    block[i] = static_cast<float>(0.5 * amplitude);
    HeightfieldParams params;
    params.choppiness = 0.0;
    return std::make_shared<OceanHeightfield>(
        std::array<std::vector<float>, kPhysicsCascades>{block, empty_block()},
        std::array<double, kPhysicsCascades>{kPatch0, kPatch1}, params);
}

// A regular wave of amplitude `amplitude` and wavelength `wavelength` travelling toward -x, from
// ahead of a boat heading +x. Its patch holds two wavelengths.
std::shared_ptr<OceanHeightfield> head_sea(double wavelength, double amplitude) {
    constexpr int kCells = 2;
    std::vector<float> block = empty_block();
    const std::size_t i = 2 * (static_cast<std::size_t>(kP / 2) * kP + (kP / 2 - kCells));
    block[i] = static_cast<float>(0.5 * amplitude);
    HeightfieldParams params;
    params.choppiness = 0.0;
    return std::make_shared<OceanHeightfield>(
        std::array<std::vector<float>, kPhysicsCascades>{block, empty_block()},
        std::array<double, kPhysicsCascades>{kCells * wavelength, kPatch1}, params);
}

// Holds the CG's world x on x0 + speed t with a stiff spring and damper, as a towing carriage
// holds a model free in heave and pitch, and records the force it applies.
class SurgeRestraint final : public sail::ForceModule {
public:
    SurgeRestraint(double x0, double speed, double stiffness, double damping)
        : x0_(x0), speed_(speed), stiffness_(stiffness), damping_(damping) {}

    void accumulate(const State& state, double t, sail::Wrench& wrench) override {
        const double error = state.position.x() - (x0_ + speed_ * t);
        const double rate = state.world_linear_velocity().x() - speed_;
        force_ = -stiffness_ * error - damping_ * rate;
        wrench.force += state.rotation().transpose() * sail::Vec3(force_, 0.0, 0.0);
    }
    // N, world x, at the latest accumulate().
    double force() const { return force_; }

private:
    double x0_;
    double speed_;
    double stiffness_;
    double damping_;
    double force_ = 0.0;
};

// Mean tow force, N, over `periods` encounter periods after `settle` seconds of a run at `speed`
// heading +x through `ocean` (null for flat water).
double mean_tow_force(BoatSim& boat, double speed, const std::shared_ptr<OceanHeightfield>& ocean,
                      double encounter_period, int periods, double settle) {
    boat.reset();
    boat.set_aero(false);
    sail::TowRequest request;
    request.speed = speed;
    const State initial = sail::solve_tow(boat, request).state;
    boat.set_ocean(ocean);
    sail::Simulation& sim = boat.start(initial);
    // About 1 Hz in surge, well above the encounter frequencies, critically damped.
    const double mass = boat.body().mass;
    const double omega_n = 2.0 * std::numbers::pi;
    SurgeRestraint restraint(initial.position.x(), speed, mass * omega_n * omega_n,
                             2.0 * mass * omega_n);
    sim.add_module(restraint);

    const double window = periods * encounter_period;
    double sum = 0.0;
    int count = 0;
    while (sim.time() < settle + window) {
        const bool counted = sim.time() >= settle;
        boat.step();
        if (counted) {
            sum += restraint.force();
            ++count;
        }
    }
    boat.set_ocean(nullptr);
    boat.reset();
    return sum / count;
}

State rest_pose(BoatSim& boat) {
    boat.reset();
    boat.set_aero(false);
    return boat.equilibrium().pose;
}

}  // namespace

TEST_CASE("wave_hydro: a zero-Hs ocean gives the flat-water run exactly") {
    BoatSim& boat = j80();
    State initial = rest_pose(boat);
    initial.position.z() += 0.05;
    initial.linear_velocity = sail::Vec3(1.0, 0.0, 0.0);

    boat.set_ocean(nullptr);
    boat.start(initial);
    for (int i = 0; i < 600; ++i) boat.step();
    const State flat = boat.simulation().state();

    boat.set_ocean(swell(4, 0.0));
    boat.start(initial);
    for (int i = 0; i < 600; ++i) boat.step();
    const State calm = boat.simulation().state();
    boat.set_ocean(nullptr);

    CHECK((calm.position - flat.position).norm() <= 1e-9);
    CHECK(calm.orientation.coeffs().isApprox(flat.orientation.coeffs(), 1e-9));
    CHECK((calm.linear_velocity - flat.linear_velocity).norm() <= 1e-9);
    CHECK((calm.angular_velocity - flat.angular_velocity).norm() <= 1e-9);
}

TEST_CASE("wave_hydro: heave follows a long swell with near-zero phase lag") {
    BoatSim& boat = j80();
    const State initial = rest_pose(boat);
    const double z_rest = initial.position.z();

    const double amplitude = 0.3;
    const auto ocean = swell(4, amplitude);
    const double omega = std::sqrt(sail::kGravity * 2.0 * std::numbers::pi * 4 / kPatch0);
    boat.set_ocean(ocean);
    boat.start(initial);

    constexpr double kSettle = 25.0;
    constexpr double kWindow = 2.0 * 2.0 * std::numbers::pi / 0.693;
    double c_boat = 0.0, s_boat = 0.0, c_wave = 0.0, s_wave = 0.0;
    const int total = static_cast<int>((kSettle + kWindow) * 200.0);
    for (int i = 0; i < total; ++i) {
        boat.step();
        const double t = boat.simulation().time();
        if (t < kSettle) continue;
        const State& s = boat.simulation().state();
        const double heave = s.position.z() - z_rest;
        const double wave = ocean->height(s.position.x(), s.position.y(), t);
        c_boat += heave * std::cos(omega * t);
        s_boat += heave * std::sin(omega * t);
        c_wave += wave * std::cos(omega * t);
        s_wave += wave * std::sin(omega * t);
    }
    boat.set_ocean(nullptr);

    const double ratio = std::hypot(c_boat, s_boat) / std::hypot(c_wave, s_wave);
    const double lag = std::atan2(s_boat, c_boat) - std::atan2(s_wave, c_wave);
    CHECK(std::hypot(c_wave, s_wave) > 0.0);
    CHECK(ratio == doctest::Approx(1.0).epsilon(0.15));
    CHECK(std::abs(std::remainder(lag, 2.0 * std::numbers::pi)) < 15.0 * std::numbers::pi / 180.0);
}

TEST_CASE("wave_hydro: a sea set on a running Simulation evolves with it") {
    BoatSim& boat = j80();
    const State initial = rest_pose(boat);
    boat.set_ocean(nullptr);
    boat.start(initial);
    for (int i = 0; i < 200; ++i) boat.step();

    const auto ocean = swell(4, 0.3);
    boat.set_ocean(ocean);
    for (int i = 0; i < 200; ++i) boat.step();
    const double t = boat.simulation().time();
    boat.set_ocean(nullptr);

    CHECK(t == doctest::Approx(2.0));
    CHECK(ocean->bracket_start() <= t);
    CHECK(ocean->bracket_end() >= t - sail::Simulation::kFixedDt);
    CHECK(ocean->bracket_start() > 1.0);
}

TEST_CASE("wave_hydro: wave pressure decays with depth and vanishes on the surface") {
    const double amplitude = 0.5;
    const double wavelength = 32.0;
    const auto ocean = head_sea(wavelength, amplitude);
    const double k = 2.0 * std::numbers::pi / wavelength;
    CHECK(ocean->decay_wavenumber(0) == doctest::Approx(k).epsilon(1e-9));
    for (int i = 0; i < 16; ++i) {
        const double x = 2.0 * i + 0.3;
        const double t = 0.01 * i;
        const double eta = ocean->height(x, 0.0, t);
        double head = 1.0;
        CHECK(ocean->height_and_pressure(Vec3(x, 0.0, eta), t, head, nullptr) == eta);
        CHECK(head == 0.0);
        for (const double z : {-0.2, -1.5, -4.0}) {
            const WaveSample s = ocean->sample(x, 0.0, t, z);
            const double expected = eta * std::exp(k * std::min(z - eta, 0.0));
            CHECK(s.dynamic_head == doctest::Approx(expected).epsilon(1e-5));
            Vec3 velocity;
            ocean->height_and_pressure(Vec3(x, 0.0, z), t, head, &velocity);
            CHECK(head == s.dynamic_head - z);
            CHECK(velocity == s.velocity);
        }
    }
}

TEST_CASE("wave_hydro: a zero-Hs ocean loads the hull with the hydrostatic head exactly") {
    struct Level final : sail::WaterSurface {
        double height(double, double, double) const override { return 0.0; }
    };
    BoatSim& boat = j80();
    State pose = rest_pose(boat);
    pose.position.z() += 0.03;
    const auto& hydro = boat.hydrostatics();
    sail::HydrostaticScratch calm_scratch;
    sail::HydrostaticScratch level_scratch;
    calm_scratch.sample_velocities = true;
    const auto calm =
        sail::compute_hydrostatics(hydro.mesh(), pose, *swell(4, 0.0), 1.0, hydro.params(),
                                   calm_scratch);
    const auto level =
        sail::compute_hydrostatics(hydro.mesh(), pose, Level(), 1.0, hydro.params(), level_scratch);
    CHECK(calm_scratch.pressure_heads == calm_scratch.depths);
    CHECK(calm.force_world == level.force_world);
    CHECK(calm.moment_world == level.moment_world);
    CHECK(calm.volume == level.volume);
}

// Mean added resistance in regular head waves at 5 kn, as the coefficient
// sigma_aw = R_aw / (rho g zeta_a^2 B^2 / L) of Gerritsma and Beukelman. Model tests on Delft
// Systematic Yacht Hull Series forms at Froude numbers near 0.3 put its peak at a few to about 8
// near lambda / L of 1 to 1.5, falling below about 1 by lambda / L of 3. The band asserted is
// wider than that: the coefficients are recalled from the literature, not read from a table.
TEST_CASE("wave_hydro_slow: added resistance in regular head waves sits in the small-yacht range") {
    BoatSim& boat = j80();
    const sail::BoatData data = sail::load_boat_data(kBoatDir);
    const double lwl = data.hull.lwl;
    const double bwl = data.hull.bwl;
    const double rho_g = boat.hydrostatics().params().density * boat.gravity().gravity();
    const double speed = 5.0 * 1852.0 / 3600.0;
    constexpr double kSettle = 15.0;
    constexpr int kPeriods = 12;

    const double calm = mean_tow_force(boat, speed, nullptr, 1.0, kPeriods, kSettle);
    std::printf("added resistance at %.2f m/s, Fn %.3f, LWL %.2f m, BWL %.2f m, calm tow %.1f N\n",
                speed, speed / std::sqrt(sail::kGravity * lwl), lwl, bwl, calm);
    struct Point {
        double ratio;
        double low;
        double high;
    };
    for (const Point& p : {Point{1.0, 0.5, 12.0}, Point{1.5, 0.5, 12.0}, Point{2.0, 0.0, 10.0},
                           Point{3.0, -0.5, 5.0}, Point{4.0, -0.5, 4.0}}) {
        const double wavelength = p.ratio * lwl;
        const double amplitude = wavelength / 100.0;
        const double k = 2.0 * std::numbers::pi / wavelength;
        const double encounter = std::sqrt(sail::kGravity * k) + k * speed;
        const double towed = mean_tow_force(boat, speed, head_sea(wavelength, amplitude),
                                            2.0 * std::numbers::pi / encounter, kPeriods, kSettle);
        const double sigma = (towed - calm) / (rho_g * amplitude * amplitude * bwl * bwl / lwl);
        std::printf("  lambda/L %.1f  zeta_a %.3f m  R_aw %.1f N  sigma_aw %.2f\n", p.ratio,
                    amplitude, towed - calm, sigma);
        CHECK(sigma >= p.low);
        CHECK(sigma <= p.high);
    }
}
