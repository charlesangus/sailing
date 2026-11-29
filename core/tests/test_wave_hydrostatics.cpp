#include <doctest/doctest.h>

#include <cmath>
#include <complex>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <numbers>
#include <vector>

#include "sail/boat_sim.hpp"
#include "sail/foil.hpp"
#include "sail/ocean/heightfield.hpp"

namespace {

using sail::BoatSim;
using sail::State;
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
