#include <doctest/doctest.h>

#include <array>
#include <filesystem>
#include <memory>
#include <vector>

#include "sail/boat_sim.hpp"
#include "sail/foil.hpp"
#include "sail/ocean/heightfield.hpp"

namespace {

using sail::BoatSim;
using sail::State;
using sail::Vec3;
using sail::Wrench;
using namespace sail::ocean;

const std::filesystem::path kDataDir(SAIL_TEST_DATA_DIR);
const std::filesystem::path kBoatDir = kDataDir / "boats" / "j80";

class UniformCurrent final : public sail::WaterCurrent {
public:
    explicit UniformCurrent(const Vec3& v) : v_(v) {}
    Vec3 velocity(const Vec3&, double) const override { return v_; }

private:
    Vec3 v_;
};

std::unique_ptr<BoatSim> make_boat() {
    auto section = std::make_shared<const sail::FoilSection>(
        sail::FoilSection::load(kDataDir / "foils" / "naca0012.csv"));
    return BoatSim::load(kBoatDir, section);
}

std::shared_ptr<OceanHeightfield> zero_ocean() {
    const std::size_t n = static_cast<std::size_t>(2 * kPhysicsBlock * kPhysicsBlock);
    HeightfieldParams params;
    return std::make_shared<OceanHeightfield>(
        std::array<std::vector<float>, kPhysicsCascades>{std::vector<float>(n, 0.0f),
                                                         std::vector<float>(n, 0.0f)},
        std::array<double, kPhysicsCascades>{512.0, 128.0}, params);
}

struct Forces {
    Wrench hull;
    Wrench keel;
    Wrench rudder;
};

Forces evaluate(BoatSim& boat, const State& state, double t) {
    Forces f;
    boat.hull().accumulate(state, t, f.hull);
    boat.appendages().keel().accumulate(state, t, f.keel);
    boat.appendages().rudder().accumulate(state, t, f.rudder);
    return f;
}

double diff(const Wrench& a, const Wrench& b) {
    return (a.force - b.force).norm() + (a.moment - b.moment).norm();
}

}  // namespace

TEST_CASE("wave_inflow: a uniform current equals the Galilean shift of the boat velocity") {
    auto boat = make_boat();
    boat->reset();
    boat->set_aero(false);
    State state = boat->equilibrium().pose;
    state.orientation = state.orientation * Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Vec3::UnitZ()));
    state.angular_velocity = Vec3(0.05, 0.02, 0.1);
    const Vec3 current(0.4, -0.7, 0.0);
    const Vec3 body_velocity(2.0, 0.3, 0.0);

    State moving = state;
    moving.linear_velocity = body_velocity;
    boat->set_water_current(std::make_shared<UniformCurrent>(current));
    const Forces with_current = evaluate(*boat, moving, 1.0);

    State shifted = state;
    shifted.linear_velocity = body_velocity - state.rotation().transpose() * current;
    boat->set_water_current(nullptr);
    const Forces galilean = evaluate(*boat, shifted, 1.0);

    CHECK(galilean.hull.force.norm() > 1.0);
    CHECK(galilean.keel.force.norm() > 1.0);
    CHECK(galilean.rudder.force.norm() > 1.0);
    CHECK(diff(with_current.hull, galilean.hull) <= 1e-9);
    CHECK(diff(with_current.keel, galilean.keel) <= 1e-9);
    CHECK(diff(with_current.rudder, galilean.rudder) <= 1e-9);
}

TEST_CASE("wave_inflow: a zero-Hs ocean leaves hull and foil forces and the run unchanged") {
    auto boat = make_boat();
    boat->reset();
    boat->set_aero(false);
    State initial = boat->equilibrium().pose;
    initial.position.z() += 0.05;
    initial.linear_velocity = Vec3(2.0, 0.2, 0.0);

    boat->set_ocean(nullptr);
    const Forces flat_forces = evaluate(*boat, initial, 0.5);
    boat->start(initial);
    for (int i = 0; i < 1000; ++i) boat->step();
    const State flat = boat->simulation().state();

    boat->set_ocean(zero_ocean());
    const Forces calm_forces = evaluate(*boat, initial, 0.5);
    boat->start(initial);
    for (int i = 0; i < 1000; ++i) boat->step();
    const State calm = boat->simulation().state();
    boat->set_ocean(nullptr);

    CHECK(diff(calm_forces.hull, flat_forces.hull) <= 1e-9);
    CHECK(diff(calm_forces.keel, flat_forces.keel) <= 1e-9);
    CHECK(diff(calm_forces.rudder, flat_forces.rudder) <= 1e-9);
    CHECK((calm.position - flat.position).norm() <= 1e-9);
    CHECK(calm.orientation.coeffs().isApprox(flat.orientation.coeffs(), 1e-9));
    CHECK((calm.linear_velocity - flat.linear_velocity).norm() <= 1e-9);
    CHECK((calm.angular_velocity - flat.angular_velocity).norm() <= 1e-9);
}
