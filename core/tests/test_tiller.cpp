#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <memory>
#include <numbers>
#include <stdexcept>

#include "sail/appendages.hpp"
#include "sail/foil.hpp"
#include "sail/tiller.hpp"

namespace {

using namespace sail;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kDt = 1.0 / 200.0;

TillerParams arm() {
    TillerParams p;
    p.length = 1.2;
    p.stiffness = 2000.0;
    p.damping = 200.0;
    return p;
}

void settle(Tiller& tiller, double moment, double seconds) {
    for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) tiller.step(kDt, moment);
}

}  // namespace

TEST_CASE("tiller: a constant hinge moment settles the tiller moment / (k L^2) off the command") {
    const TillerParams p = arm();
    Tiller tiller(p, 35.0 * kDeg);
    tiller.set_command(0.1);
    const double moment = 30.0;
    settle(tiller, moment, 3.0);
    CHECK(tiller.angle() - 0.1 == doctest::Approx(moment / (p.stiffness * p.length * p.length)));
    CHECK(tiller.load_N() == doctest::Approx(moment / p.length));
}

TEST_CASE("tiller: the offset follows the sign of the moment") {
    const TillerParams p = arm();
    Tiller tiller(p, 35.0 * kDeg);
    settle(tiller, -30.0, 3.0);
    CHECK(tiller.angle() == doctest::Approx(-30.0 / (p.stiffness * p.length * p.length)));
}

TEST_CASE("tiller: zero load leaves no offset") {
    Tiller tiller(arm(), 35.0 * kDeg);
    tiller.set_command(0.2);
    settle(tiller, 0.0, 3.0);
    CHECK(tiller.angle() == doctest::Approx(0.2));
    CHECK(tiller.load_N() == 0.0);
}

TEST_CASE("tiller: a damped arm lags the command") {
    Tiller tiller(arm(), 35.0 * kDeg);
    tiller.set_command(0.3);
    tiller.step(kDt, 0.0);
    CHECK(tiller.angle() > 0.0);
    CHECK(tiller.angle() < 0.05);
}

TEST_CASE("tiller: the angle stays inside the rudder stop") {
    Tiller tiller(arm(), 35.0 * kDeg);
    tiller.set_command(10.0);
    settle(tiller, 1.0e6, 3.0);
    CHECK(tiller.angle() == doctest::Approx(35.0 * kDeg));
}

TEST_CASE("tiller: invalid parameters throw") {
    TillerParams p = arm();
    p.length = 0.0;
    CHECK_THROWS_AS(Tiller(p, 0.6), std::invalid_argument);
    p = arm();
    p.stiffness = -1.0;
    CHECK_THROWS_AS(Tiller(p, 0.6), std::invalid_argument);
    p = arm();
    p.damping = -1.0;
    CHECK_THROWS_AS(Tiller(p, 0.6), std::invalid_argument);
    CHECK_THROWS_AS(Tiller(arm(), 0.0), std::invalid_argument);
}

TEST_CASE("tiller: the J/80 data loads a tiller") {
    const RudderParams p = load_rudder_params(std::filesystem::path(SAIL_TEST_DATA_DIR) / "boats" / "j80");
    CHECK(p.tiller.length > 0.0);
    CHECK(p.tiller.stiffness > 0.0);
    CHECK(p.tiller.damping >= 0.0);
}
