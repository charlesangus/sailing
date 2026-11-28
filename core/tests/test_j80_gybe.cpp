#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <memory>
#include <numbers>
#include <string>

#include "sail/boat_sim.hpp"
#include "sail/foil.hpp"
#include "sail/harness/gybe.hpp"
#include "sail/harness/tack.hpp"

namespace {

const std::filesystem::path kDataDir = std::filesystem::path(SAIL_TEST_DATA_DIR);
const std::filesystem::path kBoatDir = kDataDir / "boats" / "j80";

constexpr double kKnot = 0.514444;
constexpr double kDeg = std::numbers::pi / 180.0;

#ifdef NDEBUG
constexpr bool kSlowUnavailable = false;
#else
constexpr bool kSlowUnavailable = true;
#endif

sail::harness::GybeResult gybe(sail::harness::GybeMode mode, double rate_deg) {
    static const auto section = std::make_shared<const sail::FoilSection>(
        sail::FoilSection::load(kDataDir / "foils" / "naca0012.csv"));
    sail::BoatSim boat(kBoatDir, section);
    const sail::harness::PolarBeat point =
        sail::harness::polar_fixed(kBoatDir / "sim_polar.csv", 16.0 * kKnot, 150.0 * kDeg);
    sail::harness::GybeRequest request;
    request.tws = 16.0 * kKnot;
    request.twa = point.twa;
    request.trim = point.trim;
    request.mode = mode;
    request.turn_rate = rate_deg * kDeg;
    return sail::harness::run_gybe(boat, request);
}

void report(const std::string& name, const sail::harness::GybeMetrics& m) {
    MESSAGE(name << ": duration " << m.duration << " s, overshoot " << m.heading_overshoot / kDeg
                 << " deg, boom centre rate " << m.boom_centre_rate / kDeg << " deg/s, peak "
                 << m.boom_peak_rate / kDeg << " deg/s, across " << m.boom_time_across
                 << " s, peak hull moment " << m.boom_peak_hull_moment << " N m, heel excursion "
                 << m.heel_excursion / kDeg << " deg, speed " << m.min_speed / m.entry_bsp
                 << " to " << m.max_speed / m.entry_bsp << " of entry");
}

}  // namespace

// TWS 16, broad reach to broad reach at TWA 150 with the CLI's default helms. The gybe bands of
// docs/calibration/tack-targets.md are all assumption, so only the crash's integrity and the
// ordering of the two modes are checked.
TEST_CASE("j80_gybe: TWS 16 crash gybe stays finite and a controlled one is gentler" *
          doctest::skip(kSlowUnavailable)) {
    const sail::harness::GybeResult crash = gybe(sail::harness::GybeMode::crash, 14.0);
    const sail::harness::GybeResult controlled = gybe(sail::harness::GybeMode::controlled, 10.0);
    for (const sail::harness::GybeResult* r : {&crash, &controlled}) {
        REQUIRE(r->entry.settled);
        REQUIRE(r->finite);
    }
    report("crash", crash.metrics);
    report("controlled", controlled.metrics);

    const sail::harness::GybeMetrics& c = crash.metrics;
    CHECK(std::isfinite(c.boom_time_across));
    CHECK(c.boom_start_swing * c.boom_end_swing < 0.0);
    CHECK(std::abs(c.heel_min) < 60.0 * kDeg);
    CHECK(std::abs(c.heel_max) < 60.0 * kDeg);
    CHECK(c.min_speed > 0.3 * c.entry_bsp);

    const sail::harness::GybeMetrics& k = controlled.metrics;
    CHECK(std::isfinite(k.duration));
    CHECK(k.boom_start_swing * k.boom_end_swing < 0.0);
    CHECK(k.heel_excursion < c.heel_excursion);
    CHECK(k.boom_peak_rate < c.boom_peak_rate);
}
