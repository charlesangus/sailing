#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "sail/boat_sim.hpp"
#include "sail/controls.hpp"
#include "sail/foil.hpp"
#include "sail/harness/autopilot.hpp"
#include "sail/mass_model.hpp"
#include "sail/sails.hpp"
#include "sail/sheets.hpp"
#include "sail/simulation.hpp"
#include "sail/wind.hpp"

namespace {

using sail::Controls;
using sail::MassModel;
using sail::SailSet;
using sail::SheetController;
using sail::State;
using sail::Tack;
using sail::Vec3;
using sail::Wrench;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kKnot = 1852.0 / 3600.0;

const std::filesystem::path kDataDir(SAIL_TEST_DATA_DIR);
const std::filesystem::path kBoatDir = kDataDir / "boats" / "j80";
const std::filesystem::path kSailDir = kDataDir / "sails";

std::shared_ptr<const sail::WindField> wind(double knots, double twa_deg) {
    return std::make_shared<sail::UniformWind>(knots * kKnot, 90.0 + twa_deg);
}

State sailing(double boat_knots) {
    State s;
    s.linear_velocity = Vec3(boat_knots * kKnot, 0.0, 0.0);
    return s;
}

struct Rig {
    explicit Rig(double twa_deg)
        : sails(sail::load_sail_set_params(
                    kBoatDir, kSailDir,
                    MassModel::load(kBoatDir, sail::MassConfiguration::sailing).cg()),
                wind(10.0, twa_deg)),
          sheets(sail::load_sheet_params(kBoatDir), sails, wind(10.0, twa_deg)),
          main(sails.index("main")),
          jib(sails.index("jib")) {}

    void set_wind(double twa_deg) {
        sails.set_wind(wind(10.0, twa_deg));
        sheets.set_wind(wind(10.0, twa_deg));
    }

    // Twice at the same time, so the controller reads the centre of effort its own trim placed;
    // a repeated time does not step the reef. The sail lag is reset first, so the coefficients
    // are the steady ones for these controls and not the previous call's, held at dt = 0.
    Wrench evaluate(const Controls& c, double t = 0.0) {
        sails.reset();
        sheets.set_controls(c);
        Wrench w;
        for (int i = 0; i < 2; ++i) {
            w = Wrench{};
            sheets.accumulate(state, t, w);
            sails.accumulate(state, t, w);
        }
        return w;
    }

    const sail::SailState& main_state() const { return sails.last_result().sails[main]; }
    const sail::SailState& jib_state() const { return sails.last_result().sails[jib]; }

    SailSet sails;
    SheetController sheets;
    std::size_t main;
    std::size_t jib;
    State state = sailing(5.0);
};

Controls trimmed() {
    Controls c;
    c.mainsheet = 0.95;
    c.jib_sheet_port = 0.95;
    c.jib_sheet_starboard = 0.95;
    return c;
}

}  // namespace

TEST_CASE("controls clamp to their ranges") {
    Controls c;
    c.mainsheet = 2.0;
    c.traveler = -3.0;
    c.backstay = std::nan("");
    c.jib_car = -1.0;
    c.reef = 0.7;
    const Controls k = sail::clamped(c);
    CHECK(k.mainsheet == 1.0);
    CHECK(k.traveler == -1.0);
    CHECK(k.backstay == 0.0);
    CHECK(k.jib_car == 0.0);
    CHECK(k.reef == 1.0);
    c.reef = 0.3;
    CHECK(sail::clamped(c).reef == 0.0);
}

TEST_CASE("sheet geometry of the J/80") {
    const sail::SheetParams p = sail::load_sheet_params(kBoatDir);
    const sail::SheetGeometry main(p.main.tack, p.main.head, p.main.clew, p.main.sheet_point);
    // The mast is vertical, so the boom's swing is its chord angle.
    CHECK(main.chord_angle(0.3) == doctest::Approx(0.3));
    CHECK(main.clew(0.3).y() > 0.0);
    CHECK(main.nearest_swing(p.traveler_centre) == doctest::Approx(0.0).epsilon(1e-12));

    const sail::SheetGeometry jib(p.jib.tack, p.jib.head, p.jib.clew, p.jib.sheet_point);
    const Vec3 mid = 0.5 * (p.jib_track_forward + p.jib_track_aft);
    const double nearest = jib.chord_angle(jib.nearest_swing(mid));
    CHECK(nearest > 6.0 * kDeg);
    CHECK(nearest < 11.0 * kDeg);
    CHECK(jib.chord_angle(jib.swing_for_chord_angle(40.0 * kDeg)) ==
          doctest::Approx(40.0 * kDeg));

    const double length = jib.sheet_length(0.5, mid);
    CHECK(jib.limit_swing(mid, length) == doctest::Approx(0.5));
    CHECK(jib.limit_swing(mid, 0.0) == doctest::Approx(jib.nearest_swing(mid)));
}

TEST_CASE("sheet range ends: two-blocked and at the stop") {
    Rig rig(150.0);
    Controls c;
    c.mainsheet = 1.0;
    rig.evaluate(c);
    CHECK(rig.sheets.main().angle == doctest::Approx(0.0).epsilon(1e-9));
    c.mainsheet = 0.0;
    rig.evaluate(c);
    CHECK(rig.sheets.main().angle == doctest::Approx(rig.sheets.params().main.max_angle));
    CHECK(rig.sheets.main().tack == Tack::Starboard);
}

TEST_CASE("easing the mainsheet past luffing drops the main's lift") {
    Rig rig(45.0);
    Controls c = trimmed();
    c.mainsheet = 0.0;
    rig.evaluate(c);
    CHECK(rig.sheets.main().luffing);
    CHECK(rig.main_state().luffing);
    CHECK(std::abs(rig.main_state().cl) < 0.1);
    CHECK(rig.sheets.main().angle == doctest::Approx(rig.sheets.main().wind.awa_sail));
}

TEST_CASE("overtrimming the main past stall lowers lift and raises drag") {
    Rig rig(70.0);
    Controls c = trimmed();
    double best_cl = -1.0;
    double best_cd = 0.0;
    double best_sheet = 0.0;
    for (int i = 0; i <= 200; ++i) {
        c.mainsheet = i / 200.0;
        rig.evaluate(c);
        if (rig.main_state().cl > best_cl) {
            best_cl = rig.main_state().cl;
            best_cd = rig.main_state().cd;
            best_sheet = c.mainsheet;
        }
    }
    CHECK(best_sheet < 1.0);
    c.mainsheet = 1.0;
    rig.evaluate(c);
    CHECK(rig.main_state().stalled);
    CHECK(rig.main_state().cl < best_cl - 0.1);
    CHECK(rig.main_state().cd > best_cd + 0.1);
}

TEST_CASE("the traveler to windward raises the main's angle of attack") {
    Rig rig(70.0);
    Controls c = trimmed();
    c.mainsheet = 0.8;
    std::vector<double> aoa;
    for (const double traveler : {1.0, 0.0, -1.0}) {
        c.traveler = traveler;
        rig.evaluate(c);
        CHECK(std::abs(rig.sheets.main().angle) < std::abs(rig.sheets.main().free_angle));
        aoa.push_back(rig.main_state().aoa);
    }
    CHECK(aoa[1] > aoa[0] + 1.0 * kDeg);
    CHECK(aoa[2] > aoa[1] + 1.0 * kDeg);
}

TEST_CASE("the reef takes its transition time") {
    Rig rig(45.0);
    Controls c = trimmed();
    rig.evaluate(c);
    const double full = rig.main_state().area;
    const double reefed = full * rig.sheets.params().main.reefed_area_fraction;
    const double jib_area = rig.jib_state().area;

    c.reef = 1.0;
    rig.sheets.set_controls(c);
    const double dt = sail::Simulation::kFixedDt;
    double previous = full;
    for (int k = 0; k <= 2400; ++k) {
        const double t = k * dt;
        Wrench w;
        rig.sheets.accumulate(rig.state, t, w);
        rig.sails.accumulate(rig.state, t, w);
        const double area = rig.main_state().area;
        CHECK(area <= previous + 1e-12);
        previous = area;
        if (k == 1000 || k == 1990) {
            CHECK(area < full - 1e-6);
            CHECK(area > reefed + 1e-6);
        }
        if (k >= 2000) CHECK(area == doctest::Approx(reefed).epsilon(1e-12));
    }
    CHECK(rig.jib_state().area == doctest::Approx(jib_area));

    rig.sheets.reset(0.0);
    rig.evaluate(Controls{}, 0.0);
    CHECK(rig.main_state().area == doctest::Approx(full));
}

TEST_CASE("backstay lowers lift monotonically through flat") {
    Rig rig(50.0);
    Controls c = trimmed();
    double main_cl = 1e9;
    double jib_cl = 1e9;
    double main_flat = 2.0;
    for (int i = 0; i <= 10; ++i) {
        c.backstay = i / 10.0;
        rig.evaluate(c);
        CHECK(rig.sheets.main().trim.flat < main_flat);
        CHECK(rig.main_state().cl < main_cl);
        CHECK(rig.jib_state().cl < jib_cl);
        main_flat = rig.sheets.main().trim.flat;
        main_cl = rig.main_state().cl;
        jib_cl = rig.jib_state().cl;
    }
    CHECK(main_flat == doctest::Approx(rig.sheets.params().main.flat_at_full_backstay));
}

TEST_CASE("the windward jib sheet has no effect") {
    Rig rig(50.0);
    Controls c = trimmed();
    c.jib_sheet_port = 0.9;
    c.jib_sheet_starboard = 0.0;
    const Wrench eased = rig.evaluate(c);
    const sail::SailState jib = rig.jib_state();
    c.jib_sheet_starboard = 1.0;
    const Wrench hard = rig.evaluate(c);
    CHECK(rig.sheets.jib().tack == Tack::Starboard);
    CHECK(rig.jib_state().aoa == jib.aoa);
    CHECK(rig.jib_state().cl == jib.cl);
    CHECK((hard.force - eased.force).norm() == 0.0);
    CHECK((hard.moment - eased.moment).norm() == 0.0);

    c.jib_sheet_port = 0.5;
    rig.evaluate(c);
    CHECK(rig.jib_state().aoa != jib.aoa);
}

TEST_CASE("the two tacks mirror each other") {
    Rig rig(55.0);
    Controls c = trimmed();
    c.mainsheet = 0.85;
    c.traveler = -0.4;
    c.jib_sheet_port = 0.9;
    c.jib_sheet_starboard = 0.2;
    c.jib_car = 0.3;
    c.backstay = 0.4;
    const Wrench stbd = rig.evaluate(c);
    const sail::SailSetResult s = rig.sails.last_result();
    const sail::SheetedSailState sm = rig.sheets.main();
    const sail::SheetedSailState sj = rig.sheets.jib();

    rig.set_wind(-55.0);
    std::swap(c.jib_sheet_port, c.jib_sheet_starboard);
    const Wrench port = rig.evaluate(c);
    const sail::SailSetResult p = rig.sails.last_result();
    CHECK(rig.sheets.main().tack == Tack::Port);
    CHECK(rig.sheets.jib().tack == Tack::Port);

    CHECK(rig.sheets.main().angle == doctest::Approx(-sm.angle));
    CHECK(rig.sheets.jib().angle == doctest::Approx(-sj.angle));
    CHECK(rig.sheets.main().lead.y() == doctest::Approx(-sm.lead.y()));
    CHECK(rig.sheets.jib().lead.y() == doctest::Approx(-sj.lead.y()));
    for (const std::size_t i : {rig.main, rig.jib}) {
        CHECK(p.sails[i].aoa == doctest::Approx(-s.sails[i].aoa));
        CHECK(p.sails[i].cl == doctest::Approx(-s.sails[i].cl));
        CHECK(p.sails[i].cd == doctest::Approx(s.sails[i].cd));
    }
    CHECK(port.force.x() == doctest::Approx(stbd.force.x()));
    CHECK(port.force.y() == doctest::Approx(-stbd.force.y()));
    CHECK(port.moment.x() == doctest::Approx(-stbd.moment.x()));
    CHECK(port.moment.z() == doctest::Approx(-stbd.moment.z()));
}

TEST_CASE("J/80 sheet mapping at TWA 50, TWS 10 kn" * doctest::description("report")) {
    Rig rig(50.0);
    MESSAGE("main sheet " << rig.sheets.main_sheet_range_min() << " to "
                          << rig.sheets.main_sheet_range_max() << " m, jib sheet "
                          << rig.sheets.jib_sheet_range_min() << " to "
                          << rig.sheets.jib_sheet_range_max() << " m");
    Controls c = trimmed();
    for (const double sheet : {0.0, 0.5, 0.8, 0.9, 0.95, 1.0}) {
        c.mainsheet = sheet;
        c.jib_sheet_port = sheet;
        rig.evaluate(c);
        MESSAGE("sheet " << sheet << ": main angle " << rig.sheets.main().angle / kDeg
                         << " aoa " << rig.main_state().aoa / kDeg << " cl "
                         << rig.main_state().cl << "; jib angle "
                         << rig.sheets.jib().angle / kDeg << " aoa "
                         << rig.jib_state().aoa / kDeg << " cl " << rig.jib_state().cl);
        CHECK(std::isfinite(rig.main_state().cl));
    }
}

namespace {

// The boom and jib after `seconds` of stepped time at a fixed hull state, from the kinematic
// placement the first update makes.
struct Swung {
    double kinematic_main = 0.0;
    double kinematic_jib = 0.0;
    double main = 0.0;
    double jib = 0.0;
    double max_rate = 0.0;
};

Swung swing_to_steady(double twa_deg, const Controls& c, double seconds) {
    Rig rig(twa_deg);
    rig.evaluate(c);
    Swung out;
    out.kinematic_main = rig.sheets.main().angle;
    out.kinematic_jib = rig.sheets.jib().angle;
    rig.sheets.reset(0.0);
    rig.sails.reset();
    const double dt = sail::Simulation::kFixedDt;
    const int steps = static_cast<int>(std::lround(seconds / dt));
    for (int k = 0; k <= steps; ++k) {
        Wrench w;
        rig.sheets.accumulate(rig.state, k * dt, w);
        rig.sails.accumulate(rig.state, k * dt, w);
        out.max_rate = std::max(out.max_rate, std::abs(rig.sheets.boom().rate));
    }
    out.main = rig.sheets.main().angle;
    out.jib = rig.sheets.jib().angle;
    return out;
}

// rad, from a starboard-tack sail's point of view: how far the wind is past dead aft onto the
// boom's side, negative while it is still on starboard.
double by_the_lee(double wind_angle) {
    return wind_angle < 0.0 ? std::numbers::pi + wind_angle : wind_angle - std::numbers::pi;
}

struct GybeRun {
    bool finite = true;
    // s, from the boom leaving its old side's limit to reaching the new side's; -1 if it did not.
    double cross_time = -1.0;
    // rad/s and N m, largest |BoomState::rate| and |BoomState::hull_moment|.
    double peak_rate = 0.0;
    double peak_hull_moment = 0.0;
    // rad/s, largest |roll rate|, and rad, largest |heel| change from the heel at the turn.
    double peak_roll_rate = 0.0;
    double heel_excursion = 0.0;
    double start_swing = 0.0;
    double end_swing = 0.0;
    // rad, how far by the lee the true wind and the apparent wind at the main were as the boom
    // left its old side's limit; 0 if it did not.
    double onset_twa_by_the_lee = 0.0;
    double onset_awa_by_the_lee = 0.0;
    // rad, the largest change in the boom's swing over one step.
    double max_swing_step = 0.0;
    // Times the main's side changed, the boom's swing then, and whether the side was ever
    // opposite a boom more than 15 deg off the centreline.
    int side_changes = 0;
    double side_change_swing = 0.0;
    bool side_against_boom = false;
    // With `probe`: whether an extra evaluate() mid-swing ran, and left the boom as it was.
    bool probed = false;
    bool probe_kept_boom = false;
};

// Starboard broad reach at TWA 160, TWS 16 kn, then the autopilot through dead downwind onto
// `target_deg` with the mainsheet at `sheet`, no one touching it, and no crew on the jib, which
// crosses with the wind. With `probe`, the first step that leaves the boom swinging free is
// followed by an extra evaluate() of that step's state and time.
GybeRun gybe(double sheet, double target_deg, double traveler = 0.0, bool probe = false) {
    static const auto section = std::make_shared<const sail::FoilSection>(
        sail::FoilSection::load(kDataDir / "foils" / "naca0012.csv"));
    const auto boat = sail::BoatSim::load(kBoatDir, section);
    const auto field = std::make_shared<const sail::UniformWind>(16.0 * kKnot, 90.0 + 160.0);
    boat->set_wind(field);
    Controls c;
    c.mainsheet = sheet;
    c.traveler = traveler;
    c.jib_sheet_port = 0.3;
    c.jib_sheet_starboard = 0.3;
    boat->set_controls(c);
    State initial = boat->equilibrium().pose;
    initial.linear_velocity = Vec3(3.0, 0.0, 0.0);
    boat->appendages().rudder().reset(0.0);
    sail::Simulation& sim = boat->start(initial);

    sail::harness::Autopilot pilot;
    pilot.set_target(160.0 * kDeg);
    const double dt = sail::Simulation::kFixedDt;
    constexpr double kTurn = 30.0;
    GybeRun out;
    double heel0 = 0.0;
    double left = -1.0;
    for (int i = 0; i < static_cast<int>((kTurn + 15.0) / dt); ++i) {
        const State& s = sim.state();
        if (std::abs(sim.time() - kTurn) < 0.5 * dt) {
            pilot.set_target(target_deg * kDeg);
            heel0 = sail::heel_angle(s.rotation());
            out.start_swing = boat->sheets().boom().swing;
        }
        c = boat->sheets().controls();
        c.tiller = pilot.update(dt, sail::harness::course_true_wind_angle(s, *field, sim.time()),
                                (s.rotation() * s.angular_velocity).z());
        boat->appendages().set_controls(c);
        const double swing_before = boat->sheets().boom().swing;
        const Tack side_before = boat->sheets().main().tack;
        const State stepped_from = s;
        boat->step();
        const State& n = sim.state();
        const sail::BoomState& b = boat->sheets().boom();
        const Tack side = boat->sheets().main().tack;
        if (side != side_before) {
            ++out.side_changes;
            out.side_change_swing = b.swing;
        }
        if (std::abs(b.swing) > 15.0 * kDeg && (b.swing > 0.0) != (side == Tack::Starboard)) {
            out.side_against_boom = true;
        }
        if (!std::isfinite(n.angular_velocity.norm()) || !std::isfinite(b.swing) ||
            !std::isfinite(b.hull_moment)) {
            out.finite = false;
            break;
        }
        if (sim.time() < kTurn) continue;
        out.max_swing_step = std::max(out.max_swing_step, std::abs(b.swing - swing_before));
        out.peak_rate = std::max(out.peak_rate, std::abs(b.rate));
        out.peak_hull_moment = std::max(out.peak_hull_moment, std::abs(b.hull_moment));
        out.peak_roll_rate = std::max(out.peak_roll_rate, std::abs(n.angular_velocity.x()));
        out.heel_excursion =
            std::max(out.heel_excursion, std::abs(sail::heel_angle(n.rotation()) - heel0));
        if (probe && !out.probed && !b.at_limit && std::abs(b.rate) > 0.5) {
            const sail::BoomState before = b;
            const double jib_before = boat->sheets().jib().angle;
            const Tack side_then = boat->sheets().main().tack;
            boat->evaluate(stepped_from, sim.time() - dt);
            const sail::BoomState& after = boat->sheets().boom();
            out.probed = true;
            out.probe_kept_boom = after.swing == before.swing && after.rate == before.rate &&
                                  after.hull_moment == before.hull_moment &&
                                  boat->sheets().jib().angle == jib_before &&
                                  boat->sheets().main().tack == side_then;
        }
        if (left < 0.0 && !b.at_limit) {
            left = sim.time();
            const double twa = sail::harness::course_true_wind_angle(n, *field, sim.time());
            out.onset_twa_by_the_lee = by_the_lee(twa);
            out.onset_awa_by_the_lee = by_the_lee(boat->sheets().main().wind.awa_sail);
        }
        if (left >= 0.0 && out.cross_time < 0.0 && b.at_limit && b.swing * out.start_swing < 0.0) {
            out.cross_time = sim.time() - left;
        }
    }
    out.end_swing = boat->sheets().boom().swing;
    return out;
}

}  // namespace

TEST_CASE("the swinging boom and jib settle on the kinematic trims") {
    struct Case {
        double twa;
        double mainsheet;
        double jib_sheet;
    };
    for (const Case k : {Case{45.0, 0.95, 0.95}, Case{90.0, 0.6, 0.7}, Case{150.0, 0.1, 0.3},
                         Case{150.0, 0.0, 0.0}, Case{45.0, 0.0, 0.95}}) {
        CAPTURE(k.twa);
        CAPTURE(k.mainsheet);
        Controls c;
        c.mainsheet = k.mainsheet;
        c.jib_sheet_port = k.jib_sheet;
        c.jib_sheet_starboard = k.jib_sheet;
        const Swung s = swing_to_steady(k.twa, c, 20.0);
        MESSAGE("TWA " << k.twa << ": main " << s.main / kDeg << " (kinematic "
                       << s.kinematic_main / kDeg << "), jib " << s.jib / kDeg << " ("
                       << s.kinematic_jib / kDeg << "), max rate " << s.max_rate);
        CHECK(std::abs(s.main - s.kinematic_main) < 0.5 * kDeg);
        CHECK(std::abs(s.jib - s.kinematic_jib) < 0.5 * kDeg);
    }
}

TEST_CASE("a crash gybe swings the boom across hard; a controlled one is gentler") {
    // A flat sail eased to the shrouds keeps the wind on its old face until the wind is forward of
    // the boom, so the crash comes well by the lee: the turn carries on to TWA -110.
    const GybeRun crash = gybe(0.0, -110.0);
    const GybeRun controlled = gybe(0.97, -110.0);
    for (const GybeRun* r : {&crash, &controlled}) {
        MESSAGE("swing " << r->start_swing / kDeg << " -> " << r->end_swing / kDeg
                         << " deg, cross " << r->cross_time << " s, peak rate " << r->peak_rate
                         << " rad/s, peak hull moment " << r->peak_hull_moment
                         << " N m, peak roll rate " << r->peak_roll_rate / kDeg
                         << " deg/s, heel excursion " << r->heel_excursion / kDeg
                         << " deg, onset by the lee TWA " << r->onset_twa_by_the_lee / kDeg
                         << " AWA " << r->onset_awa_by_the_lee / kDeg << " deg");
        REQUIRE(r->finite);
        CHECK(r->start_swing > 0.0);
        CHECK(r->end_swing < 0.0);
    }
    CHECK(crash.cross_time > 0.5);
    CHECK(crash.cross_time < 3.0);
    CHECK(crash.peak_rate > 1.0);
    CHECK(crash.peak_rate < 5.0);
    CHECK(crash.peak_hull_moment > 1000.0);
    CHECK(controlled.peak_rate < crash.peak_rate);
    // The turn itself heels the boat about as far either way; the boom shows in the roll rate.
    CHECK(controlled.peak_roll_rate < crash.peak_roll_rate);
}

TEST_CASE("an eased boom stays on its side sailing by the lee") {
    const GybeRun by_the_lee = gybe(0.0, -160.0);
    REQUIRE(by_the_lee.finite);
    CHECK(by_the_lee.end_swing == doctest::Approx(by_the_lee.start_swing));
    CHECK(by_the_lee.cross_time < 0.0);
}

TEST_CASE("in a crash gybe with the car off centre the boom swings continuously and the main's "
          "side follows it") {
    for (const double traveler : {0.6, -0.6}) {
        CAPTURE(traveler);
        const GybeRun r = gybe(0.0, -110.0, traveler);
        REQUIRE(r.finite);
        MESSAGE("traveler " << traveler << ": largest swing step " << r.max_swing_step / kDeg
                            << " deg, peak rate " << r.peak_rate << " rad/s, side change at "
                            << r.side_change_swing / kDeg << " deg");
        CHECK(r.start_swing > 0.0);
        CHECK(r.end_swing < 0.0);
        CHECK(r.max_swing_step <= 1.1 * r.peak_rate * sail::Simulation::kFixedDt + 1e-4);
        CHECK(r.side_changes == 1);
        CHECK(r.side_change_swing < 1e-3);
        CHECK_FALSE(r.side_against_boom);
    }
}

TEST_CASE("an extra evaluate mid-swing leaves the boom's motion as it was") {
    const GybeRun plain = gybe(0.0, -110.0);
    const GybeRun probed = gybe(0.0, -110.0, 0.0, true);
    REQUIRE(probed.finite);
    REQUIRE(probed.probed);
    CHECK(probed.probe_kept_boom);
    // Not bitwise: the extra evaluation moves on the sails' result that the next step's sheet
    // update reads.
    CHECK(probed.end_swing == doctest::Approx(plain.end_swing).epsilon(0.01));
    CHECK(probed.cross_time == doctest::Approx(plain.cross_time).epsilon(0.02));
    CHECK(probed.peak_hull_moment == doctest::Approx(plain.peak_hull_moment).epsilon(0.02));
}
