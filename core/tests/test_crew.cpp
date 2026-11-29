#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <memory>
#include <numbers>
#include <stdexcept>

#include "sail/boat_sim.hpp"
#include "sail/crew.hpp"
#include "sail/foil.hpp"
#include "sail/harness/autopilot.hpp"

namespace {

using namespace sail;

const std::filesystem::path kDataDir(SAIL_TEST_DATA_DIR);
const std::filesystem::path kBoatDir = kDataDir / "boats" / "j80";

constexpr double kKnot = 0.514444;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kDt = Simulation::kFixedDt;

std::shared_ptr<const FoilSection> naca0012() {
    static const auto section = std::make_shared<const FoilSection>(
        FoilSection::load(kDataDir / "foils" / "naca0012.csv"));
    return section;
}

CrewParams j80_params() {
    const MassModel model = MassModel::load(kBoatDir, MassConfiguration::sailing);
    return load_crew_params(kBoatDir, model);
}

ApparentWind wind(double aws, double awa_deg) {
    ApparentWind w;
    w.aws = aws;
    w.awa = awa_deg * kDeg;
    w.tack = awa_deg >= 0.0 ? Tack::Starboard : Tack::Port;
    return w;
}

int steps_to_settle(CrewController& crew, double heel, const ApparentWind& w, int limit) {
    int n = 0;
    while (n < limit && crew.position().y != crew.target_y(heel, w)) {
        crew.step(kDt, heel, w);
        ++n;
    }
    return n;
}

// A constant roll moment about the body x axis.
class HeelingMoment final : public ForceModule {
public:
    explicit HeelingMoment(double moment) : moment_(moment) {}
    void accumulate(const State&, double, Wrench& wrench) override { wrench.moment.x() += moment_; }

private:
    double moment_;
};

double mean_heel_after_run(bool crew_on, double moment, double seconds, double* final_y) {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    State initial = boat->equilibrium().pose;
    Simulation& sim = boat->start(initial);
    HeelingMoment heeling(moment);
    sim.add_module(heeling);
    // Wind from the south over a boat heading east: over the starboard side, 90 degrees.
    const UniformWind wind_field(10.0, 180.0);
    const int steps = static_cast<int>(std::lround(seconds / kDt));
    double sum = 0.0;
    int count = 0;
    for (int i = 0; i < steps; ++i) {
        if (crew_on) boat->step_crew(kDt, wind_field);
        sim.step();
        if (i >= steps - static_cast<int>(2.0 / kDt)) {
            sum += heel_angle(sim.state().rotation());
            ++count;
        }
    }
    *final_y = boat->mass_model().crew_position().y();
    return sum / count;
}

}  // namespace

TEST_CASE("crew rail geometry comes from the dossier") {
    const CrewParams p = j80_params();
    CHECK(p.rail_y == doctest::Approx(1.2145 - 0.20));
    CHECK(p.hiking_y() == doctest::Approx(p.rail_y + 0.30));
    CHECK(p.rail_y < 0.5 * 2.488);
    CHECK(p.centre_z > 0.6);
}

TEST_CASE("crew is at the windward rail at 20 degrees heel and centred upright") {
    CrewController crew(j80_params());
    const ApparentWind w = wind(10.0, 90.0);
    steps_to_settle(crew, 20.0 * kDeg, w, 1000);
    CHECK(crew.position().y == doctest::Approx(-crew.params().hiking_y()));
    CHECK(crew.position().posture == CrewPosture::hiking);
    CHECK(crew.position().z == doctest::Approx(crew.params().centre_z - crew.params().hiking_drop));

    CrewController upright(j80_params());
    for (int i = 0; i < 1000; ++i) upright.step(kDt, 0.0, w);
    CHECK(upright.position().y == 0.0);
    CHECK(upright.position().posture == CrewPosture::sitting);
    CHECK(upright.position().z == doctest::Approx(upright.params().centre_z));
}

TEST_CASE("crew position is proportional to heel between the threshold and full") {
    CrewController crew(j80_params());
    const ApparentWind w = wind(10.0, 90.0);
    const double mid = 0.5 * (crew.params().heel_threshold + crew.params().heel_full);
    CHECK(crew.target_y(mid, w) == doctest::Approx(-0.5 * crew.params().hiking_y()));
    CHECK(crew.target_y(15.0 * kDeg, w) == doctest::Approx(-crew.params().hiking_y()));
    CHECK(crew.target_y(30.0 * kDeg, w) == doctest::Approx(-crew.params().hiking_y()));
    CHECK(crew.target_y(-20.0 * kDeg, wind(10.0, -90.0)) == doctest::Approx(crew.params().hiking_y()));
}

TEST_CASE("crew crosses to the new windward rail in about the transit time") {
    CrewController crew(j80_params());
    steps_to_settle(crew, 20.0 * kDeg, wind(10.0, 90.0), 1000);
    REQUIRE(crew.position().y < 0.0);
    const ApparentWind port = wind(10.0, -90.0);
    const int n = steps_to_settle(crew, 20.0 * kDeg, port, 2000);
    CHECK(crew.position().y == doctest::Approx(crew.params().hiking_y()));
    CHECK(std::abs(n * kDt - crew.params().transit_time) <= kDt + 1e-9);
    CHECK(crew.params().transit_time == doctest::Approx(2.0));
}

TEST_CASE("crew rate limit is stepped by dt and reset per run") {
    CrewController crew(j80_params());
    const ApparentWind w = wind(10.0, 90.0);
    crew.step(0.1, 20.0 * kDeg, w);
    CHECK(crew.position().y == doctest::Approx(-crew.params().max_speed() * 0.1));
    crew.step(0.0, 20.0 * kDeg, w);
    crew.step(-1.0, 20.0 * kDeg, w);
    CHECK(crew.position().y == doctest::Approx(-crew.params().max_speed() * 0.1));
    crew.reset();
    CHECK(crew.position().y == 0.0);
    crew.reset(10.0);
    CHECK(crew.position().y == doctest::Approx(crew.params().hiking_y()));
}

TEST_CASE("crew stays centred in light air and downwind even when heeled") {
    CrewController light(j80_params());
    for (int i = 0; i < 1000; ++i) light.step(kDt, 20.0 * kDeg, wind(4.0 * kKnot, 90.0));
    CHECK(light.position().y == 0.0);

    CrewController downwind(j80_params());
    for (int i = 0; i < 1000; ++i) downwind.step(kDt, 20.0 * kDeg, wind(10.0, 150.0));
    CHECK(downwind.position().y == 0.0);

    CrewController up(j80_params());
    for (int i = 0; i < 1000; ++i) up.step(kDt, 20.0 * kDeg, wind(10.0 * kKnot * 2.0, 90.0));
    CHECK(up.position().y != 0.0);
}

TEST_CASE("update_crew moves the CG by m_crew / M_total times the move") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    Simulation& sim = boat->start(boat->equilibrium().pose);
    sim.step();
    const MassModel& model = boat->mass_model();
    const Vec3 cg0 = model.cg();
    const Mat3 inertia0 = model.inertia();
    const State before = sim.state();
    const double dy = -1.3;
    boat->update_crew(dy, model.crew_position().z());

    const double fraction = model.crew_mass() / model.total_mass();
    CHECK((model.cg() - cg0).y() == doctest::Approx(fraction * dy));
    CHECK((model.cg() - cg0).x() == doctest::Approx(0.0).epsilon(1e-9));
    CHECK((model.cg() - cg0).z() == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(sim.body().mass == doctest::Approx(model.total_mass()));
    CHECK((sim.body().inertia - inertia0).norm() > 1.0);
    CHECK(sim.body().inertia(0, 0) == doctest::Approx(model.inertia()(0, 0)));
    CHECK(boat->hydrostatics().params().reference_point.y() == doctest::Approx(model.cg().y()));

    const Vec3 shift = model.cg() - cg0;
    const Vec3 expected = before.position + before.orientation * shift;
    CHECK((sim.state().position - expected).norm() < 1e-12);
    CHECK((sim.state().position + sim.state().orientation * (-shift) - before.position).norm() <
          1e-12);
}

TEST_CASE("crew listeners see each move") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    int calls = 0;
    CrewPosture seen = CrewPosture::sitting;
    boat->add_crew_listener([&](const Vec3& cg, const Vec3& crew, CrewPosture posture) {
        ++calls;
        seen = posture;
        CHECK(cg.y() == doctest::Approx(boat->mass_model().cg().y()));
        CHECK(crew.y() == doctest::Approx(-1.0));
    });
    boat->update_crew(-1.0, 0.8, CrewPosture::hiking);
    CHECK(calls == 1);
    CHECK(seen == CrewPosture::hiking);
}

TEST_CASE("auto-hiking reduces the steady heel under a heeling moment") {
    constexpr double kMoment = -4000.0;
    double y_off = 0.0;
    double y_on = 0.0;
    const double heel_off = mean_heel_after_run(false, kMoment, 12.0, &y_off);
    const double heel_on = mean_heel_after_run(true, kMoment, 12.0, &y_on);
    MESSAGE("steady heel crew off " << heel_off / kDeg << " deg, on " << heel_on / kDeg
                                    << " deg, crew y " << y_on);
    CHECK(y_off == 0.0);
    CHECK(y_on < -0.5);
    CHECK(std::abs(heel_on) < std::abs(heel_off));
    CHECK(std::abs(heel_off) > 3.0 * kDeg);
}

TEST_CASE("the crew judges the wind at the rig, not at the CG near the water") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    const Vec3 r = boat->rig_point();
    MESSAGE("rig point " << r.transpose() << " m from the CG");
    CHECK(r.z() > 3.0);
    const LogProfileWind log_wind(6.0 * kKnot, 180.0);
    State upright = boat->equilibrium().pose;
    const double at_rig = apparent_wind(upright, r, log_wind, 0.0).aws;
    const double at_cg = apparent_wind(upright, Vec3::Zero(), log_wind, 0.0).aws;
    MESSAGE("log-profile 6 kn: " << at_rig / kKnot << " kn at the rig, " << at_cg / kKnot
                                 << " kn at the CG");
    CHECK(at_rig > 1.5 * at_cg);
}

TEST_CASE("reset puts the crew, the CG and the mass properties back as loaded") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    const auto fresh = BoatSim::load(kBoatDir, naca0012());
    boat->start(boat->equilibrium().pose);
    boat->update_crew(-1.0, 0.8, CrewPosture::hiking);
    REQUIRE(boat->mass_model().cg() != fresh->mass_model().cg());
    boat->reset();
    fresh->reset();
    CHECK(boat->mass_model().cg() == fresh->mass_model().cg());
    CHECK(boat->body().inertia == fresh->body().inertia);
    CHECK(boat->crew().position().y == 0.0);
    CHECK(boat->equilibrium().pose.position == fresh->equilibrium().pose.position);
    CHECK_THROWS_AS(boat->simulation(), std::logic_error);
}

TEST_CASE("BoatSim::advance moves the crew as the same number of step() calls does") {
    const auto stepped = BoatSim::load(kBoatDir, naca0012());
    const auto advanced = BoatSim::load(kBoatDir, naca0012());
    for (BoatSim* boat : {stepped.get(), advanced.get()}) {
        boat->set_wind(std::make_shared<const LogProfileWind>(10.0 * kKnot, 180.0));
        boat->set_controls(Controls{.mainsheet = 0.77, .jib_sheet_port = 0.62,
                                    .jib_sheet_starboard = 0.62});
        State initial = boat->equilibrium().pose;
        initial.linear_velocity = Vec3(3.0, 0.0, 0.0);
        boat->start(initial);
    }
    int steps = 0;
    for (int i = 0; i < 300; ++i) steps += advanced->advance(1.0 / 60.0);
    for (int i = 0; i < steps; ++i) stepped->step();

    REQUIRE(steps > 0);
    CHECK(advanced->crew().position().y < 0.0);
    CHECK(advanced->crew().position().y == stepped->crew().position().y);
    CHECK(advanced->mass_model().cg() == stepped->mass_model().cg());
    CHECK(advanced->simulation().state().position == stepped->simulation().state().position);
    CHECK(advanced->simulation().state().linear_velocity ==
          stepped->simulation().state().linear_velocity);
}

namespace {

// Starboard tack close-hauled at TWS 10 with the port jib sheet the working one (a close-hauled
// setting: below about 0.91 the rigid jib's sheet lets the clew reach the centreline, so it could
// not stay backed), then the tiller
// hard over through head to wind and the autopilot onto port tack. `on_step` runs after every step
// with the time since head to wind, negative before it.
template <typename F>
double scripted_tack(BoatSim& boat, JibCrewMode mode, double working, double after_htw, F on_step) {
    const auto wind = std::make_shared<const UniformWind>(10.0 * kKnot, 90.0 + 45.0);
    boat.set_wind(wind);
    boat.set_jib_crew_mode(mode);
    Controls trim;
    trim.mainsheet = 0.8;
    trim.jib_sheet_port = working;
    trim.jib_sheet_starboard = 0.0;
    boat.set_controls(trim);
    State initial = boat.equilibrium().pose;
    initial.linear_velocity = Vec3(2.5, 0.0, 0.0);
    boat.appendages().rudder().reset(0.0);
    Simulation& sim = boat.start(initial);

    harness::Autopilot pilot;
    pilot.set_target(45.0 * kDeg);
    double htw = -1.0;
    bool turning = false;
    bool settled = false;
    const int steps = static_cast<int>(std::lround((20.0 + 15.0 + after_htw) / kDt));
    for (int i = 0; i < steps; ++i) {
        const State& s = sim.state();
        const double twa = harness::true_wind_angle(s, *wind, sim.time());
        if (!turning && sim.time() >= 20.0) turning = true;
        if (turning && htw < 0.0 && twa <= 0.0) htw = sim.time();
        if (turning && !settled && twa < -30.0 * kDeg) {
            settled = true;
            pilot.set_target(-45.0 * kDeg);
            pilot.reset();
        }
        Controls c = boat.sheets().controls();
        c.tiller = turning && !settled
                       ? 1.0
                       : pilot.update(kDt, harness::course_true_wind_angle(s, *wind, sim.time()),
                                      (s.rotation() * s.angular_velocity).z());
        boat.appendages().set_controls(c);
        boat.step();
        const double since = htw < 0.0 ? -1.0 : sim.time() - htw;
        on_step(since);
        if (htw >= 0.0 && since >= after_htw) break;
    }
    return htw;
}

}  // namespace

TEST_CASE("jib crew in auto releases the old sheet and trims the new one to the working setting") {
    JibCrew crew;
    crew.set_mode(JibCrewMode::auto_trim);
    Controls c;
    c.jib_sheet_port = 0.7;
    c.jib_sheet_starboard = 0.2;
    crew.step(kDt, 30.0 * kDeg, c);
    REQUIRE(crew.tack() == Tack::Starboard);
    crew.step(kDt, -1.0 * kDeg, c);
    CHECK(crew.turns() == 0);
    CHECK(c.jib_sheet_port == 0.7);

    crew.step(kDt, -5.0 * kDeg, c);
    CHECK(crew.turns() == 1);
    CHECK(crew.tack() == Tack::Port);
    CHECK(crew.turning());
    CHECK(crew.working_setting() == 0.7);
    double t = kDt;
    while (crew.turning() && t < 10.0) {
        crew.step(kDt, -30.0 * kDeg, c);
        t += kDt;
        if (t <= 0.25) CHECK(c.jib_sheet_port > 0.0);
    }
    CHECK(c.jib_sheet_port == 0.0);
    CHECK(c.jib_sheet_starboard == 0.7);
    CHECK(t == doctest::Approx(crew.params().trim_time).epsilon(0.02));
}

TEST_CASE("jib crew calls a gybe past dead downwind and leaves the sheets alone in manual") {
    JibCrew crew;
    crew.set_mode(JibCrewMode::manual);
    Controls c;
    c.jib_sheet_port = 0.3;
    crew.step(kDt, 170.0 * kDeg, c);
    crew.step(kDt, 179.5 * kDeg, c);
    crew.step(kDt, -179.5 * kDeg, c);
    CHECK(crew.turns() == 0);
    crew.step(kDt, -170.0 * kDeg, c);
    CHECK(crew.turns() == 1);
    CHECK(crew.tack() == Tack::Port);
    CHECK_FALSE(crew.turning());
    for (int i = 0; i < 1000; ++i) crew.step(kDt, -170.0 * kDeg, c);
    CHECK(c.jib_sheet_port == 0.3);
    CHECK(c.jib_sheet_starboard == 0.0);
}

TEST_CASE("jib crew rejects bad times and does nothing for a bad step") {
    CHECK_THROWS_AS(JibCrew(JibCrewParams{.trim_time = 0.0}), std::invalid_argument);
    CHECK_THROWS_AS(JibCrew(JibCrewParams{.release_time = -1.0}), std::invalid_argument);
    CHECK_THROWS_AS(JibCrew(JibCrewParams{.deadband = -0.1}), std::invalid_argument);
    JibCrew crew;
    Controls c;
    crew.step(0.0, 0.5, c);
    crew.step(kDt, std::nan(""), c);
    CHECK_FALSE(crew.tack().has_value());
}

TEST_CASE("auto crew tack: the new jib sheet is at the old setting within 4 s of head to wind") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    constexpr double kWorking = 0.97;
    const double htw = scripted_tack(*boat, JibCrewMode::auto_trim, kWorking, 4.0, [](double) {});
    REQUIRE(htw > 0.0);
    CHECK(boat->jib_crew().turns() == 1);
    CHECK_FALSE(boat->jib_crew().turning());
    CHECK(boat->sheets().controls().jib_sheet_starboard == doctest::Approx(kWorking));
    CHECK(boat->sheets().controls().jib_sheet_port == 0.0);
    CHECK(boat->sheets().jib().tack == Tack::Port);
    CHECK_FALSE(boat->sheets().jib().backed);
    // The crew mass has left the old windward rail (starboard, y < 0).
    CHECK(boat->crew().position().y >= 0.0);
}

TEST_CASE("manual crew tack: the jib stays backed until the old sheet is released") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    constexpr double kWorking = 0.97;
    const double htw = scripted_tack(*boat, JibCrewMode::manual, kWorking, 2.0, [](double) {});
    REQUIRE(htw > 0.0);
    CHECK(boat->jib_crew().turns() == 1);
    CHECK(boat->sheets().controls().jib_sheet_port == kWorking);
    CHECK(boat->sheets().controls().jib_sheet_starboard == 0.0);
    CHECK(boat->sheets().jib().backed);
    CHECK(boat->sheets().jib().tack == Tack::Starboard);
    CHECK(boat->sheets().jib().wind.awa_sail < 0.0);

    Controls released = boat->sheets().controls();
    released.jib_sheet_port = 0.0;
    boat->set_controls(released);
    boat->step();
    boat->step();
    CHECK_FALSE(boat->sheets().jib().backed);
    // The reported side follows the clew, which takes a few swing time constants to cross.
    for (int i = 0; i < 200; ++i) boat->step();
    CHECK(boat->sheets().jib().tack == Tack::Port);
}

TEST_CASE("jib crew off leaves the jib crossing with the wind, as before the crew") {
    const auto boat = BoatSim::load(kBoatDir, naca0012());
    const double htw = scripted_tack(*boat, JibCrewMode::off, 0.97, 1.0, [&](double since) {
        if (since >= 0.0) CHECK_FALSE(boat->sheets().jib().backed);
    });
    REQUIRE(htw > 0.0);
    CHECK(boat->sheets().controls().jib_sheet_port == 0.97);
    CHECK(boat->sheets().jib().tack == Tack::Port);
}
