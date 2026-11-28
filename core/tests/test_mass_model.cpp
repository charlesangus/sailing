#include <doctest/doctest.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "sail/boat_data.hpp"
#include "sail/equilibrium.hpp"
#include "sail/gravity.hpp"
#include "sail/hydrostatics.hpp"
#include "sail/mass_model.hpp"
#include "sail/simulation.hpp"

namespace {

using sail::BoatData;
using sail::BoatDataError;
using sail::MassConfiguration;
using sail::MassItem;
using sail::MassModel;
using sail::MassShape;
using sail::Mat3;
using sail::Mat6;
using sail::State;
using sail::Vec3;
using sail::Vec6;

constexpr double kDeg = std::numbers::pi / 180.0;

const std::filesystem::path kBoatDir = std::filesystem::path(SAIL_TEST_DATA_DIR) / "boats" / "j80";

double sum_mass(const BoatData& data, bool in_displacement) {
    double m = 0.0;
    for (const MassItem& item : data.items) {
        if (item.in_displacement == in_displacement) m += item.mass;
    }
    return m;
}

const MassItem& residual_item(const BoatData& data) {
    for (const MassItem& item : data.items) {
        if (item.residual) return item;
    }
    FAIL("no residual item");
    return data.items.front();
}

void check_symmetric_positive_definite(const Mat3& m) {
    CHECK((m - m.transpose()).norm() <= 1e-9 * m.norm());
    const Eigen::SelfAdjointEigenSolver<Mat3> eig(m);
    CHECK(eig.eigenvalues().minCoeff() > 0.0);
}

std::string read_text(const std::filesystem::path& file) {
    std::ifstream in(file);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

void write_text(const std::filesystem::path& file, const std::string& text) {
    std::ofstream out(file);
    out << text;
}

// Body-to-world rotation at heading `yaw`, trim and heel, in that order.
Mat3 pose_rotation(double yaw, double trim, double heel) {
    return (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(trim, Vec3::UnitY()) *
            Eigen::AngleAxisd(heel, Vec3::UnitX()))
        .toRotationMatrix();
}

// Body-frame unit vector along the world horizontal 90 deg to port of the heading.
Vec3 athwartships(const Mat3& r) {
    const Vec3 forward = r.col(0);
    return r.transpose() * Vec3(-forward.y(), forward.x(), 0.0).normalized();
}

// A scratch copy of the dossier files the loader reads, for corrupting one at a time.
std::filesystem::path scratch_dossier(const std::string& name) {
    const auto dir = std::filesystem::temp_directory_path() / ("sail_test_mass_model_" + name);
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    for (const char* file : {"mass.json", "particulars.json", "hull_hydro.json"}) {
        std::filesystem::copy_file(kBoatDir / file, dir / file);
    }
    return dir;
}

std::string load_error(const std::filesystem::path& dir) {
    try {
        sail::load_boat_data(dir);
    } catch (const BoatDataError& e) {
        return e.what();
    }
    return {};
}

}  // namespace

TEST_CASE("box and thin-shell inertias match their closed forms") {
    MassItem box{"box", 12.0, Vec3::Zero(), MassShape::box, Vec3(1.0, 2.0, 3.0), true, false};
    const Mat3 ib = sail::item_inertia(box);
    CHECK(ib(0, 0) == doctest::Approx(13.0));
    CHECK(ib(1, 1) == doctest::Approx(10.0));
    CHECK(ib(2, 2) == doctest::Approx(5.0));

    // A thin-shell cube of side s has I = 5/18 m s^2 about every axis.
    MassItem shell{"shell", 18.0, Vec3::Zero(), MassShape::shell_box, Vec3(2.0, 2.0, 2.0), true,
                   false};
    const Mat3 is = sail::item_inertia(shell);
    for (int i = 0; i < 3; ++i) CHECK(is(i, i) == doctest::Approx(5.0 / 18.0 * 18.0 * 4.0));
    CHECK((is - Mat3(is.diagonal().asDiagonal())).norm() == doctest::Approx(0.0));
}

TEST_CASE("combine applies the parallel-axis theorem") {
    std::vector<MassItem> items = {
        {"a", 1.0, Vec3(1.0, 0.0, 0.0), MassShape::point, Vec3::Zero(), true, false},
        {"b", 3.0, Vec3(-1.0, 0.0, 2.0), MassShape::point, Vec3::Zero(), true, false},
    };
    const sail::MassProperties p = sail::combine(items);
    CHECK(p.mass == doctest::Approx(4.0));
    CHECK(p.cg.x() == doctest::Approx(-0.5));
    CHECK(p.cg.z() == doctest::Approx(1.5));
    // Offsets from the CG: a (1.5, 0, -1.5), b (-0.5, 0, 0.5).
    CHECK(p.inertia(0, 0) == doctest::Approx(1.0 * 2.25 + 3.0 * 0.25));
    CHECK(p.inertia(1, 1) == doctest::Approx(1.0 * 4.5 + 3.0 * 0.5));
    CHECK(p.inertia(2, 2) == doctest::Approx(1.0 * 2.25 + 3.0 * 0.25));
    CHECK(p.inertia(0, 2) == doctest::Approx(-(1.0 * 1.5 * -1.5 + 3.0 * -0.5 * 0.5)));
    CHECK(p.inertia(2, 0) == doctest::Approx(p.inertia(0, 2)));
}

TEST_CASE("J/80 total mass matches the dossier in each configuration") {
    MassModel model = MassModel::load(kBoatDir);
    const BoatData& data = model.data();
    CHECK(data.displacement == doctest::Approx(1438.0));

    CHECK(model.configuration() == MassConfiguration::measurement_trim);
    CHECK(model.crew_mass() == 0.0);
    CHECK(model.total_mass() == doctest::Approx(data.displacement).epsilon(1e-12));
    CHECK(sum_mass(data, true) == doctest::Approx(1438.0).epsilon(1e-12));

    model.set_configuration(MassConfiguration::sailing);
    CHECK(model.crew_mass() == doctest::Approx(350.0));
    CHECK(model.total_mass() ==
          doctest::Approx(data.displacement + sum_mass(data, false) + 350.0).epsilon(1e-12));
    CHECK(model.total_mass() == doctest::Approx(1809.0).epsilon(1e-12));

    model.set_configuration(MassConfiguration::orc_stability);
    CHECK(model.crew_mass() == doctest::Approx(411.0 + 65.8));
    CHECK(model.total_mass() == doctest::Approx(1438.0 + 411.0 + 65.8).epsilon(1e-12));
    CHECK(model.crew_position().y() == 0.0);
    CHECK(model.crew_position().z() == doctest::Approx(0.708));
}

TEST_CASE("J/80 measurement-trim VCG equals the certificate VCGM") {
    const MassModel model = MassModel::load(kBoatDir);
    const BoatData& data = model.data();
    CHECK(data.vcgm == doctest::Approx(-0.076));
    CHECK(std::abs(model.cg().z() - data.vcgm) < 1e-9);
    CHECK(std::abs(model.cg().y()) < 1e-12);
}

TEST_CASE("J/80 residual is solved inside its plausible band") {
    const BoatData data = sail::load_boat_data(kBoatDir);
    const MassItem& res = residual_item(data);
    CHECK(res.name == "hull_deck_fittings");
    CHECK(res.in_displacement);
    CHECK(res.mass == doctest::Approx(1438.0 - (sum_mass(data, true) - res.mass)));
    CHECK(res.mass > 0.0);
    const double height = res.cg.z();
    CHECK(height >= 0.3);
    CHECK(height <= 1.1);
    CHECK(std::abs(res.cg.x() - data.hull.lcb_x_canoe) <= 0.5);
}

TEST_CASE("J/80 measurement-trim LCG equals the total LCB") {
    const MassModel model = MassModel::load(kBoatDir);
    const BoatData& data = model.data();
    CHECK(std::abs(model.cg().x() - data.hull.lcb_x_total) < 1e-9);
    CHECK(std::abs(residual_item(data).cg.x() - data.hull.lcb_x_canoe) <= 0.5);
}

TEST_CASE("moving the crew shifts the CG by crew mass over total mass") {
    MassModel model = MassModel::load(kBoatDir, MassConfiguration::sailing);
    const double total = model.total_mass();
    const double crew = model.crew_mass();
    const Vec3 cg0 = model.cg();
    const Vec3 crew0 = model.crew_position();

    const double dy = 1.15;
    const double dz = 0.1;
    model.set_crew_position(crew0.y() + dy, crew0.z() + dz);
    CHECK(model.total_mass() == doctest::Approx(total));
    CHECK(model.crew_position().x() == doctest::Approx(crew0.x()));
    const Vec3 shift = model.cg() - cg0;
    CHECK(shift.x() == doctest::Approx(0.0));
    CHECK(shift.y() == doctest::Approx(crew / total * dy));
    CHECK(shift.z() == doctest::Approx(crew / total * dz));

    model.set_crew_mass(200.0);
    CHECK(model.total_mass() == doctest::Approx(total - crew + 200.0));
    CHECK_THROWS_AS(model.set_crew_mass(-1.0), std::invalid_argument);
}

TEST_CASE("J/80 inertia stays symmetric positive definite") {
    MassModel model = MassModel::load(kBoatDir);
    for (const auto config : {MassConfiguration::measurement_trim, MassConfiguration::sailing,
                              MassConfiguration::orc_stability}) {
        model.set_configuration(config);
        check_symmetric_positive_definite(model.inertia());
        model.set_crew_position(1.2, 0.8);
        check_symmetric_positive_definite(model.inertia());

        const sail::BodyProperties body = model.body_properties();
        CHECK(body.mass == doctest::Approx(model.total_mass()));
        const Mat6 m = body.generalised_mass();
        CHECK((m - m.transpose()).norm() <= 1e-9 * m.norm());
        const Eigen::SelfAdjointEigenSolver<Mat6> eig(m);
        CHECK(eig.eigenvalues().minCoeff() > 0.0);
    }
}

TEST_CASE("J/80 added mass is a positive diagonal with surge at its mass fraction") {
    const MassModel model = MassModel::load(kBoatDir, MassConfiguration::sailing);
    const Mat6 a = model.added_mass();
    CHECK((a - Mat6(a.diagonal().asDiagonal())).norm() == 0.0);
    CHECK(a(0, 0) == doctest::Approx(model.data().added_mass.surge_fraction * model.total_mass()));
    for (int i = 0; i < 6; ++i) CHECK(a(i, i) > 0.0);

    sail::AddedMassCoefficients doubled = model.data().added_mass;
    doubled.heave_scale *= 2.0;
    const Mat6 b = sail::strip_added_mass(model.data().hull, doubled, model.data().density,
                                          model.total_mass());
    CHECK(b(2, 2) == doctest::Approx(2.0 * a(2, 2)));
    CHECK(b(1, 1) == doctest::Approx(a(1, 1)));
}

TEST_CASE("J/80 added mass is the constant upright strip estimate whatever the crew does") {
    MassModel model = MassModel::load(kBoatDir, MassConfiguration::sailing);
    const sail::HullDims& hull = model.data().hull;
    const double rho = model.data().density;
    const double pi = std::numbers::pi;
    const double length = hull.cp * hull.lwl;
    const double b2 = 0.25 * hull.bwl * hull.bwl;
    const double t2 = hull.tc * hull.tc;
    const double sway = rho * pi * t2 / 2.0 * length;
    const double heave = rho * pi * b2 / 2.0 * length;
    const double roll = rho * pi * (b2 - t2) * (b2 - t2) / 16.0 * length;

    const Mat6 upright = model.added_mass();
    CHECK(upright(1, 1) == doctest::Approx(sway).epsilon(1e-12));
    CHECK(upright(2, 2) == doctest::Approx(heave).epsilon(1e-12));
    CHECK(upright(3, 3) == doctest::Approx(roll).epsilon(1e-12));
    CHECK(upright(4, 4) == doctest::Approx(heave * length * length / 12.0).epsilon(1e-12));
    CHECK(upright(5, 5) == doctest::Approx(sway * length * length / 12.0).epsilon(1e-12));

    // Hiking the crew to the rail heels the boat, but the strip estimate has no pose input, so
    // only the surge term, a fraction of the rigid mass, could follow a mass change.
    model.set_crew_position(-1.0, model.crew_position().z() + 0.3);
    const Mat6 hiked = model.body_properties().added_mass;
    CHECK((hiked.bottomRightCorner<5, 5>() - upright.bottomRightCorner<5, 5>()).norm() == 0.0);
    CHECK(hiked(0, 0) == doctest::Approx(upright(0, 0)));
}

TEST_CASE("J/80 heel table is 1 upright and follows the heeled sections") {
    const MassModel model = MassModel::load(kBoatDir, MassConfiguration::sailing);
    const std::vector<Vec6>& table = model.heel_scale();
    REQUIRE(table.size() == 37);
    CHECK((table.front() - Vec6::Ones()).norm() < 1e-12);
    CHECK(model.body_properties().heel_scale == table);
    // 30 deg; the dossier README's half-ellipse fit to hull_physics.obj gives +40% sway, -33%
    // heave and -62% roll.
    const Vec6& heeled = table[6];
    CHECK(heeled[0] == 1.0);
    CHECK(heeled[1] == doctest::Approx(1.40).epsilon(0.02));
    CHECK(heeled[2] == doctest::Approx(0.67).epsilon(0.02));
    CHECK(heeled[3] == doctest::Approx(0.38).epsilon(0.03));
    for (const Vec6& row : table) CHECK(row.minCoeff() > 0.0);
}

TEST_CASE("J/80 sideways effective mass at 30 deg heel stays near its upright value") {
    const sail::BodyProperties body =
        MassModel::load(kBoatDir, MassConfiguration::sailing).body_properties();
    sail::BodyProperties fixed = body;
    fixed.heel_scale.clear();
    const auto sideways = [](const sail::BodyProperties& b, const Mat3& r) {
        const Vec3 d = athwartships(r);
        return d.dot(b.generalised_mass(r).topLeftCorner<3, 3>() * d);
    };
    const double upright = sideways(body, Mat3::Identity());
    CHECK(upright == doctest::Approx(body.mass + body.added_mass(1, 1)));
    for (const double yaw : {0.0, 2.0}) {
        CAPTURE(yaw);
        const Mat3 r = pose_rotation(yaw, 2.0 * kDeg, 30.0 * kDeg);
        const double heeled = sideways(body, r);
        const double body_fixed = sideways(fixed, r);
        MESSAGE("sideways effective mass: upright " << upright << " kg, 30 deg heel " << heeled
                                                    << " kg, body-fixed added mass "
                                                    << body_fixed << " kg");
        // Only the heeled section's own +40% sway term separates it from upright.
        CHECK(heeled == doctest::Approx(body.mass + body.heel_scale[6][1] * body.added_mass(1, 1))
                            .epsilon(1e-3));
        CHECK(std::abs(heeled / upright - 1.0) < 0.07);
        CHECK(body_fixed / upright > 1.4);
    }
}

TEST_CASE("J/80 pure leeway at heel adds no trim moment") {
    const sail::BodyProperties body =
        MassModel::load(kBoatDir, MassConfiguration::sailing).body_properties();
    sail::BodyProperties fixed = body;
    fixed.heel_scale.clear();
    // Ideal-fluid moment about the horizontal athwartships axis at 3 m/s and `leeway`. A trimmed
    // hull has a real Munk trim moment from its trim angle, so leeway's share is the difference.
    const auto trim_moment = [](const sail::BodyProperties& b, const Mat3& r, double leeway) {
        const Vec3 forward = r.col(0);
        const Vec3 heading = Vec3(forward.x(), forward.y(), 0.0).normalized();
        const Vec3 port(-heading.y(), heading.x(), 0.0);
        const Vec3 world = 3.0 * (std::cos(leeway) * heading + std::sin(leeway) * port);
        Vec6 nu;
        nu << r.transpose() * world, Vec3::Zero();
        const Vec6 inertial =
            sail::heel_force(b, r, nu) - sail::gyroscopic(b.generalised_mass(r), nu);
        return athwartships(r).dot(inertial.tail<3>());
    };
    for (const double trim : {0.0, 1.5 * kDeg}) {
        CAPTURE(trim);
        const Mat3 r = pose_rotation(0.7, trim, 30.0 * kDeg);
        const double heeled = trim_moment(body, r, 4.0 * kDeg) - trim_moment(body, r, 0.0);
        const double body_fixed = trim_moment(fixed, r, 4.0 * kDeg) - trim_moment(fixed, r, 0.0);
        MESSAGE("trim moment from 4 deg leeway at 30 deg heel: "
                << heeled << " N*m, body-fixed added mass " << body_fixed << " N*m");
        CHECK(std::abs(heeled) < 20.0);
        CHECK(std::abs(body_fixed) > 1000.0);
    }
}

TEST_CASE("J/80 undamped free roll conserves energy with heel-dependent added mass") {
    const MassModel model = MassModel::load(kBoatDir, MassConfiguration::sailing);
    const sail::BoatHydrostatics hydro = sail::load_boat_hydrostatics(kBoatDir);
    sail::HydrostaticParams params = hydro.params(model);
    // A point-volume correction has no potential that tracks its on-off switching.
    params.corrections.clear();
    const sail::BodyProperties body = model.body_properties();
    const double g = params.gravity;

    const auto energy = [&](const sail::BodyProperties& b, const State& s) {
        Vec6 nu;
        nu << s.linear_velocity, s.angular_velocity;
        const sail::HydrostaticResult h =
            sail::compute_hydrostatics(hydro.mesh, s, 0.0, params);
        return 0.5 * nu.dot(b.generalised_mass(s.rotation()) * nu) + b.mass * g * s.position.z() -
               params.density * g * h.volume * h.centre_of_buoyancy.z();
    };
    const sail::Equilibrium upright = sail::solve_equilibrium(hydro.mesh, params, body.mass);
    sail::EquilibriumRequest request;
    request.heel = 25.0 * kDeg;
    const sail::Equilibrium released = sail::solve_equilibrium(hydro.mesh, params, body.mass, request);
    REQUIRE(upright.converged);
    REQUIRE(released.converged);

    const auto run = [&](const sail::BodyProperties& b) {
        sail::Simulation sim(b, released.pose);
        sim.add_module(std::make_unique<sail::GravityModule>(b.mass, g));
        sim.add_module(std::make_unique<sail::HydrostaticsModule>(hydro.mesh, params));
        const double e0 = energy(b, sim.state());
        const double swing = e0 - energy(b, upright.pose);
        double worst = 0.0;
        double peak_late = 0.0;
        for (int i = 0; i < 60 * 200; ++i) {
            sim.step();
            worst = std::max(worst, std::abs(energy(b, sim.state()) - e0) / swing);
            if (sim.time() > 50.0) {
                peak_late = std::max(peak_late, std::abs(sail::heel_angle(sim.state().rotation())));
            }
        }
        return std::pair{worst, peak_late};
    };
    sail::BodyProperties fixed = body;
    fixed.heel_scale.clear();
    const auto [heeled, heeled_peak] = run(body);
    const auto [body_fixed, fixed_peak] = run(fixed);
    MESSAGE("undamped roll from 25 deg over 60 s: energy error / roll energy "
            << heeled << " (body-fixed added mass " << body_fixed << "), late peak heel "
            << heeled_peak / kDeg << " deg (" << fixed_peak / kDeg << ")");
    // The heel table adds an O(dt) drift of about 1% of the roll energy a minute, a damping ratio
    // near 5e-5, against the body-fixed matrix's bounded 1% oscillation.
    CHECK(heeled < 0.025);
    CHECK(body_fixed < 0.015);
    CHECK(heeled_peak / kDeg > 23.0);
}

TEST_CASE("boat data errors name the file and the problem") {
    SUBCASE("missing file") {
        const auto dir = scratch_dossier("missing");
        std::filesystem::remove(dir / "mass.json");
        const std::string msg = load_error(dir);
        CHECK(msg.find("mass.json") != std::string::npos);
        CHECK(msg.find("cannot open") != std::string::npos);
        std::filesystem::remove_all(dir);
    }
    SUBCASE("malformed JSON") {
        const auto dir = scratch_dossier("malformed");
        write_text(dir / "mass.json", "{ \"items\": [1, 2,");
        const std::string msg = load_error(dir);
        CHECK(msg.find("mass.json") != std::string::npos);
        CHECK(msg.find("malformed JSON") != std::string::npos);
        std::filesystem::remove_all(dir);
    }
    SUBCASE("missing field") {
        const auto dir = scratch_dossier("field");
        std::string text = read_text(dir / "particulars.json");
        const auto at = text.find("\"vcgm\"");
        REQUIRE(at != std::string::npos);
        text.replace(at, 6, "\"vcgm_renamed\"");
        write_text(dir / "particulars.json", text);
        const std::string msg = load_error(dir);
        CHECK(msg.find("particulars.json") != std::string::npos);
        CHECK(msg.find("missing field 'vcgm'") != std::string::npos);
        std::filesystem::remove_all(dir);
    }
    SUBCASE("solved residual height outside its bounds") {
        const auto dir = scratch_dossier("bounds");
        std::string text = read_text(dir / "mass.json");
        const std::string bounds = "\"value\": [0.3, 1.1]";
        const auto at = text.find(bounds);
        REQUIRE(at != std::string::npos);
        text.replace(at, bounds.size(), "\"value\": [0.9, 1.1]");
        write_text(dir / "mass.json", text);
        const std::string msg = load_error(dir);
        CHECK(msg.find("hull_deck_fittings") != std::string::npos);
        CHECK(msg.find("cg_z_bounds") != std::string::npos);
        std::filesystem::remove_all(dir);
    }
}
