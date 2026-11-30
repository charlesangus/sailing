#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "common.hpp"
#include "sail/boat_sim.hpp"
#include "sail/harness/autopilot.hpp"
#include "sail/harness/autotrim.hpp"
#include "sail/simulation.hpp"
#include "sail/wind.hpp"

namespace sailcli {

namespace {

using sail::harness::PolarKind;
using sail::harness::PolarPointRequest;
using sail::harness::PolarPointResult;

constexpr const char* kUsage =
    "usage: sailsim polar --boat DIR --tws KN[,KN...] [--twa DEG[,DEG...]] [--beat] [--run]\n"
    "                     [--threads N] [--out FILE] [--max-evals N] [--max-time S]\n"
    "                     [--kp K] [--ki K] [--kd K] [--model orc|dsyhs] [--section FILE]\n"
    "                     [--hs M --tp S [--wave-dir DEG] [--wave-seed N] [--avg-time S]\n"
    "                      [--diag FILE] [--no-wave-current] [--no-crew] [--no-course-search]\n"
    "                      [--retrim-evals N] [--crew-settle S] [--crew-window S]]\n"
    "\n"
    "Steady polar of the sailing boat in flat water, by the full dynamic simulation: an autopilot\n"
    "holds each course true wind angle on starboard tack with the crew hiking, and an auto-trimmer\n"
    "searches mainsheet, jib sheet, traveler, jib car, backstay and reef for the best steady\n"
    "boat speed. Each evaluation runs until boat speed, heel and leeway settle in rolling windows;\n"
    "a point that never settles (drift, oscillation or limit cycle) is reported with settled 0\n"
    "and nan values. Prints CSV, one row per point, in the order: for each --tws, the beat, each\n"
    "--twa as given, then the run.\n"
    "\n"
    "  --boat DIR      boat dossier directory, e.g. data/boats/j80\n"
    "  --tws LIST      true wind speeds at 10 m, knots, with the ORC log wind profile below\n"
    "  --twa LIST      course true wind angles, degrees, 1..180, trimmed for boat speed (kind fixed)\n"
    "  --beat          add the TWA of best upwind VMG per TWS, searched over 30..60 degrees by golden section\n"
    "                  plus a final parabolic-vertex step, 7 trims\n"
    "  --run           add the TWA of best downwind VMG per TWS, searched over 130..178 degrees\n"
    "  --threads N     points solved in parallel, default 1; the output does not depend on it\n"
    "  --out FILE      write the CSV to FILE instead of stdout\n"
    "  --max-evals N   steady evaluations per auto-trim, default 64\n"
    "  --max-time S    simulated seconds per evaluation before it counts as unsettled, default 150\n"
    "  --kp, --ki, --kd  autopilot gains, tiller per rad, per rad*s and per rad/s of yaw rate\n"
    "  --model NAME    canoe-body resistance model, orc or dsyhs; default the dossier's\n"
    "  --section FILE  keel and rudder section table, default DIR/../../foils/naca0012.csv\n"
    "  --hs M          significant wave height, m; with --tp, a JONSWAP wind sea, default 0 (flat water)\n"
    "  --tp S          wave peak period, s; required with a non-zero --hs\n"
    "  --wave-dir DEG  bearing the waves come from, degrees clockwise from the bearing the true wind\n"
    "                  comes from, default 0: 0 is the wave train and the wind from the same side\n"
    "                  (head seas close-hauled, following seas running), 90 waves from 90 degrees\n"
    "                  clockwise of the wind (the wind's right, looking into it), 180 opposed to the wind\n"
    "  --wave-seed N   random phases of the sea, default 1; the same seed gives the same sea\n"
    "  --avg-time S    seconds averaged in waves, default 120, after a 30 s warm-up\n"
    "  --diag FILE     with --hs, write the mean force of every module over the averaging window to\n"
    "                  FILE, once in flat water and once in the sea (see below)\n"
    "  --no-wave-current  keep the sea surface but give hull and foil inflow still water\n"
    "  --no-crew       with --hs, skip the crewed sail and its columns (see below)\n"
    "  --no-course-search  with --hs, sail the crewed beat and run on the flat-water heading only\n"
    "  --retrim-evals N  with --hs, crewed re-trim runs per point, default 10; 0 keeps the flat trim\n"
    "  --crew-settle S   with --hs, seconds sailed before each course-search or re-trim window,\n"
    "                    default 30\n"
    "  --crew-window S   with --hs, seconds averaged per course-search or re-trim run, default 60\n"
    "\n"
    "Every TWA is the course's, between the true wind and the boat's track through the water\n"
    "(heading plus leeway), as the ORC and Python-VPP polars tabulate it.\n"
    "\n"
    "Columns: tws_kn, twa_deg (the course TWA held), twa_heading_deg (the heading's, settled\n"
    "mean), bsp_kn, vmg_kn (bsp along the true wind, negative downwind), heel_deg (negative to\n"
    "port), leeway_deg (positive to leeward on starboard tack), rudder_deg (positive with the tiller\n"
    "to port, so weather helm on these starboard-tack points is negative), settled, the trim\n"
    "(mainsheet, traveler, backstay, jib_sheet, jib_car, reef), evaluations, sim_time_s, and kind\n"
    "as orc_polar.csv.\n"
    "With --hs the trim is found in flat water as above. Each point is then sailed on the best trim in\n"
    "the sea, from the settled state, for 30 s of warm-up and --avg-time of averaging, and five\n"
    "columns are appended: bsp_avg_kn, bsp_max_kn, pitch_rms_deg, heel_rms_deg (both about their\n"
    "means over the window) and pitch_max_deg (largest absolute pitch, bow up or down), all nan for\n"
    "a point that did not settle in flat water. These are the frozen result: the flat-water trim,\n"
    "the autopilot holding the course TWA.\n"
    "Unless --no-crew, each point is also sailed in the sea as a crew would. The autopilot steers\n"
    "the heading TWA (not the track), starting from the flat-water settled heading TWA, so the extra\n"
    "leeway of a slower boat does not pinch it up. A beat then tries heading offsets of\n"
    "-4,+4,+8,+12 degrees (footing off), a run -8,-4,+4,+8, each sailed for --crew-settle then\n"
    "averaged over --crew-window, and keeps the best mean VMG; a --twa point keeps its heading.\n"
    "Then mainsheet, jib sheet and traveler are re-trimmed by coordinate steps (0.05 of sheet\n"
    "range, 0.1 of traveler, easing first, halved after a sweep with no gain), each step a run of\n"
    "the same length, taken when the mean boat speed (--twa) or VMG (beat, run) rises by more than\n"
    "0.005 kn, for up to --retrim-evals runs. The result is sailed for the 30 s warm-up and\n"
    "--avg-time, and thirteen columns are appended: wave_twa_deg (mean course TWA),\n"
    "wave_twa_heading_deg (the heading TWA steered), wave_bsp_avg_kn, wave_vmg_avg_kn,\n"
    "wave_bsp_max_kn, wave_pitch_rms_deg, wave_heel_rms_deg, wave_pitch_max_deg, wave_mainsheet,\n"
    "wave_traveler, wave_jib_sheet, wave_runs and wave_sim_time_s (sea runs and seconds simulated\n"
    "for the crewed sail). Every run starts from the flat-water settled state in the same sea, so\n"
    "the result is deterministic per --wave-seed. At the defaults a beat or run costs at most\n"
    "5 x 90 + 10 x 90 + 150 = 1500 s simulated, a --twa point 90 + 900 + 150 = 1140 s, on top of\n"
    "the frozen 150 s.\n"
    "Without --hs the output has no extra columns.\n"
    "The last column is tiller_load_N (N at the hand through the tiller length, signed like\n"
    "the rudder hinge moment: positive when the hand holds the tiller against a pull toward\n"
    "port, so weather helm on starboard tack reads positive), after any --hs columns.\n"
    "The --diag CSV has columns tws_kn,twa_deg,phase,module,fx_along,fy_across,fz,mx,my,mz: per point\n"
    "and phase (flat, then waves, each over an --avg-time window sailed from the settled state), one\n"
    "row per force module, then gyro (the rigid-body and added-mass Coriolis and heel terms, as a\n"
    "force on the body), total (the modules plus gyro) and inertia (the generalised mass times the\n"
    "mean acceleration, which total balances). Forces in N and moments in N*m about the CG are\n"
    "time means in the horizontal frame of the boat's heading: x along the heading, y to port, z up.\n"
    "Wall times go to stderr. The exit status is 3 when any point did not settle.\n";

struct Flags {
    bool beat = false;
    bool run = false;
    bool no_wave_current = false;
    bool no_crew = false;
    bool no_course_search = false;
};

Flags g_flags;

std::vector<double> number_list(const Options& options, std::string_view name) {
    std::vector<double> out;
    const auto text = options.get(name);
    if (!text) return out;
    std::string_view rest = *text;
    while (!rest.empty()) {
        const auto comma = rest.find(',');
        const std::string_view item = rest.substr(0, comma);
        double v = 0.0;
        const auto [ptr, ec] = std::from_chars(item.data(), item.data() + item.size(), v);
        if (item.empty() || ec != std::errc() || ptr != item.data() + item.size() ||
            !std::isfinite(v)) {
            throw UsageError("option '" + std::string(name) + "' expects numbers, got '" + *text +
                             "'");
        }
        out.push_back(v);
        if (comma == std::string_view::npos) break;
        rest = rest.substr(comma + 1);
    }
    return out;
}

int whole_number(const Options& options, std::string_view name, int fallback, int lo, int hi) {
    const double v = options.number(name, fallback);
    if (v != std::floor(v) || v < lo || v > hi) {
        throw UsageError("option '" + std::string(name) + "' must be a whole number in [" +
                         std::to_string(lo) + ", " + std::to_string(hi) + "]");
    }
    return static_cast<int>(v);
}

struct WaveSetup {
    double hs = 0.0;
    double tp = 0.0;
    double dir_deg = 0.0;
    std::uint64_t seed = 1;
    double avg_time = 120.0;
};

// The crewed sail in the sea: a course search and a re-trim, each candidate sailed for `settle`
// then averaged over `window`.
struct CrewSetup {
    bool enabled = true;
    bool course_search = true;
    int retrim_evals = 10;
    double settle = 30.0;
    double window = 60.0;
};

constexpr double kWaveWarmup = 30.0;

struct WaveStats {
    double bsp_avg = std::numeric_limits<double>::quiet_NaN();
    double bsp_max = std::numeric_limits<double>::quiet_NaN();
    double pitch_rms = std::numeric_limits<double>::quiet_NaN();
    double heel_rms = std::numeric_limits<double>::quiet_NaN();
    double pitch_max = std::numeric_limits<double>::quiet_NaN();
    double vmg_avg = std::numeric_limits<double>::quiet_NaN();
    // deg, circular mean of the course TWA.
    double twa_avg = std::numeric_limits<double>::quiet_NaN();
};

struct CrewedResult {
    WaveStats stats;
    // deg, the heading TWA steered.
    double heading_twa = std::numeric_limits<double>::quiet_NaN();
    sail::Controls trim;
    int evaluations = 0;
    double sim_time = 0.0;
};

// How the autopilot steers: to the course TWA, or to the heading's.
struct Steering {
    bool heading = false;
    double target = 0.0;
};

struct DiagRow {
    std::string phase;
    std::string module;
    std::array<double, 6> mean{};
};

// Time means of per-module wrenches in the heading frame, in the order the modules are first seen.
class DiagMeans {
public:
    void add(const char* name, const sail::Mat3& to_frame, const sail::Vec3& force,
             const sail::Vec3& moment) {
        std::array<double, 6>& sum = slot(name);
        const sail::Vec3 f = to_frame * force;
        const sail::Vec3 m = to_frame * moment;
        for (int i = 0; i < 3; ++i) {
            sum[static_cast<std::size_t>(i)] += f[i];
            sum[static_cast<std::size_t>(i) + 3] += m[i];
        }
    }
    void finish_sample() { n_ += 1.0; }
    void rows(const char* phase, std::vector<DiagRow>& out) const {
        const double total_samples = n_ > 0.0 ? n_ : 1.0;
        for (std::size_t i = 0; i < names_.size(); ++i) {
            DiagRow row{phase, names_[i], {}};
            for (std::size_t k = 0; k < 6; ++k) row.mean[k] = sums_[i][k] / total_samples;
            out.push_back(std::move(row));
        }
    }

private:
    std::array<double, 6>& slot(const char* name) {
        for (std::size_t i = 0; i < names_.size(); ++i) {
            if (names_[i] == name) return sums_[i];
        }
        names_.emplace_back(name);
        sums_.emplace_back();
        sums_.back().fill(0.0);
        return sums_.back();
    }
    std::vector<std::string> names_;
    std::vector<std::array<double, 6>> sums_;
    double n_ = 0.0;
};

// Rotates body-frame vectors into the heading frame: the world frame turned about z so x lies
// along the horizontal projection of the body x axis.
sail::Mat3 heading_frame(const sail::Mat3& r) {
    const double yaw = std::atan2(r(1, 0), r(0, 0));
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    sail::Mat3 world_to_heading;
    world_to_heading << c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0;
    return world_to_heading * r;
}

// Adds to `means`, ahead of the step, each module's wrench at `before`, and returns their sum.
sail::Wrench record_forces(sail::BoatSim& boat, const sail::State& before, double t,
                           DiagMeans& means) {
    const sail::Mat3 frame = heading_frame(before.rotation());
    sail::Wrench total;
    boat.evaluate_each(before, t, [&](const char* name, const sail::Wrench& w) {
        means.add(name, frame, w.force, w.moment);
        total += w;
    });
    return total;
}

// Adds, after the step, the integrator's inertial term in the flow the step used, its total with
// the modules' `forces`, and the generalised mass times the acceleration it produced, and counts
// the sample.
void record_inertia(const sail::Simulation& sim, const sail::State& before,
                    const sail::Wrench& forces, double dt, DiagMeans& means) {
    const sail::BodyProperties& body = sim.body();
    const sail::State& after = sim.state();
    const sail::Mat3 r = before.rotation();
    const sail::Mat3 frame = heading_frame(r);
    sail::Vec6 nu;
    nu << before.linear_velocity, before.angular_velocity;
    const sail::Vec6 gyro = sail::inertial_force(body, r, nu, sim.last_flow());
    means.add("gyro", frame, gyro.head<3>(), gyro.tail<3>());
    means.add("total", frame, forces.force + gyro.head<3>(), forces.moment + gyro.tail<3>());
    sail::Vec6 next;
    next << after.linear_velocity, after.angular_velocity;
    const sail::Vec6 inertia = (body.generalised_mass(r) * (next - nu)) / dt;
    means.add("inertia", frame, inertia.head<3>(), inertia.tail<3>());
    means.finish_sample();
}

// Sails `sails` from the flat-water settled state for `warmup` and then `avg_time` of averaging,
// in the sea or, for the --diag flat baseline, without it. Settling in flat water first matters
// because the auto-trim's settle test cannot pass in waves. The wind and sea are laid out from
// the point's TWA whatever `steer` asks, so every run of a point meets the same sea.
WaveStats sail_window(sail::BoatSim& boat, const PolarPointRequest& request,
                      const PolarPointResult& point, const WaveSetup& waves,
                      const sail::Controls& sails, Steering steer, double warmup, double avg_time,
                      bool in_sea, bool no_current, DiagMeans* diag) {
    WaveStats stats;
    if (!point.best.settled) return stats;

    constexpr double dt = sail::Simulation::kFixedDt;
    const double twa_deg = deg(point.twa);
    const double wind_from_deg = 90.0 + twa_deg;
    boat.reset();
    const auto wind = std::make_shared<const sail::LogProfileWind>(request.tws, wind_from_deg);
    boat.set_wind(wind);
    boat.set_aero(true);
    boat.thrust().set_thrust(0.0);
    sail::Controls trim = sails;
    boat.set_controls(trim);
    if (in_sea) {
        boat.set_ocean(make_wind_sea(waves.hs, waves.tp, wind_from_deg + waves.dir_deg, waves.seed));
        if (no_current) boat.set_water_current(nullptr);
    }

    const sail::harness::SailingState& warm = point.best.steady.final;
    sail::State initial = warm.state;
    initial.position.x() = 0.0;
    initial.position.y() = 0.0;
    boat.appendages().rudder().reset(warm.rudder);
    sail::harness::Autopilot pilot(request.autopilot);
    pilot.set_target(steer.target);
    pilot.reset(warm.autopilot_integral);
    boat.start(initial, warm.crew_y);
    sail::Simulation& sim = boat.simulation();

    const sail::Vec3 to = wind->sample(initial.position, 0.0);
    const double to_norm = std::hypot(to.x(), to.y());
    const double up_x = to_norm > 0.0 ? -to.x() / to_norm : 0.0;
    const double up_y = to_norm > 0.0 ? -to.y() / to_norm : 0.0;

    const auto warmup_steps = std::llround(warmup / dt);
    const auto total_steps = warmup_steps + std::llround(avg_time / dt);
    double n = 0.0, bsp_sum = 0.0, bsp_max = 0.0;
    double pitch_sum = 0.0, pitch_sq = 0.0, pitch_max = 0.0, heel_sum = 0.0, heel_sq = 0.0;
    double vmg_sum = 0.0, twa_sin = 0.0, twa_cos = 0.0;
    bool finite = true;
    for (long long step = 0; step < total_steps; ++step) {
        const sail::State& s = sim.state();
        const double yaw_rate = (s.rotation() * s.angular_velocity).z();
        const double measured = steer.heading
                                    ? sail::harness::true_wind_angle(s, *wind, sim.time())
                                    : sail::harness::course_true_wind_angle(s, *wind, sim.time());
        trim.tiller = pilot.update(dt, measured, yaw_rate);
        boat.appendages().set_controls(trim);
        const sail::State before = sim.state();
        const double t = sim.time();
        boat.step_crew(dt);
        const bool record = diag && step >= warmup_steps;
        sail::Wrench forces;
        if (record) forces = record_forces(boat, before, t, *diag);
        sim.step();
        const sail::State& after = sim.state();
        if (record) record_inertia(sim, before, forces, dt, *diag);
        const sail::Mat3 r = after.rotation();
        const sail::Vec3 v = after.world_linear_velocity();
        const double speed = std::hypot(v.x(), v.y());
        const double pitch = std::asin(std::clamp(-r(2, 0), -1.0, 1.0));
        const double heel = sail::heel_angle(r);
        if (!std::isfinite(speed) || !std::isfinite(pitch) || !std::isfinite(heel)) {
            finite = false;
            break;
        }
        if (step < warmup_steps) continue;
        n += 1.0;
        bsp_sum += speed;
        bsp_max = std::max(bsp_max, speed);
        pitch_sum += pitch;
        pitch_sq += pitch * pitch;
        pitch_max = std::max(pitch_max, std::abs(pitch));
        heel_sum += heel;
        heel_sq += heel * heel;
        vmg_sum += v.x() * up_x + v.y() * up_y;
        const double course = sail::harness::course_true_wind_angle(after, *wind, sim.time());
        twa_sin += std::sin(course);
        twa_cos += std::cos(course);
    }
    if (in_sea) boat.set_ocean(nullptr);
    if (!finite || n == 0.0) return stats;
    const auto spread = [n](double sum, double sq) {
        return std::sqrt(std::max(0.0, sq / n - (sum / n) * (sum / n)));
    };
    stats.bsp_avg = bsp_sum / n / kKnot;
    stats.bsp_max = bsp_max / kKnot;
    stats.pitch_rms = deg(spread(pitch_sum, pitch_sq));
    stats.heel_rms = deg(spread(heel_sum, heel_sq));
    stats.pitch_max = deg(pitch_max);
    stats.vmg_avg = vmg_sum / n / kKnot;
    stats.twa_avg = deg(std::atan2(twa_sin, twa_cos));
    return stats;
}

// The frozen sea run: the flat-water best trim on the flat-water course TWA. Preceded when
// `diag_rows` is set by a flat-water run of the same length.
WaveStats sail_in_waves(sail::BoatSim& boat, const PolarPointRequest& request,
                        const PolarPointResult& point, const WaveSetup& waves,
                        std::vector<DiagRow>* diag_rows) {
    const Steering course{false, point.twa};
    const sail::Controls& trim = point.best.trim;
    if (!diag_rows) {
        return sail_window(boat, request, point, waves, trim, course, kWaveWarmup, waves.avg_time,
                           true, g_flags.no_wave_current, nullptr);
    }
    DiagMeans flat;
    sail_window(boat, request, point, waves, trim, course, kWaveWarmup, waves.avg_time, false,
                false, &flat);
    DiagMeans sea;
    const WaveStats stats = sail_window(boat, request, point, waves, trim, course, kWaveWarmup,
                                        waves.avg_time, true, g_flags.no_wave_current, &sea);
    flat.rows("flat", *diag_rows);
    sea.rows("waves", *diag_rows);
    return stats;
}

// knots; -infinity when the run failed.
double crew_objective(PolarKind kind, const WaveStats& s) {
    const double v = kind == PolarKind::beat  ? s.vmg_avg
                     : kind == PolarKind::run ? -s.vmg_avg
                                              : s.bsp_avg;
    return std::isfinite(v) ? v : -std::numeric_limits<double>::infinity();
}

// Heading TWA offsets, deg, tried around the flat-water heading: footing off to windward of a
// beat, heating up and down symmetrically on a run. The flat optimum first, so it wins ties.
std::vector<double> course_offsets(PolarKind kind, bool search) {
    if (!search || kind == PolarKind::fixed) return {0.0};
    if (kind == PolarKind::beat) return {0.0, -4.0, 4.0, 8.0, 12.0};
    return {0.0, -8.0, -4.0, 4.0, 8.0};
}

// A retrim must beat the incumbent by this much, kn, to be taken, so that differences within
// the sea's noise floor do not walk the trim around.
constexpr double kRetrimMinGain = 0.005;

// Sails the point in the sea as a crew would: steering a heading TWA, not the track, so added
// drag and the leeway it brings do not pinch the bow up; picking the best of a few headings
// around the flat-water one by mean VMG (beat, run); then re-trimming mainsheet, jib sheet and
// traveler by coordinate steps, easing first, on the kind's objective averaged over the window;
// and finally sailing the result for the warm-up and --avg-time as the frozen run is. Every run
// starts from the flat-water settled state at time 0 in the same sea.
CrewedResult sail_crewed(sail::BoatSim& boat, const PolarPointRequest& request,
                         const PolarPointResult& point, const WaveSetup& waves,
                         const CrewSetup& crew) {
    CrewedResult out;
    out.trim = point.best.trim;
    if (!point.best.settled) return out;

    const auto sail_at = [&](double heading, const sail::Controls& trim, double warmup,
                             double avg) {
        out.evaluations += 1;
        out.sim_time += warmup + avg;
        return sail_window(boat, request, point, waves, trim, Steering{true, heading}, warmup, avg,
                           true, g_flags.no_wave_current, nullptr);
    };

    const double base = point.best.steady.heading_twa;
    double best_heading = base;
    sail::Controls best_trim = point.best.trim;
    best_trim.jib_sheet_starboard = best_trim.jib_sheet_port;
    double best = -std::numeric_limits<double>::infinity();

    const std::vector<double> offsets = course_offsets(point.kind, crew.course_search);
    if (offsets.size() > 1 || crew.retrim_evals > 0) {
        std::vector<double> tried;
        for (double offset : offsets) {
            const double heading = std::clamp(base + rad(offset), rad(15.0), rad(178.0));
            if (std::find(tried.begin(), tried.end(), heading) != tried.end()) continue;
            tried.push_back(heading);
            const double f =
                crew_objective(point.kind, sail_at(heading, best_trim, crew.settle, crew.window));
            if (f > best) {
                best = f;
                best_heading = heading;
            }
        }
    }

    struct Coordinate {
        double sail::Controls::*member;
        double lo;
        double hi;
        double step;
        // The direction that eases the sail.
        double ease;
    };
    std::array<Coordinate, 3> coords{{
        {&sail::Controls::mainsheet, 0.0, 1.0, 0.05, -1.0},
        {&sail::Controls::jib_sheet_port, 0.0, 1.0, 0.05, -1.0},
        {&sail::Controls::traveler, -1.0, 1.0, 0.1, 1.0},
    }};
    std::array<double, 3> first_dir{coords[0].ease, coords[1].ease, coords[2].ease};
    int left = crew.retrim_evals;
    while (left > 0 && std::isfinite(best)) {
        bool improved = false;
        for (std::size_t i = 0; i < coords.size() && left > 0; ++i) {
            const Coordinate& c = coords[i];
            for (const double dir : {first_dir[i], -first_dir[i]}) {
                if (left == 0) break;
                const double x = std::clamp(best_trim.*c.member + dir * c.step, c.lo, c.hi);
                if (x == best_trim.*c.member) continue;
                sail::Controls candidate = best_trim;
                candidate.*c.member = x;
                candidate.jib_sheet_starboard = candidate.jib_sheet_port;
                --left;
                const double f = crew_objective(
                    point.kind, sail_at(best_heading, candidate, crew.settle, crew.window));
                if (f > best + kRetrimMinGain) {
                    best = f;
                    best_trim = candidate;
                    first_dir[i] = dir;
                    improved = true;
                    break;
                }
            }
        }
        if (!improved) {
            for (Coordinate& c : coords) c.step *= 0.5;
            if (coords[0].step < 0.01) break;
        }
    }

    out.heading_twa = deg(best_heading);
    out.trim = best_trim;
    out.stats = sail_at(best_heading, best_trim, kWaveWarmup, waves.avg_time);
    return out;
}

void write_diag(std::FILE* out, const PolarPointResult& p, const std::vector<DiagRow>& rows) {
    for (const DiagRow& r : rows) {
        std::fprintf(out, "%.6g,%.4f,%s,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", p.tws / kKnot,
                     deg(p.twa), r.phase.c_str(), r.module.c_str(), r.mean[0], r.mean[1],
                     r.mean[2], r.mean[3], r.mean[4], r.mean[5]);
    }
}

void write_wave_columns(std::FILE* out, const WaveStats& w) {
    std::fprintf(out, ",%.4f,%.4f,%.4f,%.4f,%.4f", w.bsp_avg, w.bsp_max, w.pitch_rms, w.heel_rms,
                 w.pitch_max);
}

void write_crewed_columns(std::FILE* out, const CrewedResult& c) {
    const WaveStats& w = c.stats;
    std::fprintf(out, ",%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.2f",
                 w.twa_avg, c.heading_twa, w.bsp_avg, w.vmg_avg, w.bsp_max, w.pitch_rms,
                 w.heel_rms, w.pitch_max, c.trim.mainsheet, c.trim.traveler,
                 c.trim.jib_sheet_port, c.evaluations, c.sim_time);
}

void write_row(std::FILE* out, const PolarPointResult& p, const WaveStats* waves,
               const CrewedResult* crewed) {
    const sail::harness::SteadyResult& s = p.best.steady;
    const sail::Controls& t = p.best.trim;
    std::fprintf(out,
                 "%.6g,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.0f,%d,%.2f,"
                 "%s",
                 p.tws / kKnot, deg(p.twa), deg(s.heading_twa), s.bsp / kKnot, s.vmg / kKnot,
                 deg(s.heel),
                 deg(s.leeway), deg(s.rudder), s.settled ? 1 : 0, t.mainsheet, t.traveler,
                 t.backstay, t.jib_sheet_port, t.jib_car, t.reef, p.evaluations, p.sim_time,
                 sail::harness::polar_kind_name(p.kind));
    if (waves) write_wave_columns(out, *waves);
    if (crewed) write_crewed_columns(out, *crewed);
    std::fprintf(out, ",%.2f\n", s.tiller_load);
}

int polar(const Options& options) {
    const std::vector<double> tws = number_list(options, "--tws");
    const std::vector<double> twa = number_list(options, "--twa");
    if (tws.empty()) throw UsageError("--tws is required");
    for (double v : tws) {
        if (!(v > 0.0 && v <= 40.0)) throw UsageError("--tws values must be in (0, 40] kn");
    }
    for (double v : twa) {
        if (!(v >= 1.0 && v <= 180.0)) throw UsageError("--twa values must be in [1, 180] deg");
    }
    if (twa.empty() && !g_flags.beat && !g_flags.run) {
        throw UsageError("give --twa, --beat or --run");
    }
    const int threads = whole_number(options, "--threads", 1, 1, 256);
    const int max_evals = whole_number(options, "--max-evals", 64, 1, 100000);
    const double max_time = options.number("--max-time", 150.0);
    if (!(max_time >= 20.0 && max_time <= 3600.0)) {
        throw UsageError("--max-time must be in [20, 3600] s");
    }

    WaveSetup waves;
    waves.hs = options.number("--hs", 0.0);
    if (!(waves.hs >= 0.0 && waves.hs <= 20.0)) throw UsageError("--hs must be in [0, 20] m");
    const bool in_waves = waves.hs > 0.0;
    if (!in_waves && (options.get("--tp") || options.get("--wave-dir") ||
                      options.get("--wave-seed") || options.get("--avg-time"))) {
        throw UsageError("--tp, --wave-dir, --wave-seed and --avg-time need --hs");
    }
    if (in_waves) {
        if (!options.get("--tp")) throw UsageError("--tp is required with --hs");
        waves.tp = options.number("--tp", 0.0);
        if (!(waves.tp >= 1.0 && waves.tp <= 30.0)) throw UsageError("--tp must be in [1, 30] s");
        waves.dir_deg = options.number("--wave-dir", 0.0);
        waves.seed = static_cast<std::uint64_t>(whole_number(options, "--wave-seed", 1, 0, 1 << 30));
        waves.avg_time = options.number("--avg-time", 120.0);
        if (!(waves.avg_time >= 10.0 && waves.avg_time <= 3600.0)) {
            throw UsageError("--avg-time must be in [10, 3600] s");
        }
    }

    const auto diag_path = options.get("--diag");
    if (diag_path && !in_waves) throw UsageError("--diag needs --hs");
    if (g_flags.no_wave_current && !in_waves) throw UsageError("--no-wave-current needs --hs");

    CrewSetup crew;
    crew.enabled = !g_flags.no_crew;
    crew.course_search = !g_flags.no_course_search;
    if (!in_waves) {
        if (g_flags.no_crew || g_flags.no_course_search || options.get("--retrim-evals") ||
            options.get("--crew-settle") || options.get("--crew-window")) {
            throw UsageError("--no-crew, --no-course-search, --retrim-evals, --crew-settle and "
                             "--crew-window need --hs");
        }
    } else {
        crew.retrim_evals = whole_number(options, "--retrim-evals", crew.retrim_evals, 0, 1000);
        crew.settle = options.number("--crew-settle", crew.settle);
        if (!(crew.settle >= 0.0 && crew.settle <= 600.0)) {
            throw UsageError("--crew-settle must be in [0, 600] s");
        }
        crew.window = options.number("--crew-window", crew.window);
        if (!(crew.window >= 10.0 && crew.window <= 3600.0)) {
            throw UsageError("--crew-window must be in [10, 3600] s");
        }
    }
    const bool crewed_run = in_waves && crew.enabled;

    PolarPointRequest proto;
    proto.trim.max_evaluations = max_evals;
    proto.settle.max_time = max_time;
    proto.autopilot.kp = options.number("--kp", proto.autopilot.kp);
    proto.autopilot.ki = options.number("--ki", proto.autopilot.ki);
    proto.autopilot.kd = options.number("--kd", proto.autopilot.kd);

    std::vector<PolarPointRequest> points;
    for (double w : tws) {
        PolarPointRequest r = proto;
        r.tws = w * kKnot;
        if (g_flags.beat) {
            r.kind = PolarKind::beat;
            r.twa_lo = rad(30.0);
            r.twa_hi = rad(60.0);
            points.push_back(r);
        }
        for (double a : twa) {
            r.kind = PolarKind::fixed;
            r.twa = rad(a);
            points.push_back(r);
        }
        if (g_flags.run) {
            r.kind = PolarKind::run;
            r.twa_lo = rad(130.0);
            r.twa_hi = rad(178.0);
            points.push_back(r);
        }
    }

    sail::BoatSimOptions sim_options;
    sim_options.resistance = parse_resistance_model(options.get("--model"));
    std::unique_ptr<sail::BoatSim> first_boat = load_boat_sim(options, sim_options);

    std::FILE* out = stdout;
    std::unique_ptr<std::FILE, int (*)(std::FILE*)> file(nullptr, std::fclose);
    if (const auto path = options.get("--out")) {
        file.reset(std::fopen(path->c_str(), "w"));
        if (!file) throw std::runtime_error("cannot write '" + *path + "'");
        out = file.get();
    }

    std::FILE* diag_out = nullptr;
    std::unique_ptr<std::FILE, int (*)(std::FILE*)> diag_file(nullptr, std::fclose);
    if (diag_path) {
        diag_file.reset(std::fopen(diag_path->c_str(), "w"));
        if (!diag_file) throw std::runtime_error("cannot write '" + *diag_path + "'");
        diag_out = diag_file.get();
    }

    const auto wall_start = std::chrono::steady_clock::now();
    std::vector<std::optional<PolarPointResult>> results(points.size());
    std::vector<WaveStats> wave_stats(points.size());
    std::vector<CrewedResult> crewed(points.size());
    std::vector<std::vector<DiagRow>> diag_rows(points.size());
    std::atomic<std::size_t> next{0};
    std::mutex log_mutex;
    std::exception_ptr failure;
    auto worker = [&](std::unique_ptr<sail::BoatSim> boat) {
        try {
            if (!boat) boat = load_boat_sim(options, sim_options);
            for (std::size_t i = next++; i < points.size(); i = next++) {
                PolarPointResult r = sail::harness::solve_polar_point(*boat, points[i]);
                {
                    const std::lock_guard lock(log_mutex);
                    std::fprintf(stderr,
                                 "polar: tws %.4g kn twa %.2f deg %s: bsp %.3f kn, settled %d, "
                                 "%d evaluations, %.0f s simulated, %.2f s wall\n",
                                 r.tws / kKnot, deg(r.twa), sail::harness::polar_kind_name(r.kind),
                                 r.best.steady.bsp / kKnot, r.best.settled ? 1 : 0, r.evaluations,
                                 r.sim_time, r.wall_time);
                }
                if (in_waves) {
                    wave_stats[i] = sail_in_waves(*boat, points[i], r, waves,
                                                  diag_out ? &diag_rows[i] : nullptr);
                    const std::lock_guard lock(log_mutex);
                    std::fprintf(stderr, "polar: tws %.4g kn twa %.2f deg in waves: bsp %.3f kn\n",
                                 r.tws / kKnot, deg(r.twa), wave_stats[i].bsp_avg);
                }
                if (crewed_run) {
                    const auto crew_start = std::chrono::steady_clock::now();
                    crewed[i] = sail_crewed(*boat, points[i], r, waves, crew);
                    const double crew_wall = std::chrono::duration<double>(
                                                 std::chrono::steady_clock::now() - crew_start)
                                                 .count();
                    const CrewedResult& c = crewed[i];
                    const std::lock_guard lock(log_mutex);
                    std::fprintf(stderr,
                                 "polar: tws %.4g kn twa %.2f deg crewed in waves: twa %.2f deg "
                                 "(heading %.2f), bsp %.3f kn, vmg %.3f kn, %d runs, %.0f s "
                                 "simulated, %.2f s wall\n",
                                 r.tws / kKnot, deg(r.twa), c.stats.twa_avg, c.heading_twa,
                                 c.stats.bsp_avg, c.stats.vmg_avg, c.evaluations, c.sim_time,
                                 crew_wall);
                }
                results[i] = std::move(r);
            }
        } catch (...) {
            const std::lock_guard lock(log_mutex);
            if (!failure) failure = std::current_exception();
            next = points.size();
        }
    };
    const int n = std::min<int>(threads, static_cast<int>(points.size()));
    std::vector<std::thread> pool;
    for (int i = 1; i < n; ++i) pool.emplace_back(worker, nullptr);
    worker(std::move(first_boat));
    for (std::thread& t : pool) t.join();
    if (failure) std::rethrow_exception(failure);

    std::fputs(
        "tws_kn,twa_deg,twa_heading_deg,bsp_kn,vmg_kn,heel_deg,leeway_deg,rudder_deg,settled,"
        "mainsheet,traveler,backstay,jib_sheet,jib_car,reef,evaluations,sim_time_s,kind",
        out);
    if (in_waves) std::fputs(",bsp_avg_kn,bsp_max_kn,pitch_rms_deg,heel_rms_deg,pitch_max_deg", out);
    if (crewed_run) {
        std::fputs(",wave_twa_deg,wave_twa_heading_deg,wave_bsp_avg_kn,wave_vmg_avg_kn,"
                   "wave_bsp_max_kn,wave_pitch_rms_deg,wave_heel_rms_deg,wave_pitch_max_deg,"
                   "wave_mainsheet,wave_traveler,wave_jib_sheet,wave_runs,wave_sim_time_s",
                   out);
    }
    std::fputs(",tiller_load_N\n", out);
    if (diag_out) {
        std::fputs("tws_kn,twa_deg,phase,module,fx_along,fy_across,fz,mx,my,mz\n", diag_out);
        for (std::size_t i = 0; i < results.size(); ++i) write_diag(diag_out, *results[i], diag_rows[i]);
        std::fflush(diag_out);
    }
    bool all_settled = true;
    for (std::size_t i = 0; i < results.size(); ++i) {
        write_row(out, *results[i], in_waves ? &wave_stats[i] : nullptr,
                  crewed_run ? &crewed[i] : nullptr);
        all_settled = all_settled && results[i]->best.settled;
    }
    std::fflush(out);
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
    std::fprintf(stderr, "polar: %zu points, %d threads, %.2f s wall\n", points.size(), n, wall);
    return all_settled ? 0 : 3;
}

}  // namespace

int run_polar(const Args& args) {
    g_flags = {};
    Args rest;
    for (std::string_view a : args) {
        if (a == "--beat") {
            g_flags.beat = true;
        } else if (a == "--run") {
            g_flags.run = true;
        } else if (a == "--no-wave-current") {
            g_flags.no_wave_current = true;
        } else if (a == "--no-crew") {
            g_flags.no_crew = true;
        } else if (a == "--no-course-search") {
            g_flags.no_course_search = true;
        } else {
            rest.push_back(a);
        }
    }
    return guarded("polar", kUsage, polar, rest,
                   {"--boat", "--tws", "--twa", "--threads", "--out", "--max-evals", "--max-time",
                    "--kp", "--ki", "--kd", "--model", "--section", "--hs", "--tp", "--wave-dir",
                    "--wave-seed", "--avg-time", "--diag", "--retrim-evals", "--crew-settle",
                    "--crew-window"});
}

}  // namespace sailcli
