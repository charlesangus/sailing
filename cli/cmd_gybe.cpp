#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "sail/boat_sim.hpp"
#include "sail/harness/gybe.hpp"
#include "sail/harness/tack.hpp"

namespace sailcli {

namespace {

using sail::harness::GybeMetrics;
using sail::harness::GybeMode;

constexpr const char* kUsage =
    "usage: sailsim gybe --boat DIR --tws KN [--mode controlled|crash] [--twa DEG] [--rate DEG_S]\n"
    "                    [--sheet-in X] [--sheet-in-time S] [--ease-time S] [--duration S]\n"
    "                    [--polar FILE] [--series FILE] [--model orc|dsyhs] [--section FILE]\n"
    "\n"
    "One gybe, starboard to port, in flat water and the ORC log wind profile. The boat settles on a\n"
    "starboard broad reach under the autopilot at --twa and the trim of the polar file's fixed rows\n"
    "there, linear in TWS and in TWA between the rows either side, with the crew hiking. The jib crew then goes to\n"
    "auto_trim with the lazy sheet slack, and after 2 s the helm bears away through dead downwind\n"
    "by a yaw-rate helm at --rate, handing over to the autopilot on the port broad reach at the\n"
    "same TWA. Traveler, backstay and jib car are held.\n"
    "  controlled  from helm over the crew sheets the main in to --sheet-in and centres the\n"
    "              traveler, both over --sheet-in-time, and once the boom passes the centreline\n"
    "              takes both back to the entry settings over --ease-time; the helm hands over as\n"
    "              it nears the new course\n"
    "  crash       the mainsheet stays eased; the helm turns on by the lee until the boom comes\n"
    "              across by itself (or 80 deg by the lee), then hands over\n"
    "Prints the gybe metrics, with the docs/calibration/tack-targets.md gybe bands (all\n"
    "assumption) at TWS 6, 10, 16.\n"
    "\n"
    "  --boat DIR          boat dossier directory, e.g. data/boats/j80\n"
    "  --tws KN            true wind speed at 10 m, knots\n"
    "  --mode NAME         controlled (default) or crash\n"
    "  --twa DEG           entry course TWA, linear between the polar file's fixed rows, default 140\n"
    "  --rate DEG_S        helm turn rate, default 10 controlled, 14 crash\n"
    "  --sheet-in X        controlled: mainsheet setting to sheet in to, default 1\n"
    "  --sheet-in-time S   controlled: mainsheet in, default 3\n"
    "  --ease-time S       controlled: mainsheet out on the new side, default 3\n"
    "  --duration S        seconds after helm over, default 40\n"
    "  --polar FILE        steady polar CSV, default DIR/sim_polar.csv\n"
    "  --series FILE       also write the time series as CSV\n"
    "  --model NAME        canoe-body resistance model, orc or dsyhs; default the dossier's\n"
    "  --section FILE      keel and rudder section table, default DIR/../../foils/naca0012.csv\n"
    "\n"
    "By the lee is the heading's angle past dead downwind from the starboard gybe. Arrival is the\n"
    "heading first within 3 deg of the entry heading mirrored; duration is from helm over until it\n"
    "stays there. Boom times are per step: leave is the last instant on the old side's sheet or\n"
    "stop before the centreline, arrive the first on the new side's. Heel excursion is the largest\n"
    "|heel - steady heel|, the steady heel mirrored once the boom passes the centreline. Distance\n"
    "lost is the integral of entry downwind VMG less downwind VMG.\n"
    "Exit status 1 when the entry does not settle or the run goes non-finite.\n";

struct Band {
    double lo;
    double hi;
};

// docs/calibration/tack-targets.md gybe table, columns TWS 6, 10, 16.
struct TargetColumn {
    double tws_kn;
    Band duration, heading, mean_rate, min_speed, recovery, lengths, boom_rate, heel;
};

constexpr TargetColumn kTargets[] = {
    {6, {6, 10}, {70, 100}, {8, 14}, {80, 92}, {6, 14}, {0.2, 0.8}, {20, 60}, {2, 4}},
    {10, {5, 8}, {70, 100}, {10, 18}, {82, 94}, {5, 12}, {0.2, 0.8}, {30, 90}, {3, 7}},
    {16, {4, 7}, {70, 100}, {12, 22}, {80, 92}, {5, 12}, {0.2, 0.8}, {40, 120}, {5, 12}},
};

const TargetColumn* targets_for(double tws_kn) {
    for (const TargetColumn& c : kTargets) {
        if (std::abs(c.tws_kn - tws_kn) < 1e-6) return &c;
    }
    return nullptr;
}

void row(const char* name, double value, const char* unit, const Band* band) {
    if (band) {
        const bool in = std::isfinite(value) && value >= band->lo && value <= band->hi;
        std::printf("  %-40s %9.2f %-6s %6.3g to %-6.3g %s\n", name, value, unit, band->lo,
                    band->hi, in ? "ok" : "OUT");
    } else {
        std::printf("  %-40s %9.2f %s\n", name, value, unit);
    }
}

void write_series(const std::string& path, const std::vector<sail::harness::GybeSample>& s) {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot write '" + path + "'");
    std::fputs("t_s,heading_twa_deg,course_twa_deg,by_the_lee_deg,heading_change_deg,bsp_kn,"
               "vmg_kn,heel_deg,yaw_rate_deg_s,roll_rate_deg_s,rudder_deg,boom_swing_deg,"
               "boom_rate_deg_s,boom_hull_moment_Nm,mainsheet,jib_sheet_port,jib_sheet_starboard,"
               "crew_y_m\n",
               f);
    for (const auto& p : s) {
        std::fprintf(f,
                     "%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.4f,"
                     "%.4f,%.4f,%.4f\n",
                     p.t, deg(p.heading_twa), deg(p.course_twa), deg(p.by_the_lee),
                     deg(p.heading_change), p.bsp / kKnot, p.vmg / kKnot, deg(p.heel),
                     deg(p.yaw_rate), deg(p.roll_rate), deg(p.rudder), deg(p.boom_swing),
                     deg(p.boom_rate), p.boom_hull_moment, p.mainsheet, p.jib_sheet_port,
                     p.jib_sheet_starboard, p.crew_y);
    }
    std::fclose(f);
}

int gybe(const Options& options) {
    if (!options.get("--tws")) throw UsageError("--tws is required");
    const double tws_kn = options.number("--tws", 0.0);
    if (!(tws_kn > 0.0 && tws_kn <= 30.0)) throw UsageError("--tws must be in (0, 30] kn");
    const std::string mode_name = options.get("--mode").value_or("controlled");
    if (mode_name != "controlled" && mode_name != "crash") {
        throw UsageError("--mode must be controlled or crash");
    }
    const GybeMode mode = mode_name == "crash" ? GybeMode::crash : GybeMode::controlled;
    const double twa_deg = options.number("--twa", 140.0);
    if (!(twa_deg >= 120.0 && twa_deg <= 170.0)) throw UsageError("--twa must be in [120, 170]");
    const double rate_deg = options.number("--rate", mode == GybeMode::crash ? 14.0 : 10.0);
    if (!(rate_deg >= 3.0 && rate_deg <= 40.0)) throw UsageError("--rate must be in [3, 40] deg/s");
    const double sheet_in_time = options.number("--sheet-in-time", 3.0);
    const double ease_time = options.number("--ease-time", 3.0);
    const double sheet_in = options.number("--sheet-in", 1.0);
    if (!(sheet_in >= 0.0 && sheet_in <= 1.0)) throw UsageError("--sheet-in must be in [0, 1]");
    if (!(sheet_in_time >= 0.2 && sheet_in_time <= 20.0) ||
        !(ease_time >= 0.2 && ease_time <= 20.0)) {
        throw UsageError("--sheet-in-time and --ease-time must be in [0.2, 20] s");
    }
    const double duration = options.number("--duration", 40.0);
    if (!(duration >= 15.0 && duration <= 600.0)) throw UsageError("--duration must be in [15, 600]");

    sail::BoatSimOptions sim_options;
    sim_options.resistance = parse_resistance_model(options.get("--model"));
    const auto boat = load_boat_sim(options, sim_options);
    const std::filesystem::path boat_dir = boat->mass_model().data().directory;
    const std::filesystem::path polar_path =
        options.get("--polar") ? std::filesystem::path(*options.get("--polar"))
                               : boat_dir / "sim_polar.csv";
    const sail::harness::PolarBeat point =
        sail::harness::polar_fixed(polar_path, tws_kn * kKnot, rad(twa_deg));

    sail::harness::GybeRequest request;
    request.tws = tws_kn * kKnot;
    request.twa = point.twa;
    request.trim = point.trim;
    request.mode = mode;
    request.turn_rate = rad(rate_deg);
    request.sheet_in_time = sheet_in_time;
    request.ease_time = ease_time;
    request.sheet_in = sheet_in;
    request.duration = duration;
    const sail::harness::GybeResult result = sail::harness::run_gybe(*boat, request);
    if (!result.entry.settled) {
        std::fprintf(stderr, "gybe: the broad-reach entry did not settle in %.0f s\n",
                     result.entry.time);
        return 1;
    }
    if (const auto path = options.get("--series")) write_series(*path, result.samples);

    const GybeMetrics& m = result.metrics;
    const double loa = read_loa(boat_dir).value_or(8.0);
    const TargetColumn* t = targets_for(tws_kn);
    const auto band = [t](Band TargetColumn::*b) { return t ? &(t->*b) : nullptr; };
    const double entry = m.entry_bsp;

    std::printf("gybe: TWS %.3g kn, course TWA %.2f deg, entry %.3f kn, VMG %.3f kn, heel %.1f deg, "
                "rudder %.1f deg, heading TWA %.2f deg\n",
                tws_kn, deg(point.twa), entry / kKnot, m.entry_vmg / kKnot, deg(m.entry_heel),
                deg(m.entry_rudder), deg(m.entry_heading_twa));
    std::printf("mode %s: yaw-rate helm at %.1f deg/s, mainsheet %.3f", mode_name.c_str(),
                rate_deg, request.trim.mainsheet);
    if (mode == GybeMode::controlled) {
        std::printf(" -> %.2f and traveler %.2f -> %.2f over %.1f s, eased back over %.1f s",
                    request.sheet_in, request.trim.traveler, request.traveler_in, sheet_in_time,
                    ease_time);
    }
    std::printf("%s\n", result.finite ? "" : "  (NON-FINITE)");
    std::printf("  %-40s %9s %-6s %-16s\n", "metric", "value", "unit", "target (assumption)");
    row("gybe duration (settled)", m.duration, "s", band(&TargetColumn::duration));
    row("  arrival on new course", m.arrival_time, "s", nullptr);
    row("  stern through the wind at", m.dead_downwind_time, "s", nullptr);
    if (mode == GybeMode::controlled) row("  main fully in at", m.sheet_in_time, "s", nullptr);
    row("heading change (settled)", deg(m.heading_change), "deg", band(&TargetColumn::heading));
    row("heading overshoot", deg(m.heading_overshoot), "deg", nullptr);
    row("mean turn rate", deg(m.mean_turn_rate), "deg/s", band(&TargetColumn::mean_rate));
    row("  peak turn rate", deg(m.peak_turn_rate), "deg/s", nullptr);
    row("minimum speed", 100.0 * m.min_speed / entry, "%", band(&TargetColumn::min_speed));
    row("maximum speed", 100.0 * m.max_speed / entry, "%", nullptr);
    row("time to 95% of entry speed", m.recovery_95_time, "s", band(&TargetColumn::recovery));
    row("distance lost downwind", m.distance_lost / loa, "BL", band(&TargetColumn::lengths));
    row("boom rate through centreline", deg(m.boom_centre_rate), "deg/s",
        band(&TargetColumn::boom_rate));
    row("  peak boom rate", deg(m.boom_peak_rate), "deg/s", nullptr);
    row("  boom time across", m.boom_time_across, "s", nullptr);
    row("  boom swing, entry", deg(m.boom_start_swing), "deg", nullptr);
    row("  boom swing, end", deg(m.boom_end_swing), "deg", nullptr);
    row("  boom at centreline, by the lee", deg(m.boom_centre_by_the_lee), "deg", nullptr);
    row("  peak boom hull moment", m.boom_peak_hull_moment, "N m", nullptr);
    row("heel excursion", deg(m.heel_excursion), "deg", band(&TargetColumn::heel));
    row("  heel range, min", deg(m.heel_min), "deg", nullptr);
    row("  heel range, max", deg(m.heel_max), "deg", nullptr);
    row("  peak roll rate", deg(m.peak_roll_rate), "deg/s", nullptr);
    return result.finite ? 0 : 1;
}

}  // namespace

int run_gybe(const Args& args) {
    return guarded("gybe", kUsage, gybe, args,
                   {"--boat", "--tws", "--mode", "--twa", "--rate", "--sheet-in",
                    "--sheet-in-time", "--ease-time", "--duration", "--polar", "--series", "--model", "--section"});
}

}  // namespace sailcli
