#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "common.hpp"
#include "sail/boat_sim.hpp"
#include "sail/harness/tack.hpp"

namespace sailcli {

namespace {

using sail::harness::TackMetrics;

constexpr const char* kUsage =
    "usage: sailsim tack --boat DIR --tws KN [--profile measured|scripted] [--rate DEG_S]\n"
    "                    [--time-factor F] [--duration S] [--polar FILE] [--series FILE]\n"
    "                    [--model orc|dsyhs] [--section FILE]\n"
    "\n"
    "One tack, starboard to port, in flat water and the ORC log wind profile. The boat settles\n"
    "close-hauled on starboard under the autopilot at the beat TWA and trim of the polar file,\n"
    "linearly interpolated in TWS, with the crew hiking. The jib crew then goes to auto_trim with\n"
    "the lazy sheet slack, and after 2 s the helm goes over. Mainsheet, traveler (which is\n"
    "relative to the main's side, so it re-centres to the new side by itself), backstay and jib\n"
    "car are held; just after head to wind, once the wind at the rig is 2 deg across, the crew\n"
    "releases the old jib sheet and trims the new one to the old setting. Once the helm's profile\n"
    "ends the autopilot holds the port close-hauled course.\n"
    "Prints the tack metrics, with the docs/calibration/tack-targets.md bands at TWS 6, 10, 16.\n"
    "\n"
    "  --boat DIR        boat dossier directory, e.g. data/boats/j80\n"
    "  --tws KN          true wind speed at 10 m, knots\n"
    "  --profile NAME    measured (default): the S7 rudder history, times scaled by --time-factor,\n"
    "                    its check (the reversal to opposite helm) begun 1 s scaled before the new\n"
    "                    heading at the yaw rate then, as S7's helm did; scripted: the same with\n"
    "                    the check at its measured time, 6 s scaled, whatever the heading\n"
    "  --rate DEG_S      instead of the profile, a yaw-rate helm at this turn rate\n"
    "  --time-factor F   the profile's time scale, default 0.88 (Froude, Fujin to J/80)\n"
    "  --duration S      seconds after helm over, default 60\n"
    "  --polar FILE      steady polar CSV, default DIR/sim_polar.csv\n"
    "  --series FILE     also write the time series as CSV\n"
    "  --model NAME      canoe-body resistance model, orc or dsyhs; default the dossier's\n"
    "  --section FILE    keel and rudder section table, default DIR/../../foils/naca0012.csv\n"
    "\n"
    "Head to wind is the heading through the true wind. Duration runs from helm over to the\n"
    "heading within 3 deg of the entry heading mirrored. Heading change is the settled change\n"
    "(mean of the last 5 s). Distance lost is the integral of entry VMG less VMG from helm over\n"
    "to the end of the run, so it depends on --duration; the targets assume the default.\n"
    "Exit status 1 when the entry does not settle or the run goes non-finite.\n";

struct Band {
    double lo;
    double hi;
};

// A copy of the target table in docs/calibration/tack-targets.md, columns TWS 6, 10, 16. The doc
// is the source: change both together.
struct TargetColumn {
    double tws_kn;
    Band duration, heading, mean_rate, peak_rate, min_speed, recovery, lengths, heel, htw_speed;
};

constexpr TargetColumn kTargets[] = {
    {6, {8, 12}, {80, 95}, {8, 12}, {13, 19}, {66, 76}, {14, 30}, {0.3, 1.6}, {0, 3}, {78, 88}},
    {10, {6, 10}, {85, 95}, {9, 14}, {15, 21}, {68, 80}, {11, 30}, {0.2, 1.3}, {0, 4}, {80, 90}},
    {16, {5.5, 8.5}, {80, 95}, {12, 16}, {16, 22}, {73, 82}, {10, 25}, {0.2, 1.3}, {0, 6}, {82, 90}},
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
        std::printf("  %-40s %9.2f %-6s %6.2g to %-6.3g %s\n", name, value, unit, band->lo,
                    band->hi, in ? "ok" : "OUT");
    } else {
        std::printf("  %-40s %9.2f %s\n", name, value, unit);
    }
}

void write_series(const std::string& path, const std::vector<sail::harness::TackSample>& s) {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot write '" + path + "'");
    std::fputs("t_s,heading_twa_deg,course_twa_deg,heading_change_deg,bsp_kn,vmg_kn,heel_deg,"
               "yaw_rate_deg_s,rudder_deg,thrust_coef,side_coef,jib_sheet_port,"
               "jib_sheet_starboard,crew_y_m\n",
               f);
    for (const auto& p : s) {
        std::fprintf(f, "%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                     p.t, deg(p.heading_twa), deg(p.course_twa), deg(p.heading_change),
                     p.bsp / kKnot, p.vmg / kKnot, deg(p.heel), deg(p.yaw_rate), deg(p.rudder),
                     p.thrust_coefficient, p.side_coefficient, p.jib_sheet_port,
                     p.jib_sheet_starboard, p.crew_y);
    }
    std::fclose(f);
}

int tack(const Options& options) {
    const auto tws_text = options.get("--tws");
    if (!tws_text) throw UsageError("--tws is required");
    const double tws_kn = options.number("--tws", 0.0);
    if (!(tws_kn > 0.0 && tws_kn <= 30.0)) throw UsageError("--tws must be in (0, 30] kn");
    const double duration = options.number("--duration", 60.0);
    if (!(duration >= 20.0 && duration <= 600.0)) throw UsageError("--duration must be in [20, 600]");
    const double time_factor = options.number("--time-factor", 0.88);
    if (!(time_factor >= 0.3 && time_factor <= 3.0)) {
        throw UsageError("--time-factor must be in [0.3, 3]");
    }
    const std::string profile = options.get("--profile").value_or("measured");
    if (profile != "measured" && profile != "scripted") {
        throw UsageError("--profile must be measured or scripted");
    }
    if (options.get("--profile") && options.get("--rate")) {
        throw UsageError("give --profile or --rate, not both");
    }

    sail::BoatSimOptions sim_options;
    sim_options.resistance = parse_resistance_model(options.get("--model"));
    const auto boat = load_boat_sim(options, sim_options);
    const std::filesystem::path boat_dir = boat->mass_model().data().directory;
    const std::filesystem::path polar_path =
        options.get("--polar") ? std::filesystem::path(*options.get("--polar"))
                               : boat_dir / "sim_polar.csv";
    const sail::harness::PolarBeat beat = sail::harness::polar_beat(polar_path, tws_kn * kKnot);

    sail::harness::TackRequest request;
    request.tws = tws_kn * kKnot;
    request.twa = beat.twa;
    request.trim = beat.trim;
    request.duration = duration;
    request.profile = sail::harness::measured_tack_profile(time_factor, profile == "measured");
    if (options.get("--rate")) {
        const double r = options.number("--rate", 0.0);
        if (!(r >= 3.0 && r <= 40.0)) throw UsageError("--rate must be in [3, 40] deg/s");
        request.turn_rate = rad(r);
    }
    const sail::harness::TackResult result = sail::harness::run_tack(*boat, request);
    if (!result.entry.settled) {
        std::fprintf(stderr, "tack: the close-hauled entry did not settle in %.0f s\n",
                     result.entry.time);
        return 1;
    }
    if (const auto path = options.get("--series")) write_series(*path, result.samples);

    const TackMetrics& m = result.metrics;
    const double loa = read_loa(boat_dir).value_or(8.0);
    const TargetColumn* t = targets_for(tws_kn);
    const auto band = [t](Band TargetColumn::*b) { return t ? &(t->*b) : nullptr; };
    const double entry = m.entry_bsp;

    std::printf("tack: TWS %.3g kn, course TWA %.2f deg, entry %.3f kn, VMG %.3f kn, heel %.1f deg, "
                "rudder %.1f deg, heading TWA %.2f deg\n",
                tws_kn, deg(beat.twa), entry / kKnot, m.entry_vmg / kKnot, deg(m.entry_heel),
                deg(m.entry_rudder), deg(m.entry_heading_twa));
    if (request.turn_rate) {
        std::printf("helm: yaw-rate helm at %.1f deg/s\n", deg(*request.turn_rate));
    } else {
        std::printf("helm: %s S7 profile, time factor %.2f\n", profile.c_str(), time_factor);
    }
    std::printf("  %-40s %9s %-6s %-16s\n", "metric", "value", "unit", "target");
    row("tack duration", m.duration, "s", band(&TargetColumn::duration));
    row("heading change (settled)", deg(m.heading_change), "deg", band(&TargetColumn::heading));
    row("  peak heading change", deg(m.peak_heading_change), "deg", nullptr);
    row("  course change (settled)", deg(m.course_change), "deg", nullptr);
    row("mean turn rate", deg(m.mean_turn_rate), "deg/s", band(&TargetColumn::mean_rate));
    row("peak turn rate", deg(m.peak_turn_rate), "deg/s", band(&TargetColumn::peak_rate));
    row("minimum speed", 100.0 * m.min_speed / entry, "%", band(&TargetColumn::min_speed));
    row("  at", m.min_speed_time, "s", nullptr);
    row("speed at head to wind", 100.0 * m.speed_at_head_to_wind / entry, "%",
        band(&TargetColumn::htw_speed));
    row("  head to wind at", m.head_to_wind_time, "s", nullptr);
    row("time to 90% of entry speed", m.recovery_90_time, "s", band(&TargetColumn::recovery));
    row("heel overshoot", deg(m.heel_overshoot), "deg", band(&TargetColumn::heel));
    row("distance lost", m.distance_lost / loa, "BL", band(&TargetColumn::lengths));
    row("  in metres", m.distance_lost, "m", nullptr);
    const Band b_zero{0.2, 0.5}, b_past{5, 15}, b_xmin{-0.15, -0.05}, b_low{1.9, 2.6},
        b_y90{2.2, 2.9}, b_xback{1.8, 2.9}, b_ynew{50, 100};
    const bool gates = std::abs(tws_kn - 10.0) < 1e-6;
    std::printf("sail force (entry X' %.3f, Y' %.3f on total sail area)%s\n",
                m.entry_thrust_coefficient, m.entry_side_coefficient,
                gates ? ", TWS 10 gates" : "");
    row("side force zero after head to wind", m.side_zero_after_htw, "s", gates ? &b_zero : nullptr);
    row("  heading past head to wind then", deg(m.side_zero_heading_past), "deg",
        gates ? &b_past : nullptr);
    row("thrust coefficient minimum", m.min_thrust_coefficient, "-", gates ? &b_xmin : nullptr);
    row("time with thrust coefficient <= 0.05", m.low_thrust_duration, "s", gates ? &b_low : nullptr);
    row("new side force 90% after head to wind", m.side_90_after_htw, "s", gates ? &b_y90 : nullptr);
    row("thrust back to 90% after head to wind", m.thrust_back_after_htw, "s",
        gates ? &b_xback : nullptr);
    row("side force at new heading", 100.0 * m.side_at_new_heading, "%", gates ? &b_ynew : nullptr);
    return result.finite ? 0 : 1;
}

}  // namespace

int run_tack(const Args& args) {
    return guarded("tack", kUsage, tack, args,
                   {"--boat", "--tws", "--profile", "--rate", "--time-factor", "--duration",
                    "--polar", "--series", "--model", "--section"});
}

}  // namespace sailcli
