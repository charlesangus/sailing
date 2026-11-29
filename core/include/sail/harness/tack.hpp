#pragma once

#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

#include "sail/boat_sim.hpp"
#include "sail/controls.hpp"
#include "sail/harness/autopilot.hpp"
#include "sail/harness/autotrim.hpp"

namespace sail::harness {

// The beat row of a steady polar CSV (`sailsim polar` columns): m/s, rad, the trim with both jib
// sheets at the jib_sheet column.
struct PolarBeat {
    double tws = 0.0;
    double twa = 0.0;
    Controls trim;
};

// The beat at `tws` (m/s), linear in TWS between the file's beat rows and the nearest row beyond
// them, the reef from the nearer row. Throws std::runtime_error on an unreadable file or one
// without beat rows.
PolarBeat polar_beat(const std::filesystem::path& csv, double tws);

// The same for the fixed rows at course TWA `twa` (rad, to 0.01 deg), or linear in TWA between
// the nearest fixed TWAs either side, the reef from the nearer; throws on none either side.
PolarBeat polar_fixed(const std::filesystem::path& csv, double tws, double twa);

// A rudder angle at a time from helm over, rad, positive into the tack.
struct RudderKnot {
    double t = 0.0;
    double rudder = 0.0;
};

// The helm through the tack, starboard to port, in two phases, each piecewise linear in time.
// The turn runs from the entry's steady helm at helm over through `turn`, holding its last value.
// The check starts from the rudder it finds and runs through `check` to the new tack's steady
// helm (the entry's, mirrored) at `handover` after its start, where the autopilot takes over the
// port close-hauled course. With check_lead > 0 the check begins once the heading is within
// check_lead seconds, at the current yaw rate, of the new close-hauled heading; otherwise at
// check_start.
struct TackProfile {
    std::vector<RudderKnot> turn;
    std::vector<RudderKnot> check;
    double handover = 0.0;
    double check_lead = 0.0;
    double check_start = 0.0;
};

// S7 (docs/calibration/tack-targets.md) measured Fujin rudder history, times scaled by
// `time_factor` (the Froude factor 0.88 for the J/80): about 15 deg at 1.25 s and a steady ramp
// to 31 deg at 6 s; then the check, 3 s through centre to 12 deg of opposite helm, held 1 s, and
// back to the steady helm 0.75 s later. Fujin's helm began the check about 1 s before reaching
// the new heading, its rudder peak at 6 s against the heading's arrival at 7 s, so with `adaptive`
// the check leads the new heading by 1 s scaled; without, it starts at 6 s scaled as measured,
// which only suits a boat tacking through Fujin's 85 to 92 deg.
TackProfile measured_tack_profile(double time_factor = 0.88, bool adaptive = true);

struct TackRequest {
    // m/s at 10 m, and the entry's course TWA, rad, positive (starboard tack).
    double tws = 0.0;
    double twa = 0.0;
    // The sails, held through the tack; the jib sheets are worked by the auto jib crew from the
    // leeward sheet's setting. The tiller is ignored.
    Controls trim;
    AutopilotParams autopilot;
    // The steady close-hauled entry.
    SettleParams settle;
    // Autopilot time after the entry settles, before helm over, with the jib crew on.
    double lead_in = 2.0;
    TackProfile profile = measured_tack_profile();
    // rad/s: when set, the helm turns the boat at this yaw rate instead of following `profile`,
    // by a proportional-integral yaw-rate helm from the entry's steady helm, handing over to the
    // autopilot once the heading is within rate_lead seconds of this rate of the new close-hauled
    // heading.
    std::optional<double> turn_rate;
    // Tiller per rad/s of yaw-rate error, and per rad of its integral.
    double rate_gain = 3.0;
    double rate_integral_gain = 6.0;
    double rate_lead = 1.0;
    // s after helm over.
    double duration = 60.0;
    double sample_interval = 0.05;
    // rad: the new close-hauled heading is reached within this of the entry heading mirrored.
    double heading_tolerance = 3.0 * std::numbers::pi / 180.0;
};

// One sample, t from helm over. Angles rad, speeds m/s.
struct TackSample {
    double t = 0.0;
    // The heading's and the course's true wind angle, signed as true_wind_angle().
    double heading_twa = 0.0;
    double course_twa = 0.0;
    // Heading turned since helm over, positive into the tack.
    double heading_change = 0.0;
    double bsp = 0.0;
    double vmg = 0.0;
    // Positive starboard down.
    double heel = 0.0;
    // World z, positive into the tack (to starboard).
    double yaw_rate = 0.0;
    double rudder = 0.0;
    // Sail and windage force coefficients on 0.5 rho AWS^2 times total sail area, body x (thrust)
    // and y (side, positive to port), AWS at BoatSim::rig_point().
    double thrust_coefficient = 0.0;
    double side_coefficient = 0.0;
    double jib_sheet_port = 0.0;
    double jib_sheet_starboard = 0.0;
    double crew_y = 0.0;
};

constexpr double kTackNaN = std::numeric_limits<double>::quiet_NaN();

// Times are from helm over, unless noted; NaN when the event does not happen in the run.
struct TackMetrics {
    // The steady entry.
    double entry_bsp = kTackNaN;
    double entry_vmg = kTackNaN;
    double entry_heel = kTackNaN;
    double entry_heading_twa = kTackNaN;
    double entry_rudder = kTackNaN;
    // The heading passes through the true wind.
    double head_to_wind_time = kTackNaN;
    double speed_at_head_to_wind = kTackNaN;
    // First time the heading is within heading_tolerance of the new close-hauled heading.
    double duration = kTackNaN;
    // Mean over the last 5 s of the run, and the largest.
    double heading_change = kTackNaN;
    double peak_heading_change = kTackNaN;
    double course_change = kTackNaN;
    // heading_change / duration, and the largest yaw rate into the tack.
    double mean_turn_rate = kTackNaN;
    double peak_turn_rate = kTackNaN;
    double min_speed = kTackNaN;
    double min_speed_time = kTackNaN;
    // First time after the minimum that bsp is back to 90% of entry.
    double recovery_90_time = kTackNaN;
    // Largest heel to the new side after head to wind, less the entry's magnitude.
    double heel_overshoot = kTackNaN;
    // m: integral of (entry VMG - VMG) from the first sample at or after helm over to the end of
    // the run. It grows with TackRequest's duration wherever the settled VMG on the new tack
    // differs from the entry's; the targets assume the default.
    double distance_lost = kTackNaN;
    // The steady entry's coefficients, over the lead-in.
    double entry_thrust_coefficient = kTackNaN;
    double entry_side_coefficient = kTackNaN;
    // Relative to head to wind: the side force's change of sign, and the heading's angle past
    // the wind then.
    double side_zero_after_htw = kTackNaN;
    double side_zero_heading_past = kTackNaN;
    double min_thrust_coefficient = kTackNaN;
    // Total time in the first 20 s with the thrust coefficient at or below 0.05.
    double low_thrust_duration = kTackNaN;
    // Relative to head to wind: new-side side force at 90% of the entry's, thrust back to 90%.
    double side_90_after_htw = kTackNaN;
    double thrust_back_after_htw = kTackNaN;
    // Side force on the new side, fraction of the entry's, when the heading first arrives.
    double side_at_new_heading = kTackNaN;
};

struct TackResult {
    SteadyResult entry;
    bool finite = true;
    std::vector<TackSample> samples;
    TackMetrics metrics;
};

// Settles `boat` close-hauled on starboard at the request's TWA and trim (evaluate_steady), turns
// the jib crew to auto_trim with the lazy sheet eased, sails `lead_in`, then tacks to port and
// sails on to `duration`. Returns without samples when the entry does not settle.
TackResult run_tack(BoatSim& boat, const TackRequest& request);

// The metrics of a run's samples, those before helm over (t < 0) giving the entry coefficients.
TackMetrics tack_metrics(const SteadyResult& entry, const std::vector<TackSample>& samples,
                         double heading_tolerance);

}  // namespace sail::harness
