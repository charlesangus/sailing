#pragma once

#include <limits>
#include <numbers>
#include <vector>

#include "sail/boat_sim.hpp"
#include "sail/controls.hpp"
#include "sail/harness/autopilot.hpp"
#include "sail/harness/autotrim.hpp"

namespace sail::harness {

// controlled: the crew sheets the main in before the stern passes the wind and eases it out on
// the new side once the boom has crossed. crash: the mainsheet stays at the entry's trim and the
// helm turns on by the lee until the boom comes across by itself.
enum class GybeMode { controlled, crash };

const char* gybe_mode_name(GybeMode mode);

struct GybeRequest {
    // m/s at 10 m, and the entry's course TWA, rad, positive (starboard gybe), a broad reach.
    double tws = 0.0;
    double twa = 140.0 * std::numbers::pi / 180.0;
    // The sails at the entry. The jib sheets are worked by the auto jib crew from the leeward
    // sheet's setting, the mainsheet as `mode` says; the rest are held. The tiller is ignored.
    Controls trim;
    AutopilotParams autopilot;
    SettleParams settle;
    // Autopilot time after the entry settles, before helm over, with the jib crew on.
    double lead_in = 2.0;
    GybeMode mode = GybeMode::controlled;
    // rad/s: a proportional-integral yaw-rate helm from the entry's steady helm turns the boat to
    // port at this rate, handing over to the autopilot on the new course once the heading is
    // within rate_lead seconds of it at this rate and, in a crash, once the boom has crossed.
    double turn_rate = 10.0 * std::numbers::pi / 180.0;
    double rate_gain = 3.0;
    double rate_integral_gain = 6.0;
    double rate_lead = 1.0;
    // rad past dead downwind, by the lee of the old gybe, at which a crash's helm hands over even
    // though the boom has not crossed.
    double max_by_the_lee = 80.0 * std::numbers::pi / 180.0;
    // Controlled: from helm over the mainsheet goes to `sheet_in` and the traveler to
    // `traveler_in`, each at a constant rate taking sheet_in_time; once the boom passes the
    // centreline both go back to the entry's settings taking ease_time.
    double sheet_in = 1.0;
    double traveler_in = 0.0;
    double sheet_in_time = 3.0;
    double ease_time = 3.0;
    // s after helm over.
    double duration = 40.0;
    double sample_interval = 0.05;
    // rad: on the new course, within this of the entry heading mirrored.
    double heading_tolerance = 3.0 * std::numbers::pi / 180.0;
};

// One sample, t from helm over. Angles rad, speeds m/s.
struct GybeSample {
    double t = 0.0;
    double heading_twa = 0.0;
    double course_twa = 0.0;
    // The heading's angle past dead downwind, by the lee of the starboard gybe: negative on the
    // entry, 0 with the stern through the wind, positive on the new gybe.
    double by_the_lee = 0.0;
    // Heading turned since helm over, positive into the gybe (to port).
    double heading_change = 0.0;
    double bsp = 0.0;
    // Positive toward the true wind's origin, so negative downwind.
    double vmg = 0.0;
    // Positive starboard down.
    double heel = 0.0;
    // World z, positive into the gybe.
    double yaw_rate = 0.0;
    double roll_rate = 0.0;
    double rudder = 0.0;
    // BoomState: rad, rad/s relative to the hull, N m.
    double boom_swing = 0.0;
    double boom_rate = 0.0;
    double boom_hull_moment = 0.0;
    double mainsheet = 0.0;
    double jib_sheet_port = 0.0;
    double jib_sheet_starboard = 0.0;
    double crew_y = 0.0;
};

constexpr double kGybeNaN = std::numeric_limits<double>::quiet_NaN();

// Times from helm over; NaN when the event does not happen in the run.
struct GybeMetrics {
    double entry_bsp = kGybeNaN;
    double entry_vmg = kGybeNaN;
    double entry_heel = kGybeNaN;
    double entry_heading_twa = kGybeNaN;
    double entry_rudder = kGybeNaN;
    // The stern through the true wind.
    double dead_downwind_time = kGybeNaN;
    // Controlled: the mainsheet reaches sheet_in.
    double sheet_in_time = kGybeNaN;
    // First time the heading is within heading_tolerance of the new course's heading (the entry
    // heading mirrored), and the time from which it stays there to the end of the run.
    double arrival_time = kGybeNaN;
    double duration = kGybeNaN;
    // rad: mean over the last 5 s, and the largest heading past the new course's heading.
    double heading_change = kGybeNaN;
    double heading_overshoot = kGybeNaN;
    // heading_change / arrival_time, and the largest yaw rate into the gybe.
    double mean_turn_rate = kGybeNaN;
    double peak_turn_rate = kGybeNaN;
    double min_speed = kGybeNaN;
    double max_speed = kGybeNaN;
    // First time after the minimum that bsp is back to 95% of entry.
    double recovery_95_time = kGybeNaN;
    // m: integral of downwind VMG short of the entry's over the run.
    double distance_lost = kGybeNaN;
    // rad: largest |heel - steady heel|, the steady heel the entry's until the boom passes the
    // centreline and the entry's mirrored after; and the heel at each side's extreme.
    double heel_excursion = kGybeNaN;
    double heel_min = kGybeNaN;
    double heel_max = kGybeNaN;
    double peak_roll_rate = kGybeNaN;
    // The boom, per fixed step: the last time held at its old side's limit before passing the
    // centreline, the centreline crossing, and arrival at the new side's limit; |rate| at the
    // centreline and the largest |rate| and |hull_moment| after helm over.
    double boom_leave_time = kGybeNaN;
    double boom_centre_time = kGybeNaN;
    double boom_arrive_time = kGybeNaN;
    double boom_time_across = kGybeNaN;
    double boom_centre_rate = kGybeNaN;
    double boom_peak_rate = kGybeNaN;
    double boom_peak_hull_moment = kGybeNaN;
    // rad: the boom's swing at the entry and at the end.
    double boom_start_swing = kGybeNaN;
    double boom_end_swing = kGybeNaN;
    // rad: the heading's angle by the lee when the boom crossed the centreline.
    double boom_centre_by_the_lee = kGybeNaN;
};

struct GybeResult {
    SteadyResult entry;
    bool finite = true;
    std::vector<GybeSample> samples;
    GybeMetrics metrics;
};

// Settles `boat` on a starboard broad reach at the request's TWA and trim (evaluate_steady), turns
// the jib crew to auto_trim with the lazy sheet eased, sails `lead_in`, then gybes onto the port
// broad reach at the same TWA and sails on to `duration`. Returns without samples when the entry
// does not settle.
GybeResult run_gybe(BoatSim& boat, const GybeRequest& request);

}  // namespace sail::harness
