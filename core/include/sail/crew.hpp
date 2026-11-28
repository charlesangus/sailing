#pragma once

#include <filesystem>
#include <numbers>
#include <optional>

#include "sail/controls.hpp"
#include "sail/mass_model.hpp"
#include "sail/rigid_body.hpp"
#include "sail/wind.hpp"
#include "sail/windage.hpp"

namespace sail {

struct CrewParams {
    // Hull-frame z of the crew point mass on the centreline, seated upright.
    double centre_z = 0.0;
    // m, |y| of the rail (the deck edge less the inset) and the extra outboard of full hiking.
    double rail_y = 0.0;
    double hiking_outboard = 0.0;
    // m, height lost between the centreline and full hiking.
    double hiking_drop = 0.0;
    // rad
    double heel_threshold = 0.0;
    double heel_full = 0.0;
    // m/s of apparent wind speed.
    double light_air_aws = 0.0;
    double light_air_ramp = 0.0;
    // rad, of |AWA|.
    double downwind_awa = 0.0;
    double downwind_ramp = 0.0;
    // s, rail to rail.
    double transit_time = 0.0;
    double hiking_posture_fraction = 0.0;
    // m
    double update_min_move = 0.0;

    // |y| of full hiking.
    double hiking_y() const { return rail_y + hiking_outboard; }
    // m/s, the lateral speed limit.
    double max_speed() const { return 2.0 * hiking_y() / transit_time; }
};

// Reads crew.json, and the crew station and sitting height of `model`. Throws BoatDataError on
// a missing or malformed file or field, or values that leave the rail outside the deck.
CrewParams load_crew_params(const std::filesystem::path& boat_dir, const MassModel& model);

struct CrewPosition {
    double y = 0.0;
    double z = 0.0;
    CrewPosture posture = CrewPosture::sitting;
};

// Moves the crew point mass: toward the windward rail in proportion to heel above a threshold,
// full at heel_full, and to the centreline in light air and downwind. The windward side is the
// side the apparent wind comes over: the starboard rail (y < 0) for Tack::Starboard. Heel is
// taken by magnitude, as the windward side is known from the wind. The lateral position is
// rate-limited, so a change of windward side takes about transit_time, and z follows the lateral
// position between the centreline and hiking heights.
class CrewController {
public:
    // Throws std::invalid_argument on a non-positive transit time, a non-positive hiking
    // distance or a heel_full not above heel_threshold.
    explicit CrewController(const CrewParams& params);

    // Puts the crew on the centreline, for the start of a run.
    void reset();
    // Puts the crew at lateral position `y`, clamped to the hiking range.
    void reset(double y);

    // Advances the crew by `dt` seconds toward the target for `heel` (rad) and apparent wind
    // `wind` at the boat. Non-positive or non-finite dt does nothing.
    const CrewPosition& step(double dt, double heel, const ApparentWind& wind);

    // The lateral target, m, for the same inputs, ignoring the rate limit.
    double target_y(double heel, const ApparentWind& wind) const;

    const CrewPosition& position() const { return position_; }
    const CrewParams& params() const { return params_; }

private:
    void set_y(double y);

    CrewParams params_;
    CrewPosition position_;
};

// Who works the jib sheets through a tack or gybe. `off` leaves both sheets to the caller and the
// jib crossing with the wind, as before there was a jib crew; `auto_trim` has the crew release the
// old sheet and trim the new one; `manual` leaves the sheets to the player with the jib backing
// until the old sheet is released.
enum class JibCrewMode { off, auto_trim, manual };

struct JibCrewParams {
    // s, the new sheet from where it lies to the previous working setting. The low end of S7's 2 to
    // 3 s (docs/calibration/tack-targets.md), which brings the TWS 10 tack's new-side force and
    // thrust back closest to the measured 2.2 to 2.9 s after head to wind.
    double trim_time = 2.0;
    // s, the old sheet from fully trimmed to fully eased.
    double release_time = 0.5;
    // rad of the jib's AWA past head to wind (or dead downwind for a gybe) before the crew calls
    // the turn, so a boat stalled head to wind does not set them working the sheets back and forth.
    double deadband = 2.0 * std::numbers::pi / 180.0;
};

// The jib crew. The leeward sheet is the working one: the port sheet on starboard tack (AWA > 0).
// Its setting is remembered while no turn is under way. A turn is called when the jib's AWA
// changes sign by more than the deadband, past head to wind for a tack or past dead downwind for
// a gybe; in auto_trim the crew then eases the old sheet to 0 over release_time and brings the new
// one to the remembered setting at a constant rate that takes trim_time, both starting at once.
// Anything else moving the sheets meanwhile is added to, not overridden. Turning back before the
// crew finishes calls a new turn toward the same remembered setting.
class JibCrew {
public:
    // Throws std::invalid_argument on a non-positive or non-finite time or a negative deadband.
    explicit JibCrew(const JibCrewParams& params = {});

    void set_mode(JibCrewMode mode) { mode_ = mode; }
    JibCrewMode mode() const { return mode_; }

    // Forgets the tack and any turn under way; the next step takes the tack from the wind.
    void reset();

    // Advances by `dt` seconds for the jib's AWA `awa` (rad), working the jib sheets of `controls`
    // in auto_trim. Non-positive or non-finite dt does nothing.
    void step(double dt, double awa, Controls& controls);

    // The tack the crew is sailing; empty before the first step.
    const std::optional<Tack>& tack() const { return tack_; }
    // An auto_trim release and trim under way.
    bool turning() const { return turning_; }
    // The leeward sheet's setting from before the turn.
    double working_setting() const { return working_; }
    // Turns called since reset().
    int turns() const { return turns_; }
    const JibCrewParams& params() const { return params_; }

private:
    JibCrewParams params_;
    JibCrewMode mode_ = JibCrewMode::off;
    std::optional<Tack> tack_;
    bool turning_ = false;
    double working_ = 0.0;
    double trim_rate_ = 0.0;
    int turns_ = 0;
};

// The jib sheet that works on `tack`: the leeward one.
inline double& leeward_jib_sheet(Controls& controls, Tack tack) {
    return tack == Tack::Starboard ? controls.jib_sheet_port : controls.jib_sheet_starboard;
}

}  // namespace sail
