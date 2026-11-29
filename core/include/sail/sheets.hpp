#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "sail/controls.hpp"
#include "sail/rigid_body.hpp"
#include "sail/sails.hpp"
#include "sail/simulation.hpp"
#include "sail/wind.hpp"

namespace sail {

// A sail swinging about its luff as a rigid body, and the sheet that stops it. The swing is the
// rotation about the luff, positive taking the clew to port (body +y); at zero swing the sail
// lies in the centreplane. Any frame will do as long as the lead is given in the same one.
class SheetGeometry {
public:
    // `tack` and `head` set the luff axis, `sheet_point` is where the sheet attaches (the boom
    // strop for a main, the clew for a jib). Throws std::invalid_argument on a zero luff or a
    // clew or sheet point on the luff axis.
    SheetGeometry(const Vec3& tack, const Vec3& head, const Vec3& clew, const Vec3& sheet_point);

    Vec3 clew(double swing) const;
    Vec3 sheet_point(double swing) const;
    // Any point carried round the luff by `swing` from where it lies at zero swing.
    Vec3 rotated(const Vec3& point, double swing) const;
    const Vec3& tack() const { return tack_; }
    // Unit, along the luff, oriented so a positive swing takes the clew to port.
    const Vec3& axis() const { return axis_; }
    // rad: the tack-to-clew chord's angle in the body xy plane from dead aft, positive with the
    // clew to port, the angle SailTrim::angle_of_attack is measured from.
    double chord_angle(double swing) const;
    // The swing in [0, pi] whose chord_angle() is `angle` (clamped to [0, pi]).
    double swing_for_chord_angle(double angle) const;
    // The same for either side: the swing in [-pi, pi] whose chord_angle() is `angle`.
    double signed_swing_for_chord_angle(double angle) const;

    // m, straight from the sheet point to `lead`.
    double sheet_length(double swing, const Vec3& lead) const;
    // The swing, in (-pi, pi], that brings the sheet point nearest `lead`: the sheet two-blocked.
    double nearest_swing(const Vec3& lead) const;
    // The largest swing in [nearest_swing, nearest_swing + pi], capped at pi, to which a sheet of
    // `length` from `lead` lets the sail go to port: where the sheet comes taut. nearest_swing()
    // for a sheet shorter than the nearest distance.
    double limit_swing(const Vec3& lead, double length) const;

private:
    Vec3 tack_;
    Vec3 axis_;
    Vec3 clew_;
    Vec3 sheet_point_;
};

// One sheeted sail, hull frame.
struct SheetedSailParams {
    // The SailSet sail it trims.
    std::string sail;
    Vec3 tack = Vec3::Zero();
    Vec3 head = Vec3::Zero();
    Vec3 clew = Vec3::Zero();
    Vec3 sheet_point = Vec3::Zero();
    // rad, chord angle off the centreline at which the sail stops: the main's boom against the
    // shrouds, the jib's sheet run out. It also fixes the sheet's longest length.
    double max_angle = 1.0;
    // ORC flat with the backstay fully on; slack it is 1.
    double flat_at_full_backstay = 1.0;
    // Area once reefed over the area at full hoist; 1 for a sail that does not reef.
    double reefed_area_fraction = 1.0;
};

struct SheetParams {
    // Mainsheet from the boom strop (sheet_point) to the traveler car.
    SheetedSailParams main;
    Vec3 traveler_centre = Vec3::Zero();
    // m, the car's travel across the boat, centred on traveler_centre.
    double traveler_span = 0.0;
    // m/s, the most the car moves along its track toward the traveler setting in a second; 0 puts
    // it there at once.
    double traveler_speed = 0.0;

    // Jib sheet from the clew (sheet_point) through the car block on the jib track. The track is
    // given on the port side and mirrored for starboard.
    SheetedSailParams jib;
    Vec3 jib_track_forward = Vec3::Zero();
    Vec3 jib_track_aft = Vec3::Zero();
    // Factor on the jib's flat with the car fully aft, which opens the leech; fully forward it is
    // 1.
    double jib_flat_with_car_aft = 1.0;

    // s, from full hoist to reefed and back.
    double reef_transition_time = 10.0;

    // kg m^2, the boom and mainsail about the mast, with the air the sail carries as it swings.
    // 0 places the main kinematically, as with no time step.
    double main_swing_inertia = 0.0;
    // s, the time constant with which the jib's chord angle follows its sheeted angle; 0 places
    // it at once.
    double jib_swing_time = 0.0;
};

// Reads sheets.json, the sail corners and sheeting hardware of sails.json (main tack, head,
// clew, sheet_point_on_boom, traveler_centre and traveler_span; jib tack, head, clew,
// track_fwd_end and track_aft_end) and the hull_hydro.json transform to the hull frame, from a
// boat dossier directory. main_swing_inertia is boom_mass boom_length^2 / 3 (a uniform spar on
// the gooseneck) + sail_mass LP^2 / 6 (a uniform triangle with its luff on the mast, LP the
// clew's distance from the luff) + air_added_inertia. Throws BoatDataError on a missing or malformed file or field or a
// value out of range.
SheetParams load_sheet_params(const std::filesystem::path& boat_dir);

// The reef's progress from full hoist (0) to reefed (1). It follows the command at no more than
// 1 / transition_time per second, by step(dt), and lands on it exactly once within reach.
class ReefActuator {
public:
    // Throws std::invalid_argument unless transition_time is positive and finite.
    explicit ReefActuator(double transition_time);

    void set_command(const Controls& controls) { command_ = clamped(controls).reef; }
    // Non-positive or non-finite dt does nothing.
    void step(double dt);
    // Puts the reef at `reefed` (0 or 1, rounded as Controls::reef) and commands it to stay.
    void reset(double reefed);

    // Linear in time.
    double progress() const { return progress_; }
    // The fraction of the reefed area change made: smoothstep(progress), so the area starts and
    // finishes moving gently.
    double depth() const;
    double command() const { return command_; }
    double transition_time() const { return transition_time_; }

private:
    double transition_time_;
    double progress_ = 0.0;
    double command_ = 0.0;
};

// What the latest update found for one sail.
struct SheetedSailState {
    // At the sail's centre of effort.
    ApparentWind wind;
    // The side the sail lies on, named as the tack it is set for: Starboard with it to port. See
    // SheetController for how it changes sides.
    Tack tack = Tack::Starboard;
    // Hull frame, the lead of the sheet that acts: the traveler car where it is on its track, or
    // the jib car block on the side of the jib sheet in use.
    Vec3 lead = Vec3::Zero();
    // m, the sheet's length from its control.
    double sheet_length = 0.0;
    // rad, chord angles, positive with the clew to port: aligned with the apparent wind, as far
    // as the sheet and the stop let it go, and the sail's. At rest the sail's is the smaller of
    // the two in magnitude toward leeward; swinging (see SheetController) it lags or overshoots.
    double free_angle = 0.0;
    double sheet_angle = 0.0;
    double angle = 0.0;
    // rad, awa_sail - angle, signed as SailTrim::angle_of_attack.
    double aoa = 0.0;
    // |aoa| below the sail's luff_aoa.
    bool luffing = false;
    // The jib held on its old side by the old sheet after the wind has crossed to the other: only
    // with jib backing on (SheetController::set_jib_backing).
    bool backed = false;
    // What was given to SailSet::set_trim.
    SailTrim trim;
};

// The main's boom, swinging about the mast. Moments are about SheetGeometry::axis(), positive
// turning the boom to port.
struct BoomState {
    // rad, SheetGeometry swing, and rad/s its rate relative to the hull.
    double swing = 0.0;
    double rate = 0.0;
    // N m: the sail's on the boom, its own motion through the air included, and the boom's
    // reaction on the hull, added to the wrench.
    double aero_moment = 0.0;
    double hull_moment = 0.0;
    // Held by the sheet or the stop at either end of its travel.
    bool at_limit = false;
};

// Turns Controls into each sail's angle, flat and reef, and gives them to a SailSet as SailTrim.
//
// A ForceModule that adds nothing, registered with the Simulation before the SailSet so it runs
// first in each step; the SailSet's own sail model is left as it is. It reads the apparent wind
// at each sail's centre of effort from the SailSet's latest result, one evaluation old, which
// differs from the current one only while flat or reef move it.
//
// Sail angle: on the leeward side the sail weathervanes to the apparent wind (free_angle,
// |awa_sail|) until the sheet comes taut (sheet_angle) or it reaches max_angle. The sheet's
// length runs linearly from its longest at sheet 0 (the sail at max_angle, the main's car
// centred, the jib's car mid-track) to its shortest at sheet 1 (two-blocked at the same lead).
// The traveler moves the main's lead across the boat and the jib car moves the jib's along its
// track, so either changes the angle at a constant sheet; the main can be sheeted to windward of
// the centreline with the car there. A tack or gybe, the wind crossing to the sail's other side,
// moves it to the new leeward side at once, except a jib with backing on (set_jib_backing): it
// stays on its old side, pressed by the wind against the old sheet, while that sheet holds the
// clew short of the centreline. A sheet's reach is symmetric about the swing nearest its lead, so
// the backed swing is 2 nearest_swing - limit_swing; once that is no longer positive the jib
// crosses.
//
// Shape: flat = 1 - backstay (1 - flat_at_full_backstay) for both sails, the jib's times
// 1 - jib_car (1 - jib_flat_with_car_aft). The ORC flat also lowers the centre of effort by its
// twist function, which is how the car's twist is felt. Reef: area fraction
// 1 - depth (1 - reefed_area_fraction), SailTrim::reef its square root.
//
// Boom (main_swing_inertia > 0): between updates the boom swings as a rigid body about the mast,
// I d(omega)/dt = M_aero, omega its rate in inertial terms (rate relative to the hull plus the
// hull's rate about the mast), so a turning hull swings under a free boom. M_aero is the moment
// about the mast of the main's strip forces from the SailSet's latest result, each at its centre
// of effort carried round to the boom's swing, plus the change in a quasi-steady section force
// at the whole centre of effort when the air is taken relative to the sail's own motion there.
// That motion is the swing rate at LP^2 / (6 r_ce), so it damps the swing as a uniform triangle
// would to first order. The sheet and the stop bound the swing on both sides, the windward bound
// being the sheet's reach (2 nearest_swing - limit_swing, as for a backed jib); reaching one
// stops the boom dead, an inelastic impulse. The hull's mass properties already carry the boom
// fixed on the centreline, so the hull takes -I d(rate)/dt about the mast, the boom's
// acceleration relative to the hull; on the sheet in a steady breeze that is zero and the angle
// is the kinematic one above. The SailSet still applies the sail force at its centreline centre
// of effort, so the boom's angle does not move the sail force's line of action on the hull.
// The main's side follows the boom, not the wind: it changes once the boom is across the
// centreline with the wind on the face that presses it further across, so a main sheeted to
// windward of the centreline keeps its side. The traveler setting is relative to that side and
// the car is a body on its track, moving toward the setting at no more than traveler_speed, so
// its position, and the sheet's reach with it, never jumps when the side changes. A bound the
// moving car carries into the boom takes the boom with it at the bound's rate; one that a
// mainsheet change moves stops it dead, as the stops do.
//
// Jib (jib_swing_time > 0): its chord angle follows the angle above with that time constant, so
// a tack or gybe takes the clew across in a few time constants rather than at once. The sheet in
// use changes with the wind as above, but the reported side (SheetedSailState::tack) follows the
// clew, changing as its chord angle crosses the centreline.
//
// Time: each update steps the reef, the boom and the jib by the time elapsed since the previous
// one. Until an update has moved time forward (since construction or reset()), an update steps
// nothing: the boom and the jib are put at the angles above at rest, with the sides and the car
// following the wind and the setting at once, and the boom adds no moment. After that, a repeated
// time or one that runs backwards steps nothing and leaves the boom, the jib, the sides and the
// car as the last forward step left them, the boom's hull moment included, so an extra
// evaluation mid-manoeuvre does not drop the boom's momentum.
class SheetController final : public ForceModule {
public:
    // `sails` must outlive this and have the two sails `params` names. Throws
    // std::invalid_argument on a null wind, a parameter out of range or degenerate geometry,
    // and std::out_of_range on a sail the SailSet does not have.
    SheetController(SheetParams params, SailSet& sails, std::shared_ptr<const WindField> wind);

    // Calls update(); adds the boom's hull_moment about the mast.
    void accumulate(const State& state, double t, Wrench& wrench) override;
    void update(const State& state, double t);

    void set_controls(const Controls& controls);
    const Controls& controls() const { return controls_; }

    // Puts the reef at `reefed` (0 or 1) holding there, forgets the previous update's time,
    // each sail's side and the traveler car's position, which the next update takes from the
    // wind and the setting.
    void reset(double reefed = 0.0);

    void set_wind(std::shared_ptr<const WindField> wind);

    // Off by default: the windward jib sheet is ignored and the jib crosses with the wind, as for a
    // caller that sets both jib sheets alike. Kept by reset().
    void set_jib_backing(bool on) { jib_backing_ = on; }
    bool jib_backing() const { return jib_backing_; }

    const SheetedSailState& main() const { return main_.state; }
    const SheetedSailState& jib() const { return jib_.state; }
    const BoomState& boom() const { return boom_; }
    const ReefActuator& reef() const { return reef_; }
    const SheetParams& params() const { return params_; }

    // m: the sheets' lengths at sheet 1 and sheet 0.
    double main_sheet_range_min() const { return main_.shortest; }
    double main_sheet_range_max() const { return main_.longest; }
    double jib_sheet_range_min() const { return jib_.shortest; }
    double jib_sheet_range_max() const { return jib_.longest; }

private:
    struct Sail {
        Sail(std::size_t i, const SheetGeometry& g) : index(i), geometry(g) {}

        std::size_t index = 0;
        SheetGeometry geometry;
        double stop_swing = 0.0;
        double shortest = 0.0;
        double longest = 0.0;
        double luff_aoa = 0.0;
        // m, the clew's distance from the luff at full hoist.
        double luff_perpendicular = 0.0;
        // rad, the chord angle the sail was last set at.
        double angle = 0.0;
        // The side whose sheet acts, and the side the sail lies on.
        std::optional<Tack> tack;
        std::optional<Tack> side;
        SheetedSailState state;
    };

    Sail make_sail(const SheetedSailParams& p, const Vec3& reference_lead) const;
    // The sheet on the sail's side applies; `port_lead` is the lead with the sail to port, for
    // the main the traveler's centre, the car's offset added to it.
    void trim(Sail& sail, const SheetedSailParams& p, const State& state, double t,
              double port_sheet, double starboard_sheet, const Vec3& port_lead, double flat,
              bool can_back, double dt, bool hold);
    // Swings the boom by dt within [lo, hi], each bound moving at its rate, and returns the new
    // swing.
    double step_boom(const State& state, const ApparentWind& wind, double dt, double lo,
                     double hi, double lo_rate, double hi_rate);
    // About the mast, the main's quasi-steady section force at `ce` (relative to the tack, swung)
    // in body-frame air velocity `air`, the sail at `swing`.
    double section_moment(const Vec3& air, const Vec3& ce, double swing) const;

    SheetParams params_;
    SailSet& sails_;
    std::shared_ptr<const WindField> wind_;
    Controls controls_;
    ReefActuator reef_;
    Sail main_;
    Sail jib_;
    bool has_time_ = false;
    double last_time_ = 0.0;
    // An update has stepped time forward since the last reset().
    bool stepped_ = false;
    bool jib_backing_ = false;
    BoomState boom_;
    // m, the traveler car's body y on its track.
    std::optional<double> car_;
    // rad/s, the boom's rate about the mast in inertial terms.
    double boom_omega_ = 0.0;
};

}  // namespace sail
