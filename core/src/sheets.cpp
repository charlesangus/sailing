#include "sail/sheets.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

#include "dossier_json.hpp"

namespace sail {

namespace {

using dossier::Document;
using dossier::Node;
using dossier::read_document;

constexpr double kPi = std::numbers::pi;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kTiny = 1e-12;
// rad, a boom this close counts as on the centreline.
constexpr double kCentreline = 1e-3;

Vec3 rotate(const Vec3& v, const Vec3& axis, double angle) {
    const double c = std::cos(angle);
    return v * c + axis.cross(v) * std::sin(angle) + axis * (axis.dot(v) * (1.0 - c));
}

// The sheet point's circle about the luff seen from a lead: the point minus the lead is
// q + cos(swing) c + sin(swing) w, with c and w perpendicular and of equal length, so its squared
// length is |q|^2 + |c|^2 + 2 rho cos(swing - psi).
struct SheetCircle {
    double base = 0.0;
    double rho = 0.0;
    double psi = 0.0;
};

SheetCircle sheet_circle(const Vec3& tack, const Vec3& axis, const Vec3& point, const Vec3& lead) {
    const Vec3 p = point - tack;
    const double along = axis.dot(p);
    const Vec3 c = p - along * axis;
    const Vec3 w = axis.cross(c);
    const Vec3 q = tack + along * axis - lead;
    SheetCircle out;
    out.base = q.squaredNorm() + c.squaredNorm();
    const double a = q.dot(c);
    const double b = q.dot(w);
    out.rho = std::hypot(a, b);
    out.psi = std::atan2(b, a);
    return out;
}

std::string range_error(const SheetedSailParams& p, const std::string& name) {
    if (!(p.max_angle > 0.0 && p.max_angle < kPi)) return name + " max_angle must be in (0, pi)";
    if (!(p.flat_at_full_backstay >= 0.0 && p.flat_at_full_backstay <= 1.0)) {
        return name + " flat_at_full_backstay must be in [0, 1]";
    }
    if (!(p.reefed_area_fraction > 0.0 && p.reefed_area_fraction <= 1.0)) {
        return name + " reefed_area_fraction must be in (0, 1]";
    }
    return {};
}

std::string range_error(const SheetParams& p) {
    std::string e = range_error(p.main, "main");
    if (!e.empty()) return e;
    e = range_error(p.jib, "jib");
    if (!e.empty()) return e;
    if (!(p.traveler_span >= 0.0) || !std::isfinite(p.traveler_span)) {
        return "traveler_span must be non-negative";
    }
    if (!(p.traveler_speed >= 0.0) || !std::isfinite(p.traveler_speed)) {
        return "traveler_speed must be non-negative";
    }
    if (!(p.jib_flat_with_car_aft >= 0.0 && p.jib_flat_with_car_aft <= 1.0)) {
        return "jib flat_with_car_aft must be in [0, 1]";
    }
    if (!(p.reef_transition_time > 0.0) || !std::isfinite(p.reef_transition_time)) {
        return "reef transition_time must be positive";
    }
    if (!(p.main_swing_inertia >= 0.0) || !std::isfinite(p.main_swing_inertia)) {
        return "main_swing_inertia must be non-negative";
    }
    if (!(p.jib_swing_time >= 0.0) || !std::isfinite(p.jib_swing_time)) {
        return "jib_swing_time must be non-negative";
    }
    return {};
}

double smoothstep(double x) {
    const double t = std::clamp(x, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

}  // namespace

SheetGeometry::SheetGeometry(const Vec3& tack, const Vec3& head, const Vec3& clew,
                             const Vec3& sheet_point)
    : tack_(tack), clew_(clew), sheet_point_(sheet_point) {
    const Vec3 luff = head - tack;
    if (!(luff.norm() > 1e-9)) throw std::invalid_argument("SheetGeometry: zero luff");
    axis_ = luff.normalized();
    const double swing_y = axis_.cross(clew - tack).y();
    if (!(std::abs(swing_y) > 1e-9)) {
        throw std::invalid_argument("SheetGeometry: the clew does not swing across the boat");
    }
    if (swing_y < 0.0) axis_ = -axis_;
    const Vec3 p = sheet_point - tack;
    if (!((p - axis_.dot(p) * axis_).norm() > 1e-9)) {
        throw std::invalid_argument("SheetGeometry: sheet point on the luff");
    }
}

Vec3 SheetGeometry::clew(double swing) const {
    return tack_ + rotate(clew_ - tack_, axis_, swing);
}

Vec3 SheetGeometry::sheet_point(double swing) const {
    return tack_ + rotate(sheet_point_ - tack_, axis_, swing);
}

Vec3 SheetGeometry::rotated(const Vec3& point, double swing) const {
    return tack_ + rotate(point - tack_, axis_, swing);
}

double SheetGeometry::chord_angle(double swing) const {
    const Vec3 chord = clew(swing) - tack_;
    return std::atan2(chord.y(), -chord.x());
}

double SheetGeometry::swing_for_chord_angle(double angle) const {
    const double target = std::clamp(angle, 0.0, kPi);
    double lo = 0.0;
    double hi = kPi;
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double a = chord_angle(mid);
        if (a < target && a >= 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

double SheetGeometry::signed_swing_for_chord_angle(double angle) const {
    return angle < 0.0 ? -swing_for_chord_angle(-angle) : swing_for_chord_angle(angle);
}

double SheetGeometry::sheet_length(double swing, const Vec3& lead) const {
    return (sheet_point(swing) - lead).norm();
}

double SheetGeometry::nearest_swing(const Vec3& lead) const {
    const SheetCircle s = sheet_circle(tack_, axis_, sheet_point_, lead);
    if (!(s.rho > kTiny)) return 0.0;
    return std::remainder(s.psi + kPi, 2.0 * kPi);
}

double SheetGeometry::limit_swing(const Vec3& lead, double length) const {
    const SheetCircle s = sheet_circle(tack_, axis_, sheet_point_, lead);
    if (!(s.rho > kTiny)) return kPi;
    const double nearest = std::remainder(s.psi + kPi, 2.0 * kPi);
    const double k = std::clamp((length * length - s.base) / (2.0 * s.rho), -1.0, 1.0);
    return std::min(nearest + kPi - std::acos(k), kPi);
}

ReefActuator::ReefActuator(double transition_time) : transition_time_(transition_time) {
    if (!(transition_time > 0.0) || !std::isfinite(transition_time)) {
        throw std::invalid_argument("ReefActuator: transition time must be positive");
    }
}

void ReefActuator::step(double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) return;
    const double reach = dt / transition_time_;
    const double gap = command_ - progress_;
    // The tolerance absorbs the rounding of summed steps, so the reef lands on the step that
    // completes the transition time rather than one later.
    if (std::abs(gap) <= reach * (1.0 + 1e-9)) {
        progress_ = command_;
    } else {
        progress_ += gap > 0.0 ? reach : -reach;
    }
}

void ReefActuator::reset(double reefed) {
    Controls c;
    c.reef = reefed;
    progress_ = clamped(c).reef;
    command_ = progress_;
}

double ReefActuator::depth() const { return smoothstep(progress_); }

SheetParams load_sheet_params(const std::filesystem::path& boat_dir) {
    const Document sails_doc = read_document(boat_dir / "sails.json");
    const Document sheets_doc = read_document(boat_dir / "sheets.json");
    const Document hull_doc = read_document(boat_dir / "hull_hydro.json");

    const Node transform = hull_doc.root().at("transform");
    const Vec3 offset(transform.at("stem_x_in_body").number(), 0.0,
                      transform.at("flotation_z_in_body").number());
    const auto point = [&](const Node& n, const std::string& key) {
        return n.at(key).at("value").vec3() + offset;
    };
    const auto fraction = [](const Node& n, const std::string& key) {
        const Node entry = n.at(key);
        const double v = entry.value();
        if (!(v >= 0.0 && v <= 1.0)) entry.at("value").fail("expected a number in [0, 1]");
        return v;
    };
    const auto sail = [&](const std::string& name, const std::string& sheet_key) {
        const Node geometry = sails_doc.root().at(name);
        const Node trim = sheets_doc.root().at(name);
        SheetedSailParams p;
        p.sail = name;
        p.tack = point(geometry, "tack");
        p.head = point(geometry, "head");
        p.clew = point(geometry, "clew");
        p.sheet_point = point(geometry, sheet_key);
        const Node max_angle = trim.at("max_angle");
        p.max_angle = max_angle.positive_value() * kDeg;
        if (!(p.max_angle < kPi)) max_angle.at("value").fail("expected less than 180 degrees");
        p.flat_at_full_backstay = fraction(trim, "flat_at_full_backstay");
        p.reefed_area_fraction = fraction(trim, "reefed_area_fraction");
        if (!(p.reefed_area_fraction > 0.0)) {
            trim.at("reefed_area_fraction").at("value").fail("expected a positive number");
        }
        return p;
    };

    SheetParams p;
    p.main = sail("main", "sheet_point_on_boom");
    const Node main = sails_doc.root().at("main");
    p.traveler_centre = point(main, "traveler_centre");
    p.traveler_span = main.at("traveler_span").positive_value();

    p.jib = sail("jib", "clew");
    const Node jib = sails_doc.root().at("jib");
    p.jib_track_forward = point(jib, "track_fwd_end");
    p.jib_track_aft = point(jib, "track_aft_end");
    p.jib_flat_with_car_aft = fraction(sheets_doc.root().at("jib"), "flat_with_car_aft");
    p.reef_transition_time = sheets_doc.root().at("reef").at("transition_time").positive_value();

    const Node main_trim = sheets_doc.root().at("main");
    const Vec3 luff = (p.main.head - p.main.tack).normalized();
    const Vec3 foot = p.main.clew - p.main.tack;
    const double lp = (foot - foot.dot(luff) * luff).norm();
    const double boom_length = main_trim.at("boom_length").positive_value();
    p.main_swing_inertia =
        main_trim.at("boom_mass").positive_value() * boom_length * boom_length / 3.0 +
        main_trim.at("sail_mass").positive_value() * lp * lp / 6.0 +
        main_trim.at("air_added_inertia").positive_value();
    p.jib_swing_time = sheets_doc.root().at("jib").at("swing_time_constant").positive_value();
    p.traveler_speed = main_trim.at("traveler_speed").positive_value();

    try {
        SheetGeometry(p.main.tack, p.main.head, p.main.clew, p.main.sheet_point);
        SheetGeometry(p.jib.tack, p.jib.head, p.jib.clew, p.jib.sheet_point);
    } catch (const std::invalid_argument& e) {
        throw BoatDataError(sails_doc.file, e.what());
    }
    return p;
}

SheetController::SheetController(SheetParams params, SailSet& sails,
                                 std::shared_ptr<const WindField> wind)
    : params_(std::move(params)),
      sails_(sails),
      wind_(std::move(wind)),
      reef_(params_.reef_transition_time),
      main_(make_sail(params_.main, params_.traveler_centre)),
      jib_(make_sail(params_.jib, 0.5 * (params_.jib_track_forward + params_.jib_track_aft))) {
    if (!wind_) throw std::invalid_argument("SheetController: null wind field");
}

SheetController::Sail SheetController::make_sail(const SheetedSailParams& p,
                                                 const Vec3& reference_lead) const {
    const std::string error = range_error(params_);
    if (!error.empty()) throw std::invalid_argument("SheetController: " + error);
    Sail s(sails_.index(p.sail), SheetGeometry(p.tack, p.head, p.clew, p.sheet_point));
    s.stop_swing = s.geometry.swing_for_chord_angle(p.max_angle);
    s.shortest = s.geometry.sheet_length(s.geometry.nearest_swing(reference_lead), reference_lead);
    s.longest = s.geometry.sheet_length(s.stop_swing, reference_lead);
    if (!(s.longest > s.shortest + 1e-6)) {
        throw std::invalid_argument("SheetController: " + p.sail +
                                    " sheet does not lengthen as the sail eases");
    }
    s.luff_aoa = sails_.params().sails[s.index].coefficients->params().luff_aoa;
    const Vec3 luff = (p.head - p.tack).normalized();
    const Vec3 foot = p.clew - p.tack;
    s.luff_perpendicular = (foot - foot.dot(luff) * luff).norm();
    return s;
}

void SheetController::set_controls(const Controls& controls) {
    controls_ = clamped(controls);
    reef_.set_command(controls_);
}

void SheetController::set_wind(std::shared_ptr<const WindField> wind) {
    if (!wind) throw std::invalid_argument("SheetController: null wind field");
    wind_ = std::move(wind);
}

void SheetController::reset(double reefed) {
    reef_.reset(reefed);
    has_time_ = false;
    last_time_ = 0.0;
    main_.tack.reset();
    main_.side.reset();
    jib_.tack.reset();
    jib_.side.reset();
    car_.reset();
    boom_ = BoomState{};
    boom_omega_ = 0.0;
    stepped_ = false;
}

void SheetController::accumulate(const State& state, double t, Wrench& wrench) {
    update(state, t);
    wrench.moment += boom_.hull_moment * main_.geometry.axis();
}

void SheetController::update(const State& state, double t) {
    const double dt = has_time_ && t > last_time_ ? t - last_time_ : 0.0;
    const bool hold = stepped_ && dt <= 0.0;
    reef_.step(dt);
    has_time_ = true;
    if (!hold) last_time_ = t;
    if (dt > 0.0) stepped_ = true;

    const double backstay = controls_.backstay;
    const double main_flat = 1.0 - backstay * (1.0 - params_.main.flat_at_full_backstay);
    const double jib_flat = (1.0 - backstay * (1.0 - params_.jib.flat_at_full_backstay)) *
                            (1.0 - controls_.jib_car * (1.0 - params_.jib_flat_with_car_aft));

    trim(main_, params_.main, state, t, controls_.mainsheet, controls_.mainsheet,
         params_.traveler_centre, main_flat, false, dt, hold);
    const Vec3 jib_lead = params_.jib_track_forward +
                          controls_.jib_car * (params_.jib_track_aft - params_.jib_track_forward);
    trim(jib_, params_.jib, state, t, controls_.jib_sheet_port, controls_.jib_sheet_starboard,
         jib_lead, jib_flat, jib_backing_, dt, hold);
}

void SheetController::trim(Sail& sail, const SheetedSailParams& p, const State& state, double t,
                           double port_sheet, double starboard_sheet, const Vec3& port_lead,
                           double flat, bool can_back, double dt, bool hold) {
    const SailState& placed = sails_.last_result().sails[sail.index];
    const ApparentWind wind = apparent_wind(
        state, placed.centre_of_effort - sails_.params().reference_point, *wind_, t);
    const double awa = wind.awa_sail;
    const auto sheet_for = [&](Tack tack) {
        return tack == Tack::Starboard ? port_sheet : starboard_sheet;
    };
    const auto length_for = [&](double sheet) {
        return sail.longest - sheet * (sail.longest - sail.shortest);
    };
    const auto limit_for = [&](const Vec3& lead, double length) {
        return std::min(sail.geometry.limit_swing(lead, length), sail.stop_swing);
    };
    // The stop limits the swing outboard only, so the sheet's own reach sets the backed swing.
    const auto backed_swing = [&](const Vec3& lead, double length) {
        return 2.0 * sail.geometry.nearest_swing(lead) - sail.geometry.limit_swing(lead, length);
    };

    const bool is_main = &sail == &main_;
    const bool swinging = is_main && dt > 0.0 && params_.main_swing_inertia > 0.0;
    const bool frozen = hold && (is_main ? params_.main_swing_inertia > 0.0
                                         : params_.jib_swing_time > 0.0);
    bool held = false;
    if (!sail.tack) {
        sail.tack = awa < 0.0 ? Tack::Port : Tack::Starboard;
    } else if (frozen && is_main) {
        // The boom keeps the side the last forward step gave it.
    } else if (swinging) {
        // On or across the centreline and pressed further across by the wind on its face, so a
        // boom sheeted to windward of the centreline keeps its side and one two-blocked on it
        // changes side with the wind.
        const double old_side = *sail.tack == Tack::Starboard ? 1.0 : -1.0;
        if (boom_.swing * old_side < kCentreline &&
            std::sin(awa - sail.angle) * old_side < 0.0) {
            sail.tack = *sail.tack == Tack::Starboard ? Tack::Port : Tack::Starboard;
        }
    } else if ((*sail.tack == Tack::Starboard && awa < 0.0) ||
               (*sail.tack == Tack::Port && awa > 0.0)) {
        held = can_back && backed_swing(port_lead, length_for(sheet_for(*sail.tack))) > 0.0;
        if (!held) sail.tack = *sail.tack == Tack::Starboard ? Tack::Port : Tack::Starboard;
    }
    const double side = *sail.tack == Tack::Starboard ? 1.0 : -1.0;
    const double sheet = sheet_for(*sail.tack);
    const double length = length_for(sheet);

    Vec3 lead = port_lead;
    Vec3 previous_lead = port_lead;
    if (is_main) {
        const double command = side * 0.5 * controls_.traveler * params_.traveler_span;
        const double previous = car_.value_or(command);
        const double reach = params_.traveler_speed * dt;
        if (frozen) {
            car_ = previous;
        } else {
            car_ = swinging && car_ && params_.traveler_speed > 0.0
                       ? previous + std::clamp(command - previous, -reach, reach)
                       : command;
        }
        lead.y() += side * *car_;
        previous_lead.y() += side * previous;
    }

    const double limit = limit_for(lead, length);
    const double sheet_angle = sail.geometry.chord_angle(limit);
    const double free_angle = std::abs(awa);
    const double target =
        side * (held ? sail.geometry.chord_angle(backed_swing(lead, length))
                     : std::min(free_angle, sheet_angle));
    if (frozen) {
        // The angle, and for the main boom_, stay as the last forward step left them.
    } else if (swinging) {
        const auto bounds = [&](const Vec3& l) {
            const double outer = limit_for(l, length);
            const double inner = std::max(backed_swing(l, length), -sail.stop_swing);
            return side > 0.0 ? std::pair(inner, outer) : std::pair(-outer, -inner);
        };
        const auto [lo, hi] = bounds(lead);
        const auto [lo0, hi0] = bounds(previous_lead);
        sail.angle = sail.geometry.chord_angle(
            step_boom(state, wind, dt, lo, hi, (lo - lo0) / dt, (hi - hi0) / dt));
    } else if (is_main) {
        sail.angle = target;
        boom_ = BoomState{};
        boom_.swing = sail.geometry.signed_swing_for_chord_angle(target);
        boom_omega_ = state.angular_velocity.dot(sail.geometry.axis());
    } else if (dt > 0.0 && params_.jib_swing_time > 0.0) {
        sail.angle = target + (sail.angle - target) * std::exp(-dt / params_.jib_swing_time);
    } else {
        sail.angle = target;
    }
    if (is_main || !sail.side || (dt <= 0.0 && !frozen)) {
        sail.side = sail.tack;
    } else if (sail.angle * (*sail.side == Tack::Starboard ? 1.0 : -1.0) < 0.0) {
        sail.side = *sail.side == Tack::Starboard ? Tack::Port : Tack::Starboard;
    }

    const double area_fraction = 1.0 - reef_.depth() * (1.0 - p.reefed_area_fraction);

    SheetedSailState& st = sail.state;
    st.wind = wind;
    st.tack = *sail.side;
    st.lead = Vec3(lead.x(), side * lead.y(), lead.z());
    st.sheet_length = length;
    st.free_angle = held ? awa : side * free_angle;
    st.sheet_angle = side * sheet_angle;
    st.angle = sail.angle;
    st.aoa = awa - st.angle;
    st.luffing = std::abs(st.aoa) < sail.luff_aoa;
    st.backed = held;
    st.trim.flat = std::clamp(flat, 0.0, 1.0);
    st.trim.reef = std::sqrt(std::clamp(area_fraction, 0.0, 1.0));
    st.trim.angle_of_attack = st.aoa;
    sails_.set_trim(sail.index, st.trim);
}

double SheetController::step_boom(const State& state, const ApparentWind& wind, double dt,
                                  double lo, double hi, double lo_rate, double hi_rate) {
    const SheetGeometry& g = main_.geometry;
    const Vec3& axis = g.axis();
    const SailState& sail = sails_.last_result().sails[main_.index];
    const double inertia = params_.main_swing_inertia;
    const double hull_rate = state.angular_velocity.dot(axis);

    // The forces were found at the swing the previous update set, which is boom_.swing.
    double moment = 0.0;
    for (const SailStrip& strip : sail.strips) {
        moment += axis.dot((g.rotated(strip.centre_of_effort, boom_.swing) - g.tack())
                               .cross(strip.force));
    }
    const double rate = boom_omega_ - hull_rate;
    const Vec3 ce = g.rotated(sail.centre_of_effort, boom_.swing) - g.tack();
    const Vec3 radial = ce - axis.dot(ce) * axis;
    const double r_ce = radial.norm();
    if (r_ce > 1e-6 && rate != 0.0) {
        const double lp = main_.luff_perpendicular * sails_.trim(main_.index).reef;
        const Vec3 motion = rate * (lp * lp / (6.0 * r_ce)) * axis.cross(radial / r_ce);
        moment += section_moment(wind.body - motion, ce, boom_.swing) -
                  section_moment(wind.body, ce, boom_.swing);
    }

    boom_omega_ += moment / inertia * dt;
    double new_rate = boom_omega_ - hull_rate;
    double swing = boom_.swing + new_rate * dt;
    bool at_limit = false;
    if (swing <= lo) {
        swing = lo;
        new_rate = std::max(new_rate, lo_rate);
        at_limit = true;
    }
    if (swing >= hi) {
        swing = hi;
        new_rate = std::min(new_rate, hi_rate);
        at_limit = true;
    }
    boom_omega_ = new_rate + hull_rate;
    // At a stop the whole impulse lands in this one step, so the hull's angular impulse does not
    // depend on dt but the peak moment scales as 1/dt; the aero moment is explicit, taken at the
    // rate the step began with.
    boom_.hull_moment = -inertia * (new_rate - boom_.rate) / dt;
    boom_.aero_moment = moment;
    boom_.rate = new_rate;
    boom_.swing = swing;
    boom_.at_limit = at_limit;
    return swing;
}

double SheetController::section_moment(const Vec3& air, const Vec3& ce, double swing) const {
    const double speed = std::hypot(air.x(), air.y());
    if (!(speed > 1e-6)) return 0.0;
    const SailSpec& spec = sails_.params().sails[main_.index];
    const SailTrim& trim = sails_.trim(main_.index);
    const double awa = std::atan2(air.y(), -air.x());
    const double aoa = std::remainder(awa - main_.geometry.chord_angle(swing), 2.0 * kPi);
    const SailSection sec = spec.coefficients->section(awa, aoa, spec.high_coefficients);
    const double cl = trim.flat * spec.lift_scale * sec.cl;
    const double cd = spec.parasitic_drag_scale * sec.cd;
    const double wx = air.x() / speed;
    const double wy = air.y() / speed;
    const double area = sails_.last_result().sails[main_.index].area;
    const double load = 0.5 * sails_.params().air_density * speed * speed * area;
    const Vec3 force = load * (cl * Vec3(wy, -wx, 0.0) + cd * Vec3(wx, wy, 0.0));
    return main_.geometry.axis().dot(ce.cross(force));
}

}  // namespace sail
