#include "sail/harness/gybe.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace sail::harness {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kSettledWindow = 5.0;
constexpr double kRecoveryFraction = 0.95;

bool finite(const State& s) {
    return s.position.allFinite() && s.orientation.coeffs().allFinite() &&
           s.linear_velocity.allFinite() && s.angular_velocity.allFinite();
}

double heading_of(const State& s) {
    const Mat3 r = s.rotation();
    return std::atan2(r(1, 0), r(0, 0));
}

double by_the_lee_of(double heading_twa) { return std::remainder(heading_twa - kPi, 2.0 * kPi); }

void sample_metrics(const SteadyResult& entry, const std::vector<GybeSample>& s,
                    const GybeRequest& request, GybeMetrics& m) {
    std::size_t i0 = 0;
    while (i0 < s.size() && s[i0].t < 0.0) ++i0;
    if (i0 >= s.size()) return;

    const double target = kPi - entry.heading_twa;
    for (std::size_t i = std::max<std::size_t>(i0, 1); i < s.size(); ++i) {
        if (s[i - 1].by_the_lee < 0.0 && s[i].by_the_lee >= 0.0) {
            const double u = s[i - 1].by_the_lee / (s[i - 1].by_the_lee - s[i].by_the_lee);
            m.dead_downwind_time = s[i - 1].t + u * (s[i].t - s[i - 1].t);
            break;
        }
    }

    const double tol = request.heading_tolerance;
    std::size_t last_out = s.size();
    for (std::size_t i = i0; i < s.size(); ++i) {
        const bool in = std::abs(s[i].by_the_lee - target) <= tol;
        if (in && !std::isfinite(m.arrival_time)) m.arrival_time = s[i].t;
        if (!in) last_out = i;
    }
    if (std::isfinite(m.arrival_time)) {
        if (last_out == s.size()) {
            m.duration = m.arrival_time;
        } else if (last_out + 1 < s.size()) {
            m.duration = s[last_out + 1].t;
        }
    }

    const double t_end = s.back().t;
    double hc = 0.0;
    int n_end = 0;
    double overshoot = -1e9;
    double peak_rate = -1e9;
    double min_bsp = 1e9;
    double min_t = 0.0;
    double max_bsp = -1e9;
    double lost = 0.0;
    double heel_lo = 1e9;
    double heel_hi = -1e9;
    double excursion = 0.0;
    double roll = 0.0;
    for (std::size_t i = i0; i < s.size(); ++i) {
        const GybeSample& p = s[i];
        if (p.t >= t_end - kSettledWindow) {
            hc += p.heading_change;
            ++n_end;
        }
        if (std::isfinite(m.dead_downwind_time) && p.t >= m.dead_downwind_time) {
            overshoot = std::max(overshoot, p.by_the_lee - target);
        }
        peak_rate = std::max(peak_rate, p.yaw_rate);
        if (p.bsp < min_bsp) {
            min_bsp = p.bsp;
            min_t = p.t;
        }
        max_bsp = std::max(max_bsp, p.bsp);
        if (i > 0) lost += (p.vmg - entry.vmg) * (p.t - s[i - 1].t);
        heel_lo = std::min(heel_lo, p.heel);
        heel_hi = std::max(heel_hi, p.heel);
        const double steady_heel = p.t >= m.boom_centre_time ? -entry.heel : entry.heel;
        excursion = std::max(excursion, std::abs(p.heel - steady_heel));
        roll = std::max(roll, std::abs(p.roll_rate));
    }
    m.heading_change = hc / n_end;
    if (overshoot > -1e9) m.heading_overshoot = std::max(overshoot, 0.0);
    m.mean_turn_rate = m.heading_change / m.arrival_time;
    m.peak_turn_rate = peak_rate;
    m.min_speed = min_bsp;
    m.max_speed = max_bsp;
    for (std::size_t i = i0; i < s.size(); ++i) {
        if (s[i].t >= min_t && s[i].bsp >= kRecoveryFraction * entry.bsp) {
            m.recovery_95_time = s[i].t;
            break;
        }
    }
    m.distance_lost = lost;
    m.heel_excursion = excursion;
    m.heel_min = heel_lo;
    m.heel_max = heel_hi;
    m.peak_roll_rate = roll;
}

}  // namespace

const char* gybe_mode_name(GybeMode mode) {
    return mode == GybeMode::crash ? "crash" : "controlled";
}

GybeResult run_gybe(BoatSim& boat, const GybeRequest& request) {
    constexpr double dt = Simulation::kFixedDt;
    GybeResult out;
    SteadyRequest steady;
    steady.tws = request.tws;
    steady.twa = request.twa;
    steady.trim = request.trim;
    steady.autopilot = request.autopilot;
    steady.settle = request.settle;
    out.entry = evaluate_steady(boat, steady);
    if (!out.entry.settled) {
        out.finite = out.entry.finite;
        return out;
    }

    boat.set_jib_crew_mode(JibCrewMode::auto_trim);
    Controls sheets = boat.sheets().controls();
    sheets.jib_sheet_starboard = 0.0;
    boat.sheets().set_controls(sheets);

    Simulation& sim = boat.simulation();
    const WindField& wind = *boat.wind();
    const double max_angle = boat.appendages().rudder().actuator().max_angle();
    Autopilot pilot(request.autopilot);
    pilot.set_target(request.twa);
    pilot.reset(out.entry.final.autopilot_integral);

    const Vec3 to = wind.sample(Vec3::Zero(), 0.0);
    const double to_norm = std::hypot(to.x(), to.y());
    const Vec3 upwind(-to.x() / to_norm, -to.y() / to_norm, 0.0);

    const double t0 = sim.time() + request.lead_in;
    const double heading0 = heading_of(sim.state());
    const double entry_rudder = out.entry.rudder;
    const double target_by_the_lee = kPi - out.entry.heading_twa;
    const double entry_sheet = request.trim.mainsheet;
    const double entry_traveler = request.trim.traveler;
    const bool controlled = request.mode == GybeMode::controlled;
    const long long sample_every =
        std::max<long long>(1, std::llround(request.sample_interval / dt));
    const long long steps = std::llround((request.lead_in + request.duration) / dt);
    bool handed_over = false;
    double rate_integral = 0.0;
    Controls helm = boat.sheets().controls();

    GybeMetrics& m = out.metrics;
    bool crossed = false;
    double crossed_t = 0.0;
    double old_side = 0.0;
    Tack entry_tack = Tack::Starboard;
    double peak_rate = 0.0;
    double peak_moment = 0.0;

    for (long long step = 0; step < steps; ++step) {
        const State& s = sim.state();
        const double t = sim.time() - t0;
        const double yaw_rate = (s.rotation() * s.angular_velocity).z();
        const double by_the_lee = by_the_lee_of(true_wind_angle(s, wind, sim.time()));
        if (t >= 0.0 && old_side == 0.0) {
            m.boom_start_swing = boat.sheets().boom().swing;
            old_side = m.boom_start_swing < 0.0 ? -1.0 : 1.0;
            entry_tack = boat.sheets().main().tack;
        }
        if (t >= 0.0 && !handed_over) {
            const bool due = target_by_the_lee - by_the_lee < request.turn_rate * request.rate_lead;
            const bool boom_done = controlled || crossed || by_the_lee >= request.max_by_the_lee;
            if (due && boom_done) {
                handed_over = true;
                const double integral = pilot.integral();
                pilot.set_target(-request.twa);
                pilot.reset(-integral);
            } else {
                const double error = request.turn_rate - yaw_rate;
                rate_integral += error * dt;
                helm.tiller = std::clamp(entry_rudder / max_angle - request.rate_gain * error -
                                             request.rate_integral_gain * rate_integral,
                                         -1.0, 1.0);
            }
        }
        if (t < 0.0 || handed_over) {
            helm.tiller = pilot.update(dt, course_true_wind_angle(s, wind, sim.time()), yaw_rate);
        }
        if (controlled && t >= 0.0) {
            double u = 1.0;
            if (crossed) {
                u = 1.0 - std::min((t - crossed_t) / request.ease_time, 1.0);
            } else if (t < request.sheet_in_time) {
                u = t / request.sheet_in_time;
            } else if (!std::isfinite(m.sheet_in_time)) {
                m.sheet_in_time = t;
            }
            Controls c = boat.sheets().controls();
            const double sheet = entry_sheet + u * (request.sheet_in - entry_sheet);
            const double traveler = entry_traveler + u * (request.traveler_in - entry_traveler);
            if (c.mainsheet != sheet || c.traveler != traveler) {
                c.mainsheet = sheet;
                c.traveler = traveler;
                boat.sheets().set_controls(c);
            }
        }
        boat.appendages().set_controls(helm);
        boat.step();
        const State& n = sim.state();
        const BoomState& boom = boat.sheets().boom();
        if (!finite(n) || !std::isfinite(boat.appendages().rudder_angle()) ||
            !std::isfinite(boom.swing) || !std::isfinite(boom.hull_moment)) {
            out.finite = false;
            break;
        }
        const double tn = sim.time() - t0;
        if (tn >= 0.0 && old_side != 0.0) {
            peak_rate = std::max(peak_rate, std::abs(boom.rate));
            peak_moment = std::max(peak_moment, std::abs(boom.hull_moment));
            if (!crossed) {
                if (boom.at_limit && boom.swing * old_side > 0.0) m.boom_leave_time = tn;
                if (boom.swing * old_side <= 0.0 && boat.sheets().main().tack != entry_tack) {
                    crossed = true;
                    crossed_t = tn;
                    m.boom_centre_time = tn;
                    m.boom_centre_rate = std::abs(boom.rate);
                    m.boom_centre_by_the_lee =
                        by_the_lee_of(true_wind_angle(n, wind, sim.time()));
                }
            } else if (!std::isfinite(m.boom_arrive_time) && boom.at_limit) {
                m.boom_arrive_time = tn;
            }
        }
        if ((step + 1) % sample_every != 0) continue;
        const Mat3 rn = n.rotation();
        const Vec3 v = n.world_linear_velocity();
        GybeSample sm;
        sm.t = tn;
        sm.heading_twa = true_wind_angle(n, wind, sim.time());
        sm.course_twa = course_true_wind_angle(n, wind, sim.time());
        sm.by_the_lee = by_the_lee_of(sm.heading_twa);
        sm.heading_change = std::remainder(heading_of(n) - heading0, 2.0 * kPi);
        sm.bsp = std::hypot(v.x(), v.y());
        sm.vmg = v.dot(upwind);
        sm.heel = heel_angle(rn);
        sm.yaw_rate = (rn * n.angular_velocity).z();
        sm.roll_rate = n.angular_velocity.x();
        sm.rudder = boat.appendages().rudder_angle();
        sm.boom_swing = boom.swing;
        sm.boom_rate = boom.rate;
        sm.boom_hull_moment = boom.hull_moment;
        sm.mainsheet = boat.sheets().controls().mainsheet;
        sm.jib_sheet_port = boat.sheets().controls().jib_sheet_port;
        sm.jib_sheet_starboard = boat.sheets().controls().jib_sheet_starboard;
        sm.crew_y = boat.mass_model().crew_position().y();
        out.samples.push_back(sm);
    }

    m.entry_bsp = out.entry.bsp;
    m.entry_vmg = out.entry.vmg;
    m.entry_heel = out.entry.heel;
    m.entry_heading_twa = out.entry.heading_twa;
    m.entry_rudder = out.entry.rudder;
    m.boom_peak_rate = peak_rate;
    m.boom_peak_hull_moment = peak_moment;
    m.boom_end_swing = boat.sheets().boom().swing;
    m.boom_time_across = m.boom_arrive_time - m.boom_leave_time;
    sample_metrics(out.entry, out.samples, request, m);
    return out;
}

}  // namespace sail::harness
