#include "sail/harness/tack.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

namespace sail::harness {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kLowThrust = 0.05;
constexpr double kGateWindow = 20.0;
constexpr double kSettledWindow = 5.0;

bool finite(const State& s) {
    return s.position.allFinite() && s.orientation.coeffs().allFinite() &&
           s.linear_velocity.allFinite() && s.angular_velocity.allFinite();
}

double heading_of(const State& s) {
    const Mat3 r = s.rotation();
    return std::atan2(r(1, 0), r(0, 0));
}

// Piecewise linear from (0, start) through `knots`, then `end` at `end_t` when end_t is past the
// last knot, else the last knot's value held.
double piecewise(const std::vector<RudderKnot>& knots, double t, double start,
                 std::optional<double> end, double end_t) {
    double t0 = 0.0;
    double r0 = start;
    for (const RudderKnot& k : knots) {
        if (t <= k.t) {
            const double u = k.t > t0 ? (t - t0) / (k.t - t0) : 1.0;
            return r0 + u * (k.rudder - r0);
        }
        t0 = k.t;
        r0 = k.rudder;
    }
    if (!end || end_t <= t0) return end.value_or(r0);
    if (t >= end_t) return *end;
    return r0 + (t - t0) / (end_t - t0) * (*end - r0);
}

// Time at which `value` first falls to `level` (rising: reaches it) at or after sample `from`,
// linearly interpolated; the index of the sample at or past it through `index`.
template <class F>
double first_crossing(const std::vector<TackSample>& s, std::size_t from, F value, double level,
                      bool falling, std::size_t* index = nullptr) {
    for (std::size_t i = std::max<std::size_t>(from, 1); i < s.size(); ++i) {
        const double a = value(s[i - 1]);
        const double b = value(s[i]);
        const bool hit = falling ? b <= level : b >= level;
        if (!hit) continue;
        if (index) *index = i;
        const bool was = falling ? a <= level : a >= level;
        if (was || b == a) return s[i].t;
        const double u = (level - a) / (b - a);
        return s[i - 1].t + u * (s[i].t - s[i - 1].t);
    }
    return kTackNaN;
}

template <class F>
double value_at(const std::vector<TackSample>& s, double t, F value) {
    if (!std::isfinite(t)) return kTackNaN;
    for (std::size_t i = 1; i < s.size(); ++i) {
        if (s[i].t >= t) {
            const double dt = s[i].t - s[i - 1].t;
            const double u = dt > 0.0 ? (t - s[i - 1].t) / dt : 1.0;
            return value(s[i - 1]) + u * (value(s[i]) - value(s[i - 1]));
        }
    }
    return kTackNaN;
}

std::size_t index_at(const std::vector<TackSample>& s, double t) {
    std::size_t i = 0;
    while (i < s.size() && s[i].t < t) ++i;
    return i;
}

}  // namespace

namespace {

// The rows of a steady polar CSV whose cells `keep` accepts.
template <class Keep>
std::vector<PolarBeat> polar_rows(const std::filesystem::path& csv, Keep keep) {
    std::ifstream in(csv);
    if (!in) throw std::runtime_error("cannot read polar file '" + csv.string() + "'");
    std::vector<PolarBeat> rows;
    std::string line;
    std::getline(in, line);
    while (std::getline(in, line)) {
        std::vector<std::string> f;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) f.push_back(cell);
        if (f.size() < 18 || !keep(f)) continue;
        PolarBeat r;
        r.tws = std::stod(f[0]) * 0.514444;
        r.twa = std::stod(f[1]) * kDeg;
        r.trim.mainsheet = std::stod(f[9]);
        r.trim.traveler = std::stod(f[10]);
        r.trim.backstay = std::stod(f[11]);
        r.trim.jib_sheet_port = std::stod(f[12]);
        r.trim.jib_car = std::stod(f[13]);
        r.trim.reef = std::stod(f[14]);
        rows.push_back(r);
    }
    return rows;
}

PolarBeat interpolate_tws(std::vector<PolarBeat> rows, double tws) {
    std::sort(rows.begin(), rows.end(),
              [](const PolarBeat& a, const PolarBeat& b) { return a.tws < b.tws; });
    PolarBeat out = rows.back();
    if (tws <= rows.front().tws) {
        out = rows.front();
    } else {
        for (std::size_t i = 1; i < rows.size(); ++i) {
            if (tws > rows[i].tws) continue;
            const PolarBeat& a = rows[i - 1];
            const PolarBeat& b = rows[i];
            const double u = (tws - a.tws) / (b.tws - a.tws);
            const auto mix = [u](double x, double y) { return x + u * (y - x); };
            out.twa = mix(a.twa, b.twa);
            out.trim.mainsheet = mix(a.trim.mainsheet, b.trim.mainsheet);
            out.trim.traveler = mix(a.trim.traveler, b.trim.traveler);
            out.trim.backstay = mix(a.trim.backstay, b.trim.backstay);
            out.trim.jib_sheet_port = mix(a.trim.jib_sheet_port, b.trim.jib_sheet_port);
            out.trim.jib_car = mix(a.trim.jib_car, b.trim.jib_car);
            out.trim.reef = u < 0.5 ? a.trim.reef : b.trim.reef;
            break;
        }
    }
    out.tws = tws;
    out.trim.jib_sheet_starboard = out.trim.jib_sheet_port;
    return out;
}

}  // namespace

PolarBeat polar_beat(const std::filesystem::path& csv, double tws) {
    const std::vector<PolarBeat> rows =
        polar_rows(csv, [](const std::vector<std::string>& f) { return f[17] == "beat"; });
    if (rows.empty()) throw std::runtime_error("no beat rows in '" + csv.string() + "'");
    return interpolate_tws(rows, tws);
}

PolarBeat polar_fixed(const std::filesystem::path& csv, double tws, double twa) {
    const std::vector<PolarBeat> fixed = polar_rows(
        csv, [](const std::vector<std::string>& f) { return f[17] == "fixed"; });
    const auto at = [&](double a) {
        std::vector<PolarBeat> rows;
        for (const PolarBeat& r : fixed) {
            if (std::abs(r.twa - a) < 0.01 * kDeg) rows.push_back(r);
        }
        return rows;
    };
    const std::vector<PolarBeat> exact = at(twa);
    if (!exact.empty()) return interpolate_tws(exact, tws);
    double below = -1.0;
    double above = -1.0;
    for (const PolarBeat& r : fixed) {
        if (r.twa < twa && r.twa > below) below = r.twa;
        if (r.twa > twa && (above < 0.0 || r.twa < above)) above = r.twa;
    }
    if (below < 0.0 || above < 0.0) {
        throw std::runtime_error("no fixed rows either side of TWA " + std::to_string(twa / kDeg) +
                                 " deg in '" + csv.string() + "'");
    }
    const PolarBeat a = interpolate_tws(at(below), tws);
    const PolarBeat b = interpolate_tws(at(above), tws);
    const double u = (twa - a.twa) / (b.twa - a.twa);
    const auto mix = [u](double x, double y) { return x + u * (y - x); };
    PolarBeat out = a;
    out.twa = twa;
    out.trim.mainsheet = mix(a.trim.mainsheet, b.trim.mainsheet);
    out.trim.traveler = mix(a.trim.traveler, b.trim.traveler);
    out.trim.backstay = mix(a.trim.backstay, b.trim.backstay);
    out.trim.jib_sheet_port = mix(a.trim.jib_sheet_port, b.trim.jib_sheet_port);
    out.trim.jib_sheet_starboard = out.trim.jib_sheet_port;
    out.trim.jib_car = mix(a.trim.jib_car, b.trim.jib_car);
    out.trim.reef = u < 0.5 ? a.trim.reef : b.trim.reef;
    return out;
}

TackProfile measured_tack_profile(double time_factor, bool adaptive) {
    const double f = time_factor;
    TackProfile p;
    p.turn = {{1.25 * f, 15.0 * kDeg}, {6.0 * f, 31.0 * kDeg}};
    p.check = {{3.0 * f, -12.0 * kDeg}, {4.0 * f, -12.0 * kDeg}};
    p.handover = 4.75 * f;
    p.check_lead = adaptive ? 1.0 * f : 0.0;
    p.check_start = 6.0 * f;
    return p;
}

TackResult run_tack(BoatSim& boat, const TackRequest& request) {
    constexpr double dt = Simulation::kFixedDt;
    TackResult out;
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

    // The lazy sheet lies slack, so the crew trims the new one from fully eased.
    boat.set_jib_crew_mode(JibCrewMode::auto_trim);
    Controls sheets = boat.sheets().controls();
    sheets.jib_sheet_starboard = 0.0;
    boat.sheets().set_controls(sheets);

    Simulation& sim = boat.simulation();
    const WindField& wind = *boat.wind();
    const double max_angle = boat.appendages().rudder().actuator().max_angle();
    const double air_density = boat.sails().params().air_density;
    Autopilot pilot(request.autopilot);
    pilot.set_target(request.twa);
    pilot.reset(out.entry.final.autopilot_integral);

    const Vec3 to = wind.sample(Vec3::Zero(), 0.0);
    const double to_norm = std::hypot(to.x(), to.y());
    const Vec3 upwind(-to.x() / to_norm, -to.y() / to_norm, 0.0);

    const double t0 = sim.time() + request.lead_in;
    const double heading0 = heading_of(sim.state());
    const double entry_rudder = out.entry.rudder;
    const double entry_heading_twa = out.entry.heading_twa;
    const long long sample_every =
        std::max<long long>(1, std::llround(request.sample_interval / dt));
    const long long steps = std::llround((request.lead_in + request.duration) / dt);
    bool handed_over = false;
    std::optional<double> check_t;
    double check_rudder = 0.0;
    double rate_integral = 0.0;
    const TackProfile& profile = request.profile;
    Controls helm = boat.sheets().controls();

    for (long long step = 0; step < steps; ++step) {
        const State& s = sim.state();
        const double t = sim.time() - t0;
        const double yaw_rate = (s.rotation() * s.angular_velocity).z();
        const double remaining = true_wind_angle(s, wind, sim.time()) + entry_heading_twa;
        if (t >= 0.0 && !handed_over) {
            if (request.turn_rate) {
                if (remaining < *request.turn_rate * request.rate_lead) {
                    handed_over = true;
                } else {
                    const double error = *request.turn_rate + yaw_rate;
                    rate_integral += error * dt;
                    helm.tiller = std::clamp(entry_rudder / max_angle + request.rate_gain * error +
                                                 request.rate_integral_gain * rate_integral,
                                             -1.0, 1.0);
                }
            } else {
                if (!check_t) {
                    const double into = -yaw_rate;
                    const bool due = profile.check_lead > 0.0
                                         ? into > 0.0 && remaining < into * profile.check_lead
                                         : t >= profile.check_start;
                    if (due) {
                        check_t = t;
                        check_rudder = boat.appendages().rudder().actuator().command();
                    }
                }
                if (check_t && t - *check_t >= profile.handover) {
                    handed_over = true;
                } else if (check_t) {
                    helm.tiller = piecewise(profile.check, t - *check_t, check_rudder,
                                            -entry_rudder, profile.handover) /
                                  max_angle;
                } else {
                    helm.tiller =
                        piecewise(profile.turn, t, entry_rudder, std::nullopt, 0.0) / max_angle;
                }
            }
            if (handed_over) {
                const double integral = pilot.integral();
                pilot.set_target(-request.twa);
                pilot.reset(-integral);
            }
        }
        if (t < 0.0 || handed_over) {
            helm.tiller = pilot.update(dt, course_true_wind_angle(s, wind, sim.time()), yaw_rate);
        }
        boat.appendages().set_controls(helm);
        boat.step();
        const State& n = sim.state();
        if (!finite(n) || !std::isfinite(boat.appendages().rudder_angle())) {
            out.finite = false;
            break;
        }
        if ((step + 1) % sample_every != 0) continue;
        const Mat3 rn = n.rotation();
        const Vec3 v = n.world_linear_velocity();
        TackSample sm;
        sm.t = sim.time() - t0;
        sm.heading_twa = true_wind_angle(n, wind, sim.time());
        sm.course_twa = course_true_wind_angle(n, wind, sim.time());
        sm.heading_change = -std::remainder(heading_of(n) - heading0, 2.0 * std::numbers::pi);
        sm.bsp = std::hypot(v.x(), v.y());
        sm.vmg = v.dot(upwind);
        sm.heel = heel_angle(rn);
        sm.yaw_rate = -(rn * n.angular_velocity).z();
        sm.rudder = boat.appendages().rudder_angle();
        const SailSetResult& sails = boat.sails().last_result();
        double area = 0.0;
        for (const SailState& st : sails.sails) area += st.area;
        const double aws = apparent_wind(n, boat.rig_point(), wind, sim.time()).aws;
        const double q = 0.5 * air_density * aws * aws * area;
        const Vec3 force = sails.wrench.force + boat.windage().last_result().wrench.force;
        sm.thrust_coefficient = q > 0.0 ? force.x() / q : 0.0;
        sm.side_coefficient = q > 0.0 ? force.y() / q : 0.0;
        sm.jib_sheet_port = boat.sheets().controls().jib_sheet_port;
        sm.jib_sheet_starboard = boat.sheets().controls().jib_sheet_starboard;
        sm.crew_y = boat.mass_model().crew_position().y();
        out.samples.push_back(sm);
    }
    out.metrics = tack_metrics(out.entry, out.samples, request.heading_tolerance);
    return out;
}

TackMetrics tack_metrics(const SteadyResult& entry, const std::vector<TackSample>& s,
                         double heading_tolerance) {
    TackMetrics m;
    m.entry_bsp = entry.bsp;
    m.entry_vmg = entry.vmg;
    m.entry_heel = entry.heel;
    m.entry_heading_twa = entry.heading_twa;
    m.entry_rudder = entry.rudder;
    if (s.empty()) return m;

    double x_sum = 0.0;
    double y_sum = 0.0;
    int lead = 0;
    for (const TackSample& p : s) {
        if (p.t >= 0.0) break;
        x_sum += p.thrust_coefficient;
        y_sum += p.side_coefficient;
        ++lead;
    }
    if (lead > 0) {
        m.entry_thrust_coefficient = x_sum / lead;
        m.entry_side_coefficient = y_sum / lead;
    }
    const std::size_t i0 = index_at(s, 0.0);
    if (i0 >= s.size()) return m;

    const auto heading_twa = [](const TackSample& p) { return p.heading_twa; };
    const auto bsp = [](const TackSample& p) { return p.bsp; };
    std::size_t htw_index = 0;
    m.head_to_wind_time = first_crossing(s, i0, heading_twa, 0.0, true, &htw_index);
    m.speed_at_head_to_wind = value_at(s, m.head_to_wind_time, bsp);
    if (std::isfinite(m.head_to_wind_time)) {
        m.duration = first_crossing(s, htw_index, heading_twa,
                                    -(entry.heading_twa - heading_tolerance), true);
    }

    const double t_end = s.back().t;
    double hc = 0.0;
    double ct = 0.0;
    int n_end = 0;
    double peak_hc = -1e9;
    double peak_rate = -1e9;
    double min_bsp = 1e9;
    double min_t = kTackNaN;
    double lost = 0.0;
    for (std::size_t i = i0; i < s.size(); ++i) {
        const TackSample& p = s[i];
        if (p.t >= t_end - kSettledWindow) {
            hc += p.heading_change;
            ct += p.course_twa;
            ++n_end;
        }
        peak_hc = std::max(peak_hc, p.heading_change);
        peak_rate = std::max(peak_rate, p.yaw_rate);
        if (p.bsp < min_bsp) {
            min_bsp = p.bsp;
            min_t = p.t;
        }
        if (i > i0) lost += (entry.vmg - p.vmg) * (p.t - s[i - 1].t);
    }
    m.heading_change = hc / n_end;
    m.course_change = entry.twa - ct / n_end;
    m.peak_heading_change = peak_hc;
    m.peak_turn_rate = peak_rate;
    m.mean_turn_rate = m.heading_change / m.duration;
    m.min_speed = min_bsp;
    m.min_speed_time = min_t;
    m.recovery_90_time = first_crossing(s, index_at(s, min_t), bsp, 0.9 * entry.bsp, false);
    m.distance_lost = lost;

    if (std::isfinite(m.head_to_wind_time)) {
        double heel_max = -1e9;
        for (std::size_t i = htw_index; i < s.size(); ++i) heel_max = std::max(heel_max, s[i].heel);
        m.heel_overshoot = heel_max - std::abs(entry.heel);
    }

    if (std::isfinite(m.entry_side_coefficient) && m.entry_side_coefficient != 0.0) {
        const double side0 = m.entry_side_coefficient;
        const auto side_rel = [side0](const TackSample& p) { return p.side_coefficient / side0; };
        const auto thrust = [](const TackSample& p) { return p.thrust_coefficient; };
        std::size_t zero_index = 0;
        const double t_zero = first_crossing(s, i0, side_rel, 0.0, true, &zero_index);
        m.side_zero_after_htw = t_zero - m.head_to_wind_time;
        m.side_zero_heading_past = -value_at(s, t_zero, heading_twa);
        if (std::isfinite(t_zero)) {
            m.side_90_after_htw =
                first_crossing(s, zero_index, side_rel, -0.9, true) - m.head_to_wind_time;
        }
        double x_min = 1e9;
        double x_min_t = 0.0;
        double low = 0.0;
        for (std::size_t i = i0; i < s.size() && s[i].t <= kGateWindow; ++i) {
            if (s[i].thrust_coefficient < x_min) {
                x_min = s[i].thrust_coefficient;
                x_min_t = s[i].t;
            }
            if (i > 0 && s[i].thrust_coefficient <= kLowThrust) low += s[i].t - s[i - 1].t;
        }
        m.min_thrust_coefficient = x_min;
        m.low_thrust_duration = low;
        m.thrust_back_after_htw =
            first_crossing(s, index_at(s, x_min_t), thrust, 0.9 * m.entry_thrust_coefficient,
                           false) -
            m.head_to_wind_time;
        m.side_at_new_heading = -value_at(s, m.duration, side_rel);
    }
    return m;
}

}  // namespace sail::harness
