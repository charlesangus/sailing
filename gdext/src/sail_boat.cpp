#include "sail_boat.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <numbers>
#include <string>
#include <utility>

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <sail/foil.hpp>
#include <sail/harness/autopilot.hpp>
#include <sail/polar_table.hpp>
#include <sail/wind.hpp>

#include "frames.hpp"
#include "rig_bend.hpp"

namespace sailgd {

namespace {

constexpr double kKnot = 1852.0 / 3600.0;
constexpr double kDeg = std::numbers::pi / 180.0;

double to_deg(double rad) { return rad / kDeg; }

double wrap_360(double deg) {
    const double w = std::fmod(deg, 360.0);
    return w < 0.0 ? w + 360.0 : w;
}

// The angle of attack at which the sail's coefficient table is tuned, for the wind the sail sees now.
double optimum_aoa_deg(const sail::BoatSim& boat, std::size_t index, const sail::SheetedSailState& st) {
    return to_deg(boat.sails().params().sails.at(index).coefficients->optimum_aoa(st.wind.awa_sail));
}

bool finite(const sail::State& s) {
    return s.position.allFinite() && s.orientation.coeffs().allFinite() &&
           s.linear_velocity.allFinite() && s.angular_velocity.allFinite();
}

std::filesystem::path to_path(const godot::String& s) {
    const godot::CharString utf8 = s.utf8();
    return std::filesystem::path(std::u8string(reinterpret_cast<const char8_t*>(utf8.get_data())));
}

godot::String globalize(const godot::String& dir) {
    return dir.begins_with("res://") || dir.begins_with("user://")
               ? godot::ProjectSettings::get_singleton()->globalize_path(dir)
               : dir;
}

godot::String to_godot(const std::string& s) {
    return godot::String::utf8(s.data(), static_cast<int64_t>(s.size()));
}

}  // namespace

SailBoat::SailBoat() : wind_(std::make_shared<const sail::UniformWind>(0.0, 0.0)) {}

SailBoat::~SailBoat() = default;

template <typename F>
bool SailBoat::guarded(const char* what, F&& body) {
    try {
        std::forward<F>(body)();
        return true;
    } catch (const std::exception& e) {
        fail(what, e.what());
    } catch (...) {
        fail(what, "unknown exception");
    }
    return false;
}

void SailBoat::fail(const char* what, const char* detail) {
    boat_.reset();
    state_stale_ = true;
    last_error_ = godot::String("SailBoat ") + what + ": " + to_godot(detail);
    godot::UtilityFunctions::push_error(last_error_);
}

void SailBoat::set_boat_dir(const godot::String& dir) {
    boat_dir_ = dir;
    load();
}

void SailBoat::set_scene_dir(const godot::String& dir) {
    scene_dir_ = dir;
    bathymetry_.reset();
    if (!scene_dir_.is_empty()) {
        const bool ok = guarded("load scene", [&] {
            const std::filesystem::path meta = to_path(globalize(scene_dir_)) / "meta.json";
            bathymetry_ = std::make_shared<const sail::Bathymetry>(sail::Bathymetry::load(meta));
        });
        if (!ok) return;
    }
    if (!boat_) {
        load();
        return;
    }
    // A loaded boat only needs the new seabed and a restart, not a second full load.
    guarded("set scene", [&] { boat_->set_bathymetry(bathymetry_); });
    if (boat_) restart_in_place();
}

void SailBoat::load() {
    boat_.reset();
    polar_.reset();
    state_stale_ = true;
    last_error_ = godot::String();
    main_index_.reset();
    jib_index_.reset();
    sheeted_main_.reset();
    sheeted_jib_.reset();
    geometries_.clear();
    if (boat_dir_.is_empty()) return;

    const godot::String global = globalize(boat_dir_);
    std::filesystem::path polar_file;
    guarded("load", [&] {
        const std::filesystem::path dir = to_path(global);
        polar_file = dir / "sim_polar.csv";
        if (!std::filesystem::is_directory(dir)) {
            throw std::runtime_error("boat dir '" + dir.string() + "' is not a directory");
        }
        // BoatSim finds the sail tables at boat_dir/../../sails the same way.
        const std::filesystem::path section_file = dir / ".." / ".." / "foils" / "naca0012.csv";
        auto section =
            std::make_shared<const sail::FoilSection>(sail::FoilSection::load(section_file));
        sail::BoatSimOptions options;
        options.bathymetry = bathymetry_;
        boat_ = sail::BoatSim::load(dir, std::move(section), options);
        if (heightfield_) boat_->set_ocean(heightfield_);
        const auto& specs = boat_->sails().params().sails;
        for (std::size_t i = 0; i < specs.size(); ++i) {
            if (specs[i].name == "main") main_index_ = i;
            if (specs[i].name == "jib") jib_index_ = i;
        }
        geometries_.resize(specs.size());
        const sail::SheetParams& sheets = boat_->sheets().params();
        const auto add_geometry = [&](const sail::SheetedSailParams& p) {
            const std::size_t i = boat_->sails().index(p.sail);
            geometries_[i].emplace(p.tack, p.head, p.clew, p.sheet_point);
            return i;
        };
        sheeted_main_ = add_geometry(sheets.main);
        sheeted_jib_ = add_geometry(sheets.jib);
        ++generation_;
    });
    if (boat_) load_polar(polar_file);
    if (boat_) restart_in_place();
}

void SailBoat::load_polar(const std::filesystem::path& file) {
    polar_.reset();
    try {
        if (!std::filesystem::exists(file)) return;
        polar_ = std::make_shared<const sail::PolarTable>(sail::PolarTable::load(file));
    } catch (const std::exception& e) {
        const godot::String where = godot::String("SailBoat polar '") + to_godot(file.string());
        godot::UtilityFunctions::push_error(where + godot::String("': ") + to_godot(e.what()));
    }
}

std::optional<std::size_t> SailBoat::sail_index(const godot::String& name) const {
    if (!boat_) return std::nullopt;
    const godot::CharString utf8 = name.utf8();
    const std::string wanted(utf8.get_data());
    const auto& specs = boat_->sails().params().sails;
    for (std::size_t i = 0; i < specs.size(); ++i) {
        if (specs[i].name == wanted) return i;
    }
    return std::nullopt;
}

const sail::State* SailBoat::sim_state() const {
    return boat_ && boat_->started() ? &boat_->simulation().state() : nullptr;
}

const sail::SheetGeometry* SailBoat::sail_geometry(std::size_t index) const {
    if (!boat_ || index >= geometries_.size() || !geometries_[index]) return nullptr;
    return &*geometries_[index];
}

double SailBoat::sail_swing(std::size_t index) const {
    const sail::SheetGeometry* g = sail_geometry(index);
    if (!g) return 0.0;
    const sail::SheetController& sheets = boat_->sheets();
    const sail::SheetedSailState& st = index == sheeted_main_ ? sheets.main() : sheets.jib();
    return g->signed_swing_for_chord_angle(st.angle);
}

godot::Array SailBoat::get_sail_strips(const godot::String& sail) const {
    godot::Array out;
    const std::optional<std::size_t> i = sail_index(sail);
    if (!i) return out;
    const auto& sails = boat_->sails().last_result().sails;
    if (*i >= sails.size()) return out;
    for (const sail::SailStrip& strip : sails[*i].strips) {
        godot::Dictionary d;
        d["area_share"] = strip.area_share;
        d["aoa_deg"] = to_deg(strip.aoa);
        d["cl"] = strip.cl;
        d["cd"] = strip.cd;
        d["aws_sail_mps"] = strip.wind.aws_sail;
        d["awa_sail_deg"] = to_deg(strip.wind.awa_sail);
        d["luffing"] = strip.luffing;
        d["stalled"] = strip.stalled;
        d["backed"] = strip.backed;
        d["flutter"] = strip.flutter;
        d["flutter_phase"] = strip.flutter_phase;
        out.push_back(d);
    }
    return out;
}

godot::Dictionary SailBoat::get_sail_pose(const godot::String& sail) const {
    godot::Dictionary d;
    const std::optional<std::size_t> i = sail_index(sail);
    if (!i) return d;
    try {
        const sail::SailSpec& spec = boat_->sails().params().sails.at(*i);
        const double swing = sail_swing(*i);
        const double reef = boat_->sails().trim(*i).reef;
        const sail::SheetGeometry* g = sail_geometry(*i);
        const sail::Vec3 cg = boat_->mass_model().cg();
        const auto place = [&](const sail::Vec3& corner) {
            const sail::Vec3 reefed = spec.tack + reef * (corner - spec.tack);
            const sail::Vec3 swung = g ? g->rotated(reefed, swing) : reefed;
            return frames::body_to_local(swung - cg);
        };
        d["sheeted"] = g != nullptr;
        d["swing_deg"] = to_deg(swing);
        d["reef"] = reef;
        d["tack_local"] = place(spec.tack);
        d["head_local"] = place(spec.head);
        d["clew_local"] = place(spec.clew);
    } catch (const std::exception& e) {
        godot::UtilityFunctions::push_error("SailBoat get_sail_pose: ", to_godot(e.what()));
        d.clear();
    }
    return d;
}

godot::Dictionary SailBoat::get_sheet_state(const godot::String& sail) const {
    godot::Dictionary d;
    const std::optional<std::size_t> i = sail_index(sail);
    const sail::SheetGeometry* g = i ? sail_geometry(*i) : nullptr;
    if (!g) return d;
    const auto hull = [](const sail::Vec3& p) { return godot::Vector3(p.x(), p.y(), p.z()); };
    const sail::SheetController& sheets = boat_->sheets();
    const bool is_main = *i == sheeted_main_;
    const sail::SheetedSailState& st = is_main ? sheets.main() : sheets.jib();
    const sail::Vec3 point = g->sheet_point(sail_swing(*i));
    d["sheet_point"] = hull(point);
    d["lead"] = hull(st.lead);
    d["sheet_length"] = st.sheet_length;
    d["slack"] = std::max(0.0, st.sheet_length - (point - st.lead).norm());
    d["luffing"] = st.luffing;
    if (!is_main) {
        // The track is given on the port side, so a lead to port is the port sheet's.
        const sail::Controls& c = sheets.controls();
        const double lazy = st.lead.y() >= 0.0 ? c.jib_sheet_starboard : c.jib_sheet_port;
        const double shortest = sheets.jib_sheet_range_min();
        const double longest = sheets.jib_sheet_range_max();
        d["lazy_lead"] = hull(sail::Vec3(st.lead.x(), -st.lead.y(), st.lead.z()));
        d["lazy_sheet_length"] = longest - std::clamp(lazy, 0.0, 1.0) * (longest - shortest);
    }
    return d;
}

void SailBoat::restart_in_place() {
    const sail::Vec3 forward = frames::forward_to_world(get_transform().basis);
    const double heading =
        std::hypot(forward.x(), forward.y()) > 1e-9 ? to_deg(std::atan2(forward.x(), forward.y()))
                                                    : 0.0;
    reset_boat(get_position(), heading, 0.0);
}

void SailBoat::set_ocean(const godot::Ref<OceanGpu>& ocean) {
    if (ocean.is_valid() && !ocean->is_configured()) {
        godot::UtilityFunctions::push_error("SailBoat set_ocean: the OceanGpu is not configured");
        return;
    }
    std::shared_ptr<sail::ocean::OceanHeightfield> field;
    if (ocean.is_valid()) {
        try {
            field = std::make_shared<sail::ocean::OceanHeightfield>(*ocean->amplitudes(),
                                                                    ocean->params());
        } catch (const std::exception& e) {
            godot::UtilityFunctions::push_error("SailBoat set_ocean: ", to_godot(e.what()));
            return;
        }
    }
    ocean_ = ocean;
    heightfield_ = std::move(field);
    overlay_field_.reset();
    if (!boat_) return;
    // A boat that has not stepped yet restarts so it floats on the new surface; a sailing one keeps
    // its state, so that a sea following the wind does not stop it.
    const bool sailing = boat_->started() && boat_->simulation().time() > 0.0;
    guarded("set ocean", [&] { boat_->set_ocean(heightfield_); });
    state_stale_ = true;
    if (boat_ && !sailing) restart_in_place();
}

double SailBoat::get_sim_time() const {
    if (!boat_ || !boat_->started()) return 0.0;
    const sail::Simulation& sim = boat_->simulation();
    return std::max(0.0, sim.time() - (1.0 - sim.alpha()) * sail::Simulation::kFixedDt);
}

godot::PackedFloat32Array SailBoat::get_physics_water_heights(
    const godot::PackedVector3Array& points) const {
    godot::PackedFloat32Array heights;
    heights.resize(points.size());
    const double t = get_sim_time();
    // The physics field is only advanced to fixed-step times, and its queries clamp to that
    // bracket, so a twin built from the same amplitudes is advanced to the blended time instead.
    if (boat_ && boat_->ocean() && ocean_.is_valid() && !overlay_field_) {
        try {
            overlay_field_ = std::make_unique<sail::ocean::OceanHeightfield>(*ocean_->amplitudes(),
                                                                             ocean_->params());
        } catch (const std::exception& e) {
            godot::UtilityFunctions::push_error("SailBoat get_physics_water_heights: ",
                                                to_godot(e.what()));
        }
    }
    const bool waves = boat_ && boat_->ocean() && overlay_field_;
    if (waves) overlay_field_->advance_to(t);
    for (int64_t i = 0; i < points.size(); ++i) {
        double h = 0.0;
        if (waves) {
            const sail::Vec3 core = frames::godot_to_world(points[i]);
            h = overlay_field_->height(core.x(), core.y(), t);
        }
        heights[i] = static_cast<float>(h);
    }
    return heights;
}

double SailBoat::sim_time() const {
    return boat_ && boat_->started() ? boat_->simulation().time() : 0.0;
}

void SailBoat::apply_wind() {
    guarded("set wind", [&] {
        auto base = std::make_shared<const sail::LogProfileWind>(wind_speed_mps_, wind_from_deg_);
        auto gust = std::make_shared<sail::GustWind>(std::move(base), gust_params_);
        if (gust_) gust->continue_advection(*gust_, sim_time());
        gust_ = std::move(gust);
        wind_ = gust_;
        if (boat_) boat_->set_wind(wind_);
    });
    state_stale_ = true;
}

void SailBoat::set_wind_speed_kn(double knots) {
    if (!std::isfinite(knots) || knots < 0.0) {
        godot::UtilityFunctions::push_error("SailBoat: wind speed must be finite and >= 0 kn");
        return;
    }
    wind_speed_mps_ = knots * kKnot;
    apply_wind();
}

double SailBoat::get_wind_speed_kn() const { return wind_speed_mps_ / kKnot; }

void SailBoat::set_wind_direction_deg(double from_deg) {
    if (!std::isfinite(from_deg)) {
        godot::UtilityFunctions::push_error("SailBoat: wind direction must be finite");
        return;
    }
    wind_from_deg_ = wrap_360(from_deg);
    apply_wind();
}

void SailBoat::set_gust_strength_kn(double knots) {
    if (!std::isfinite(knots) || knots < 0.0) {
        godot::UtilityFunctions::push_error("SailBoat: gust strength must be finite and >= 0 kn");
        return;
    }
    gust_params_.sigma_speed_kn = knots;
    apply_wind();
}

void SailBoat::set_shift_deg(double degrees) {
    if (!std::isfinite(degrees) || degrees < 0.0) {
        godot::UtilityFunctions::push_error("SailBoat: wind shift must be finite and >= 0 deg");
        return;
    }
    gust_params_.sigma_dir_deg = degrees;
    apply_wind();
}

void SailBoat::set_puff_scale_m(double metres) {
    if (!std::isfinite(metres) || metres <= 0.0) {
        godot::UtilityFunctions::push_error("SailBoat: puff scale must be finite and > 0 m");
        return;
    }
    gust_params_.puff_scale_m = metres;
    apply_wind();
}

godot::PackedFloat32Array SailBoat::get_gust_grid(const godot::Vector3& centre, double size_m,
                                                  int n) const {
    godot::PackedFloat32Array out;
    if (!gust_ || n < 1 || n > 1024 || !std::isfinite(size_m) || size_m <= 0.0) {
        godot::UtilityFunctions::push_error("SailBoat get_gust_grid: no gust field or bad size");
        return out;
    }
    const sail::Vec3 at = frames::godot_to_world(centre);
    out.resize(static_cast<int64_t>(n) * n);
    try {
        gust_->sample_speed_ratio_grid(at.x(), at.y(), size_m, n, sim_time(), out.ptrw());
    } catch (const std::exception& e) {
        godot::UtilityFunctions::push_error("SailBoat get_gust_grid: ", e.what());
        out.clear();
    }
    return out;
}

void SailBoat::apply_controls(const sail::Controls& controls) {
    controls_ = sail::clamped(controls);
    if (boat_) guarded("set controls", [&] { boat_->set_controls(controls_); });
    state_stale_ = true;
}

void SailBoat::set_crew_auto_jib(bool on) {
    crew_auto_jib_ = on;
    apply_jib_crew_mode();
    state_stale_ = true;
}

void SailBoat::apply_jib_crew_mode() {
    if (!boat_) return;
    boat_->set_jib_crew_mode(crew_auto_jib_ ? sail::JibCrewMode::auto_trim
                                            : sail::JibCrewMode::manual);
}

#define SAILGD_CONTROL_SETTER(name)          \
    void SailBoat::set_##name(double v) {    \
        sail::Controls c = controls_;        \
        c.name = v;                          \
        apply_controls(c);                   \
    }

SAILGD_CONTROL_SETTER(tiller)
SAILGD_CONTROL_SETTER(mainsheet)
SAILGD_CONTROL_SETTER(traveler)
SAILGD_CONTROL_SETTER(backstay)
SAILGD_CONTROL_SETTER(jib_sheet_port)
SAILGD_CONTROL_SETTER(jib_sheet_starboard)
SAILGD_CONTROL_SETTER(jib_car)
SAILGD_CONTROL_SETTER(reef)

#undef SAILGD_CONTROL_SETTER

bool SailBoat::set_controls_from_dictionary(const godot::Dictionary& controls) {
    sail::Controls c = controls_;
    bool ok = true;
    const godot::Array keys = controls.keys();
    for (int64_t i = 0; i < keys.size(); ++i) {
        const godot::String key = keys[i];
        const godot::Variant value = controls[keys[i]];
        if (value.get_type() != godot::Variant::FLOAT && value.get_type() != godot::Variant::INT) {
            godot::UtilityFunctions::push_error("SailBoat: control '", key, "' is not a number");
            ok = false;
            continue;
        }
        const double v = value;
        if (key == "tiller") c.tiller = v;
        else if (key == "mainsheet") c.mainsheet = v;
        else if (key == "traveler") c.traveler = v;
        else if (key == "backstay") c.backstay = v;
        else if (key == "jib_sheet") c.jib_sheet_port = c.jib_sheet_starboard = v;
        else if (key == "jib_sheet_port") c.jib_sheet_port = v;
        else if (key == "jib_sheet_starboard") c.jib_sheet_starboard = v;
        else if (key == "jib_car") c.jib_car = v;
        else if (key == "reef") c.reef = v;
        else {
            godot::UtilityFunctions::push_error("SailBoat: unknown control '", key, "'");
            ok = false;
        }
    }
    apply_controls(c);
    return ok;
}

godot::Vector3 SailBoat::core_to_godot_point(double x, double y, double z) {
    return frames::world_to_godot(sail::Vec3(x, y, z));
}

godot::Vector3 SailBoat::godot_to_core_point(const godot::Vector3& point) {
    const sail::Vec3 v = frames::godot_to_world(point);
    return godot::Vector3(static_cast<godot::real_t>(v.x()), static_cast<godot::real_t>(v.y()),
                          static_cast<godot::real_t>(v.z()));
}

godot::Vector3 SailBoat::compass_dir(double bearing_deg) {
    return frames::world_to_godot(frames::compass_to_world(bearing_deg * kDeg));
}

godot::Basis SailBoat::core_to_godot_basis() { return frames::to_basis(frames::world_map()); }

godot::Basis SailBoat::hull_to_local_basis() { return frames::to_basis(frames::body_map()); }

double SailBoat::mast_bend_for_backstay(double backstay) { return rig_bend::mast_bend(backstay); }

double SailBoat::forestay_sag_for_backstay(double backstay) {
    return rig_bend::forestay_sag(backstay);
}

double SailBoat::rig_bow(double s) { return rig_bend::bow(s); }

godot::Dictionary SailBoat::get_controls() const {
    godot::Dictionary d;
    d["tiller"] = controls_.tiller;
    d["mainsheet"] = controls_.mainsheet;
    d["traveler"] = controls_.traveler;
    d["backstay"] = controls_.backstay;
    d["jib_sheet_port"] = controls_.jib_sheet_port;
    d["jib_sheet_starboard"] = controls_.jib_sheet_starboard;
    d["jib_car"] = controls_.jib_car;
    d["reef"] = controls_.reef;
    return d;
}

bool SailBoat::reset_boat(const godot::Vector3& position, double heading_deg, double speed_mps) {
    if (!boat_) {
        godot::UtilityFunctions::push_error("SailBoat reset_boat: no boat loaded");
        return false;
    }
    if (!std::isfinite(heading_deg) || !std::isfinite(speed_mps)) {
        godot::UtilityFunctions::push_error("SailBoat reset_boat: heading and speed must be finite");
        return false;
    }
    const bool ok = guarded("reset_boat", [&] {
        boat_->reset();
        boat_->set_wind(wind_);
        boat_->set_controls(controls_);
        apply_jib_crew_mode();
        sail::State initial = boat_->equilibrium().pose;
        const sail::Vec3 at = frames::godot_to_world(position);
        const double yaw = (90.0 - heading_deg) * kDeg;
        initial.orientation =
            (sail::Quat(Eigen::AngleAxisd(yaw, sail::Vec3::UnitZ())) * initial.orientation)
                .normalized();
        initial.position.x() = at.x();
        initial.position.y() = at.y();
        if (const auto& field = boat_->ocean()) {
            field->advance_to(0.0);
            initial.position.z() += field->height(at.x(), at.y(), 0.0);
        }
        initial.linear_velocity = sail::Vec3(speed_mps, 0.0, 0.0);
        initial.angular_velocity = sail::Vec3::Zero();
        boat_->start(initial);
    });
    if (ok) update_transform();
    return ok;
}

void SailBoat::_process(double delta) {
    if (!boat_ || godot::Engine::get_singleton()->is_editor_hint()) return;
    const bool ok = guarded("step", [&] {
        timed_advance(delta);
        if (!finite(boat_->simulation().state())) {
            throw std::runtime_error("the simulation state is not finite");
        }
    });
    if (ok) update_transform();
}

int SailBoat::step_seconds(double seconds) {
    if (!boat_ || !std::isfinite(seconds) || seconds <= 0.0) return 0;
    // Simulation::advance drops what exceeds kMaxSubsteps per call, so feed it no more than that.
    constexpr double kChunk = sail::Simulation::kMaxSubsteps * sail::Simulation::kFixedDt;
    int steps = 0;
    guarded("step_seconds", [&] {
        double left = seconds;
        while (left > 0.0) {
            const double dt = left < kChunk ? left : kChunk;
            steps += timed_advance(dt);
            left -= dt;
            if (!finite(boat_->simulation().state())) {
                throw std::runtime_error("the simulation state is not finite");
            }
        }
    });
    if (boat_) update_transform();
    return steps;
}

int SailBoat::timed_advance(double seconds) {
    const auto start = std::chrono::steady_clock::now();
    const int steps = boat_->advance(seconds);
    const auto wall = std::chrono::steady_clock::now() - start;
    // The jib crew works the sheets inside the core; without this the next control setter would
    // push the player's stale sheet values back over the crew's.
    controls_.jib_sheet_port = boat_->sheets().controls().jib_sheet_port;
    controls_.jib_sheet_starboard = boat_->sheets().controls().jib_sheet_starboard;
    if (steps <= 0) return steps;
    window_wall_us_ += std::chrono::duration<double, std::micro>(wall).count();
    window_steps_ += steps;
    const double simulated_s = static_cast<double>(window_steps_) * sail::Simulation::kFixedDt;
    if (simulated_s >= 1.0 || step_time_us_ == 0.0) {
        step_time_us_ = window_wall_us_ / static_cast<double>(window_steps_);
        if (simulated_s >= 1.0) {
            window_wall_us_ = 0.0;
            window_steps_ = 0;
        }
    }
    return steps;
}

void SailBoat::update_transform() {
    state_stale_ = true;
    if (!boat_) return;
    guarded("update transform", [&] {
        const sail::Simulation& sim = boat_->simulation();
        const double a = sim.alpha();
        const sail::State& p = sim.previous_state();
        const sail::State& c = sim.state();
        const sail::Vec3 position = p.position + a * (c.position - p.position);
        const sail::Quat orientation = p.orientation.slerp(a, c.orientation);
        set_transform(frames::state_to_godot(position, orientation));
    });
}

godot::Dictionary SailBoat::get_state() const {
    if (state_stale_) {
        state_ = build_state();
        // Callers share the cached copy, so none of them may change it under the others.
        state_.make_read_only();
        state_stale_ = false;
    }
    return state_;
}

godot::Dictionary SailBoat::build_state() const {
    godot::Dictionary d;
    d["active"] = boat_ != nullptr;
    if (!boat_) return d;
    try {
        sail::BoatSim& boat = *boat_;
        const sail::Simulation& sim = boat.simulation();
        const sail::State& s = sim.state();
        const double t = sim.time();
        const sail::Mat3 r = s.rotation();
        const sail::Vec3 v = s.world_linear_velocity();
        const double yaw = std::atan2(r(1, 0), r(0, 0));
        const double along = v.x() * std::cos(yaw) + v.y() * std::sin(yaw);
        const double across = -v.x() * std::sin(yaw) + v.y() * std::cos(yaw);
        const double speed = std::hypot(v.x(), v.y());
        const sail::ApparentWind aw = sail::apparent_wind(s, boat.rig_point(), *wind_, t);

        d["time_s"] = t;
        d["bsp_mps"] = speed;
        d["bsp_kn"] = speed / kKnot;
        // Along the heading, so negative in sternway; the instruments derive every speed readout
        // from this one.
        d["bsp_signed_kn"] = along / kKnot;
        d["heading_deg"] = wrap_360(90.0 - to_deg(yaw));
        d["heel_deg"] = to_deg(sail::heel_angle(r));
        // Where the hull-frame origin (DWL midship) sits relative to this node, in node-local axes:
        // the node follows the CG, which moves with the crew.
        d["hull_origin_local"] = frames::body_to_local(-boat.mass_model().cg());
        d["leeway_deg"] = speed > 1e-6 ? to_deg(std::atan2(across, along)) : 0.0;
        d["yaw_rate_dps"] = to_deg((r * s.angular_velocity).z());
        d["awa_deg"] = to_deg(aw.awa);
        d["aws_mps"] = aw.aws;
        d["aws_kn"] = aw.aws / kKnot;
        d["twa_deg"] = to_deg(sail::harness::true_wind_angle(s, *wind_, t));
        const double course_twa_deg =
            to_deg(sail::harness::course_true_wind_angle(s, *wind_, t));
        d["course_twa_deg"] = course_twa_deg;
        d["tws_kn"] = wind_speed_mps_ / kKnot;
        d["twd_deg"] = wind_from_deg_;
        d["has_polar"] = polar_ != nullptr;
        // The polar's twa_deg column is the course TWA the harness held, leeway included.
        if (polar_) {
            d["target_bsp_kn"] = polar_->target_bsp_kn(wind_speed_mps_ / kKnot, course_twa_deg);
        }
        d["rudder_angle_deg"] = to_deg(boat.appendages().rudder_angle());
        d["rudder_hinge_moment_nm"] = boat.appendages().rudder_hinge_moment_Nm();
        // Where the hand holds the tiller; the hinge moment deflects the tiller off it.
        d["tiller_command_deg"] = to_deg(boat.appendages().rudder().tiller().command());
        d["tiller_load_n"] = boat.appendages().tiller_load_N();

        const sail::SheetedSailState& main = boat.sheets().main();
        const sail::SheetedSailState& jib = boat.sheets().jib();
        d["main_angle_deg"] = to_deg(main.angle);
        d["main_aoa_deg"] = to_deg(main.aoa);
        d["main_luffing"] = main.luffing;
        if (main_index_) d["main_optimum_aoa_deg"] = optimum_aoa_deg(boat, *main_index_, main);
        d["jib_angle_deg"] = to_deg(jib.angle);
        d["jib_aoa_deg"] = to_deg(jib.aoa);
        d["jib_luffing"] = jib.luffing;
        if (jib_index_) d["jib_optimum_aoa_deg"] = optimum_aoa_deg(boat, *jib_index_, jib);
        const auto& sails = boat.sails().last_result().sails;
        if (main_index_ && *main_index_ < sails.size()) {
            d["main_stalled"] = sails[*main_index_].stalled;
            d["main_backed"] = sails[*main_index_].backed;
        }
        if (jib_index_ && *jib_index_ < sails.size()) {
            d["jib_stalled"] = sails[*jib_index_].stalled;
            d["jib_backed"] = sails[*jib_index_].backed || jib.backed;
        }

        d["crew_auto_jib"] = crew_auto_jib_;
        d["jib_crew_trimming"] = boat.jib_crew().turning();

        const sail::CrewPosition& crew = boat.crew().position();
        d["crew_to_port_m"] = crew.y;
        d["crew_height_m"] = crew.z;
        d["crew_hiking"] = crew.posture == sail::CrewPosture::hiking;

        const sail::GroundingResult& ground = boat.grounding().last_result();
        d["has_seabed"] = boat.bathymetry() != nullptr;
        d["seabed_contacts"] = static_cast<int64_t>(ground.contacts);
        d["seabed_normal_force_n"] = ground.normal_force;
        if (boat.bathymetry() && boat.bathymetry()->has_seabed()) {
            d["seabed_z_m"] = boat.bathymetry()->height(s.position.x(), s.position.y());
        }
    } catch (const std::exception& e) {
        godot::UtilityFunctions::push_error("SailBoat get_state: ", to_godot(e.what()));
        d["active"] = false;
    } catch (...) {
        godot::UtilityFunctions::push_error("SailBoat get_state: unknown exception");
        d["active"] = false;
    }
    return d;
}

void SailBoat::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    using godot::PropertyInfo;
    using godot::Variant;

    ClassDB::bind_method(D_METHOD("set_boat_dir", "dir"), &SailBoat::set_boat_dir);
    ClassDB::bind_method(D_METHOD("get_boat_dir"), &SailBoat::get_boat_dir);
    ClassDB::bind_method(D_METHOD("set_scene_dir", "dir"), &SailBoat::set_scene_dir);
    ClassDB::bind_method(D_METHOD("get_scene_dir"), &SailBoat::get_scene_dir);
    ClassDB::bind_method(D_METHOD("set_wind_speed_kn", "knots"), &SailBoat::set_wind_speed_kn);
    ClassDB::bind_method(D_METHOD("get_wind_speed_kn"), &SailBoat::get_wind_speed_kn);
    ClassDB::bind_method(D_METHOD("set_wind_direction_deg", "from_deg"),
                         &SailBoat::set_wind_direction_deg);
    ClassDB::bind_method(D_METHOD("get_wind_direction_deg"), &SailBoat::get_wind_direction_deg);

    ClassDB::bind_method(D_METHOD("set_crew_auto_jib", "on"), &SailBoat::set_crew_auto_jib);
    ClassDB::bind_method(D_METHOD("get_crew_auto_jib"), &SailBoat::get_crew_auto_jib);
    ClassDB::bind_method(D_METHOD("set_tiller", "value"), &SailBoat::set_tiller);
    ClassDB::bind_method(D_METHOD("get_tiller"), &SailBoat::get_tiller);
    ClassDB::bind_method(D_METHOD("set_mainsheet", "value"), &SailBoat::set_mainsheet);
    ClassDB::bind_method(D_METHOD("get_mainsheet"), &SailBoat::get_mainsheet);
    ClassDB::bind_method(D_METHOD("set_traveler", "value"), &SailBoat::set_traveler);
    ClassDB::bind_method(D_METHOD("get_traveler"), &SailBoat::get_traveler);
    ClassDB::bind_method(D_METHOD("set_backstay", "value"), &SailBoat::set_backstay);
    ClassDB::bind_method(D_METHOD("get_backstay"), &SailBoat::get_backstay);
    ClassDB::bind_method(D_METHOD("set_jib_sheet_port", "value"), &SailBoat::set_jib_sheet_port);
    ClassDB::bind_method(D_METHOD("get_jib_sheet_port"), &SailBoat::get_jib_sheet_port);
    ClassDB::bind_method(D_METHOD("set_jib_sheet_starboard", "value"),
                         &SailBoat::set_jib_sheet_starboard);
    ClassDB::bind_method(D_METHOD("get_jib_sheet_starboard"), &SailBoat::get_jib_sheet_starboard);
    ClassDB::bind_method(D_METHOD("set_jib_car", "value"), &SailBoat::set_jib_car);
    ClassDB::bind_method(D_METHOD("get_jib_car"), &SailBoat::get_jib_car);
    ClassDB::bind_method(D_METHOD("set_reef", "value"), &SailBoat::set_reef);
    ClassDB::bind_method(D_METHOD("get_reef"), &SailBoat::get_reef);

    ClassDB::bind_method(D_METHOD("set_controls_from_dictionary", "controls"),
                         &SailBoat::set_controls_from_dictionary);
    ClassDB::bind_method(D_METHOD("get_controls"), &SailBoat::get_controls);
    ClassDB::bind_method(D_METHOD("reset_boat", "position", "heading_deg", "speed_mps"),
                         &SailBoat::reset_boat, DEFVAL(0.0));
    ClassDB::bind_method(D_METHOD("step_seconds", "seconds"), &SailBoat::step_seconds);
    ClassDB::bind_method(D_METHOD("is_active"), &SailBoat::is_active);
    ClassDB::bind_method(D_METHOD("get_last_error"), &SailBoat::get_last_error);
    ClassDB::bind_method(D_METHOD("get_state"), &SailBoat::get_state);
    ClassDB::bind_method(D_METHOD("get_step_time_us"), &SailBoat::get_step_time_us);
    ClassDB::bind_method(D_METHOD("get_sail_strips", "sail"), &SailBoat::get_sail_strips);
    ClassDB::bind_method(D_METHOD("get_sail_pose", "sail"), &SailBoat::get_sail_pose);
    ClassDB::bind_method(D_METHOD("get_sheet_state", "sail"), &SailBoat::get_sheet_state);

    const godot::StringName cls = get_class_static();
    ClassDB::bind_static_method(cls, D_METHOD("core_to_godot_point", "x", "y", "z"),
                                &SailBoat::core_to_godot_point);
    ClassDB::bind_static_method(cls, D_METHOD("godot_to_core_point", "point"),
                                &SailBoat::godot_to_core_point);
    ClassDB::bind_static_method(cls, D_METHOD("compass_dir", "bearing_deg"),
                                &SailBoat::compass_dir);
    ClassDB::bind_static_method(cls, D_METHOD("core_to_godot_basis"),
                                &SailBoat::core_to_godot_basis);
    ClassDB::bind_static_method(cls, D_METHOD("hull_to_local_basis"),
                                &SailBoat::hull_to_local_basis);
    ClassDB::bind_static_method(cls, D_METHOD("mast_bend_for_backstay", "backstay"),
                                &SailBoat::mast_bend_for_backstay);
    ClassDB::bind_static_method(cls, D_METHOD("forestay_sag_for_backstay", "backstay"),
                                &SailBoat::forestay_sag_for_backstay);
    ClassDB::bind_static_method(cls, D_METHOD("rig_bow", "s"), &SailBoat::rig_bow);

    ClassDB::bind_method(D_METHOD("set_gust_strength_kn", "knots"),
                         &SailBoat::set_gust_strength_kn);
    ClassDB::bind_method(D_METHOD("get_gust_strength_kn"), &SailBoat::get_gust_strength_kn);
    ClassDB::bind_method(D_METHOD("set_shift_deg", "degrees"), &SailBoat::set_shift_deg);
    ClassDB::bind_method(D_METHOD("get_shift_deg"), &SailBoat::get_shift_deg);
    ClassDB::bind_method(D_METHOD("set_puff_scale_m", "metres"), &SailBoat::set_puff_scale_m);
    ClassDB::bind_method(D_METHOD("get_puff_scale_m"), &SailBoat::get_puff_scale_m);
    ClassDB::bind_method(D_METHOD("get_gust_grid", "centre", "size_m", "n"),
                         &SailBoat::get_gust_grid);
    ClassDB::bind_method(D_METHOD("set_ocean", "ocean"), &SailBoat::set_ocean);
    ClassDB::bind_method(D_METHOD("get_ocean"), &SailBoat::get_ocean);
    ClassDB::bind_method(D_METHOD("get_sim_time"), &SailBoat::get_sim_time);
    ClassDB::bind_method(D_METHOD("get_physics_water_heights", "points"),
                         &SailBoat::get_physics_water_heights);

    ADD_PROPERTY(PropertyInfo(Variant::STRING, "boat_dir", godot::PROPERTY_HINT_DIR),
                 "set_boat_dir", "get_boat_dir");
    ADD_PROPERTY(PropertyInfo(Variant::STRING, "scene_dir", godot::PROPERTY_HINT_DIR),
                 "set_scene_dir", "get_scene_dir");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_speed_kn"), "set_wind_speed_kn",
                 "get_wind_speed_kn");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_direction_deg"), "set_wind_direction_deg",
                 "get_wind_direction_deg");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "gust_strength_kn"), "set_gust_strength_kn",
                 "get_gust_strength_kn");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "shift_deg"), "set_shift_deg", "get_shift_deg");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "puff_scale_m"), "set_puff_scale_m",
                 "get_puff_scale_m");
    // An OceanGpu is not a Resource, so the property is for scripts only, never saved.
    ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "ocean", godot::PROPERTY_HINT_NONE, "",
                              godot::PROPERTY_USAGE_NONE, "OceanGpu"),
                 "set_ocean", "get_ocean");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "crew_auto_jib"), "set_crew_auto_jib",
                 "get_crew_auto_jib");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "tiller", godot::PROPERTY_HINT_RANGE, "-1,1,0.01"),
                 "set_tiller", "get_tiller");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mainsheet", godot::PROPERTY_HINT_RANGE, "0,1,0.01"),
                 "set_mainsheet", "get_mainsheet");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "traveler", godot::PROPERTY_HINT_RANGE, "-1,1,0.01"),
                 "set_traveler", "get_traveler");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "backstay", godot::PROPERTY_HINT_RANGE, "0,1,0.01"),
                 "set_backstay", "get_backstay");
    ADD_PROPERTY(
        PropertyInfo(Variant::FLOAT, "jib_sheet_port", godot::PROPERTY_HINT_RANGE, "0,1,0.01"),
        "set_jib_sheet_port", "get_jib_sheet_port");
    ADD_PROPERTY(
        PropertyInfo(Variant::FLOAT, "jib_sheet_starboard", godot::PROPERTY_HINT_RANGE, "0,1,0.01"),
        "set_jib_sheet_starboard", "get_jib_sheet_starboard");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "jib_car", godot::PROPERTY_HINT_RANGE, "0,1,0.01"),
                 "set_jib_car", "get_jib_car");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "reef", godot::PROPERTY_HINT_RANGE, "0,1,1"),
                 "set_reef", "get_reef");
}

}  // namespace sailgd
