#pragma once

#include <filesystem>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/ref.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <sail/boat_sim.hpp>
#include <sail/controls.hpp>
#include <sail/gusts.hpp>
#include <sail/ocean/heightfield.hpp>

#include "ocean_gpu.hpp"
#include <sail/polar_table.hpp>
#include <sail/sheets.hpp>

namespace sailgd {

// A sailing boat driven by the core BoatSim. The node's transform follows the hull's CG, blended
// between the last two fixed steps, with the frame change of frames.hpp.
//
// Every bound method catches what the core throws: an exception must never unwind into Godot,
// whose own code is built without exception support. A failure is reported with push_error and
// get_last_error(), and leaves the node inert until boat_dir or scene_dir is set again.
//
// scene_dir names a scene directory (res://data/scenes/<name>) whose meta.json and heightmap give
// the seabed the boat can run aground on; empty for none.
class SailBoat : public godot::Node3D {
    GDCLASS(SailBoat, godot::Node3D)

public:
    SailBoat();
    ~SailBoat() override;

    void _process(double delta) override;

    void set_boat_dir(const godot::String& dir);
    godot::String get_boat_dir() const { return boat_dir_; }
    void set_scene_dir(const godot::String& dir);
    godot::String get_scene_dir() const { return scene_dir_; }

    void set_wind_speed_kn(double knots);
    double get_wind_speed_kn() const;
    void set_wind_direction_deg(double from_deg);
    double get_wind_direction_deg() const { return wind_from_deg_; }
    // Standard deviation of the gust speed perturbation, knots, and of the wind shift, degrees.
    void set_gust_strength_kn(double knots);
    double get_gust_strength_kn() const { return gust_params_.sigma_speed_kn; }
    void set_shift_deg(double degrees);
    double get_shift_deg() const { return gust_params_.sigma_dir_deg; }
    void set_puff_scale_m(double metres);
    double get_puff_scale_m() const { return gust_params_.puff_scale_m; }

    // Ratio of the gusty to the mean 10 m wind speed on an n x n grid of cell centres covering a
    // square of side size_m around a Godot-frame point, at the sim's time. Row-major in core
    // order: x east fastest, row 0 the southern edge (the largest Godot z). Empty on bad input.
    godot::PackedFloat32Array get_gust_grid(const godot::Vector3& centre, double size_m,
                                            int n) const;

    // The sea the hull floats on, built from the OceanGpu's amplitudes so that the GPU ocean
    // showing the same OceanGpu matches it; null for flat water. A sailing boat takes the new
    // surface at once and keeps its state; one that has not stepped yet restarts in place on it.
    void set_ocean(const godot::Ref<OceanGpu>& ocean);
    godot::Ref<OceanGpu> get_ocean() const { return ocean_; }
    // s, the simulation time of the pose the node shows, blended between fixed steps as the
    // transform is: the time base for anything drawn with the boat. 0 with no boat.
    double get_sim_time() const;
    // m, the physics water height (Godot Y) under each point's (x, z) at get_sim_time(), in the
    // order given; all 0 for flat water or no boat.
    godot::PackedFloat32Array get_physics_water_heights(
        const godot::PackedVector3Array& points) const;

    // True: the crew releases and trims the jib sheets through a tack or gybe. False: the player
    // does, and the jib backs until the old sheet is released. The crew moves across either way.
    void set_crew_auto_jib(bool on);
    bool get_crew_auto_jib() const { return crew_auto_jib_; }

    void set_tiller(double v);
    double get_tiller() const { return controls_.tiller; }
    void set_mainsheet(double v);
    double get_mainsheet() const { return controls_.mainsheet; }
    void set_traveler(double v);
    double get_traveler() const { return controls_.traveler; }
    void set_backstay(double v);
    double get_backstay() const { return controls_.backstay; }
    void set_jib_sheet_port(double v);
    double get_jib_sheet_port() const { return controls_.jib_sheet_port; }
    void set_jib_sheet_starboard(double v);
    double get_jib_sheet_starboard() const { return controls_.jib_sheet_starboard; }
    void set_jib_car(double v);
    double get_jib_car() const { return controls_.jib_car; }
    void set_reef(double v);
    double get_reef() const { return controls_.reef; }

    bool set_controls_from_dictionary(const godot::Dictionary& controls);
    godot::Dictionary get_controls() const;

    // Restarts at the flat-water equilibrium raised by the sea's height under `position` at t 0.
    bool reset_boat(const godot::Vector3& position, double heading_deg, double speed_mps = 0.0);
    int step_seconds(double seconds);

    bool is_active() const { return boat_ != nullptr; }
    godot::String get_last_error() const { return last_error_; }
    // Besides the sim state it carries bsp_signed_kn (speed along the heading, negative in
    // sternway) and, when the boat has a sim_polar.csv, target_bsp_kn for the current TWS and TWA.
    // Rebuilt only after the simulation, wind or controls change, so every reader in a frame
    // shares one read-only Dictionary.
    godot::Dictionary get_state() const;
    // Wall time per fixed step in microseconds, the mean over the last full second of stepping.
    double get_step_time_us() const { return step_time_us_; }

    // The sail named `sail`, from the latest evaluation. get_sail_strips gives one Dictionary per
    // spanwise strip, foot to head: its angle of attack, coefficients, apparent wind in the
    // mast-normal plane, luff, stall, backed and flutter state. get_sail_pose gives its swing about
    // the luff from where sails.json places it (0 for a sail no sheet trims), its SailTrim::reef,
    // and its tack, head and clew swung and reefed, in this node's local frame. Both are empty
    // with no boat or no such sail.
    godot::Array get_sail_strips(const godot::String& sail) const;
    godot::Dictionary get_sail_pose(const godot::String& sail) const;
    // The sheet of the sheeted sail named `sail` as the sheet controller last set it, in the hull
    // frame as core (x, y, z), the frame of BoatVisual's HullFrame: sheet_point (the boom strop or
    // the clew, swung), lead (the traveler car where it is on its track, or the jib car block of
    // the sheet in use), sheet_length (m, from its control), slack (m, sheet_length less the
    // straight distance, never negative) and luffing. A jib also gets lazy_lead and
    // lazy_sheet_length for its other sheet. Empty with no boat or for an unsheeted sail.
    godot::Dictionary get_sheet_state(const godot::String& sail) const;

    // Not bound; for the extension's visual nodes, which only read. sim_generation() changes
    // whenever a new BoatSim is loaded, so a reader can tell that what it built from sim() is stale.
    const sail::BoatSim* sim() const { return boat_.get(); }
    std::uint64_t sim_generation() const { return generation_; }
    // The current fixed-step state, or null before the simulation has started.
    const sail::State* sim_state() const;
    std::optional<std::size_t> sail_index(const godot::String& name) const;
    // rad about the sail's luff from its sails.json placement, positive taking the clew to port.
    double sail_swing(std::size_t index) const;
    // The geometry the sheet controller swings a sheeted sail with; null for any other sail.
    const sail::SheetGeometry* sail_geometry(std::size_t index) const;

    // The frame maps of frames.hpp for scripts, so no script converts frames by hand. Core
    // points travel in a Vector3 holding core (x, y, z); compass_dir is the horizontal Godot unit
    // vector towards a compass bearing; the bases map core world and hull-frame vectors.
    static godot::Vector3 core_to_godot_point(double x, double y, double z);
    static godot::Vector3 godot_to_core_point(const godot::Vector3& point);
    static godot::Vector3 compass_dir(double bearing_deg);
    static godot::Basis core_to_godot_basis();
    static godot::Basis hull_to_local_basis();
    // The rig's bend under the backstay control, from rig_bend.hpp, for scripts that draw it.
    static double mast_bend_for_backstay(double backstay);
    static double forestay_sag_for_backstay(double backstay);
    static double rig_bow(double s);

protected:
    static void _bind_methods();

private:
    void load();
    // Boats without a calibrated polar, or with a bad one, still sail; they just have no target
    // speed, so a load failure is reported without failing the boat.
    void load_polar(const std::filesystem::path& file);
    void restart_in_place();
    godot::Dictionary build_state() const;
    void apply_wind();
    // s, the simulation's time, or 0 with no boat or before it has started.
    double sim_time() const;
    void apply_controls(const sail::Controls& controls);
    void apply_jib_crew_mode();
    void update_transform();
    int timed_advance(double seconds);
    void fail(const char* what, const char* detail);
    template <typename F>
    bool guarded(const char* what, F&& body);

    godot::String boat_dir_;
    godot::String scene_dir_;
    std::shared_ptr<const sail::Bathymetry> bathymetry_;
    std::unique_ptr<sail::BoatSim> boat_;
    std::shared_ptr<const sail::PolarTable> polar_;
    std::shared_ptr<const sail::WindField> wind_;
    std::shared_ptr<const sail::GustWind> gust_;
    godot::Ref<OceanGpu> ocean_;
    std::shared_ptr<sail::ocean::OceanHeightfield> heightfield_;
    // The overlay's copy of the physics sea, advanced to get_sim_time() rather than the step time.
    mutable std::unique_ptr<sail::ocean::OceanHeightfield> overlay_field_;
    sail::GustParams gust_params_;
    double wind_speed_mps_ = 0.0;
    double wind_from_deg_ = 0.0;
    sail::Controls controls_;
    bool crew_auto_jib_ = true;
    std::optional<std::size_t> main_index_;
    std::optional<std::size_t> jib_index_;
    std::uint64_t generation_ = 0;
    std::optional<std::size_t> sheeted_main_;
    std::optional<std::size_t> sheeted_jib_;
    std::vector<std::optional<sail::SheetGeometry>> geometries_;
    godot::String last_error_;
    double step_time_us_ = 0.0;
    mutable godot::Dictionary state_;
    mutable bool state_stale_ = true;
    double window_wall_us_ = 0.0;
    long window_steps_ = 0;
};

}  // namespace sailgd
