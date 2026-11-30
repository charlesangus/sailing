#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/string.hpp>

#include <sail/rigid_body.hpp>
#include <sail/sails.hpp>
#include <sailvis/cloth.hpp>
#include <sailvis/sail_mesh.hpp>
#include <sailvis/telltale.hpp>

namespace sailgd {

class SailBoat;

// One sail of a SailBoat as XPBD cloth, shaped by the sim's aero load and never feeding back.
//
// The cloth lives in the hull frame. Each fixed step it pins the luff where sails.json puts it and
// the foot and clew where the sheet has swung them, loads every triangle with the pressure of the
// strip of the sail it lies in, and steps sailvis; each frame that stepped, the mesh is rewritten
// with normals and chord/span UVs. The node places itself on the boat with the hull-frame map of
// frames.hpp, so its vertices are hull-frame points.
//
// Pressure on a strip is the dynamic pressure of its apparent wind in the mast-normal plane times
// its normal-force coefficient Cn = Cl cos(aoa) + Cd sin(aoa), which carries the sign that puts
// the load on the leeward face, reversed when the strip is backed. Spanwise it is interpolated
// between the strip centres; chordwise it is shaped by sqrt((1 - u) / (u + u0)), a flat plate's
// leading-edge-heavy loading softened at the luff, normalised so the sail's area-weighted mean
// pressure is the strips'.
//
// A luffing strip adds an oscillating pressure in a band at the luff, at the sim's flutter phase,
// growing from a bubble to flogging as its angle of attack falls to zero; a stalled strip adds a
// smaller one at the leech. Both scale with the strip's dynamic pressure and are computed once per
// strip, so the per-triangle cost is two multiply-adds.
//
// Telltales ride on the cloth: pairs of short verlet ribbons, one on each face, at three heights
// along the jib's luff and at four along the main's leech. Each is rooted once, at build, on the
// cloth particle nearest its place in the sail's chord/span coordinates. Every stepped frame the
// state function of sailvis maps the strip angle of attack, interpolated to the telltale's height,
// to streaming, lifting, stalling or curling, and the ribbon follows it on the main thread in
// finish(), on a clock that advances with the cloth's steps at a rate set by the sim's apparent
// wind speed. They are drawn as one ribbon surface on a child node, red on the port face and green
// on the starboard.
//
// A reefing sail keeps its current mesh with the pins scaled about the tack, so the cloth gathers
// or stretches through the transition, and swaps to the other mesh once the reef reaches it.
// A headsail gets the mast as a capsule collider, from the dossier's mast windage strips.
//
// The sails of one boat step together: everything that reads the sim or the scene is gathered on
// the main thread, each sail's Cloth::step then runs on its own thread (the caller's and Godot's
// WorkerThreadPool's), and the meshes are written on the main thread once all have joined. Each
// cloth touches only its own state while stepping, so the result does not depend on the threads.
// Under _process the first of a boat's processing cloths to run in a frame advances them all and
// the rest skip that frame, so no node waits on a sibling whose turn may not have come.
class SailCloth : public godot::MeshInstance3D {
    GDCLASS(SailCloth, godot::MeshInstance3D)

public:
    SailCloth();
    ~SailCloth() override;

    // Builds the mesh at rest, so the sail shows before its first step.
    void _ready() override;
    void _enter_tree() override;
    void _exit_tree() override;
    void _process(double delta) override;

    // Steps the cloth by `delta` of wall time at the fixed step, at most max_steps_per_frame steps,
    // the rest dropped, and refreshes the mesh and the node's placement.
    void advance(double delta);
    // advance() for several cloths at once, their steps run in parallel. Entries that are not
    // SailCloth nodes are ignored.
    static void advance_group(const godot::Array& cloths, double delta);

    // Empty finds the nearest SailBoat ancestor.
    void set_boat_path(const godot::NodePath& path);
    godot::NodePath get_boat_path() const { return boat_path_; }
    void set_sail(const godot::String& sail);
    godot::String get_sail() const { return sail_; }
    void set_target_particles(int n);
    int get_target_particles() const { return target_particles_; }
    void set_step_hz(double hz);
    double get_step_hz() const { return step_hz_; }
    void set_substep_hz(double hz);
    double get_substep_hz() const { return substep_hz_; }
    // The rate the active cloth actually substeps a fixed step at, after the cloth's substep cap.
    double get_effective_substep_hz() const;
    void set_max_steps_per_frame(int n);
    int get_max_steps_per_frame() const { return max_steps_per_frame_; }
    void set_pressure_scale(double s);
    double get_pressure_scale() const { return pressure_scale_; }

    bool is_active() const { return active_ != nullptr; }
    bool is_reefed_mesh() const { return active_ == reefed_.get() && reefed_ != nullptr; }
    int get_particle_count() const;
    godot::String get_last_error() const { return last_error_; }
    // This sail's CPU time per advance, us, summed over the threads it ran on: the mean over the
    // last 60 advances that stepped, and the latest one that stepped.
    double get_frame_cost_us() const { return own_cost_.mean; }
    double get_last_frame_cost_us() const { return own_cost_.last; }
    // Wall time of the whole advance this cloth last took part in, us, gathering and mesh writing
    // included: what the frame waited for all the cloths stepped with it. Mean and latest, as above.
    double get_group_cost_us() const { return group_cost_.mean; }
    double get_last_group_cost_us() const { return group_cost_.last; }
    // Per strip, foot to head: the pressure applied (Pa, before the chordwise shape) and the
    // luff and flutter state it was read with.
    godot::Array get_strip_loads() const;
    // Per telltale, in the order of build: the TelltaleState it was last stepped in.
    godot::PackedInt32Array get_telltale_states() const;
    // The clew particle in global coordinates.
    godot::Vector3 get_clew_global() const;
    // Whether the extension was built with NDEBUG, as the release presets are; the frame cost is
    // only comparable to the budget in such a build.
    static bool is_release_build();

protected:
    static void _bind_methods();

private:
    struct Telltale {
        std::uint32_t root = 0;
        // The particles a little toward the luff and toward the leech of the root, for the local
        // chord direction.
        std::uint32_t behind = 0;
        std::uint32_t ahead = 0;
        float v = 0.0f;
        // +1 on the port face, -1 on the starboard.
        float side = 1.0f;
        float length = 0.1f;
        sailvis::TelltaleRole role = sailvis::TelltaleRole::jib_luff;
        sailvis::TelltaleState state = sailvis::TelltaleState::streaming;
        sailvis::Ribbon ribbon;
        bool primed = false;
    };

    struct SailShape {
        sailvis::SailMesh mesh;
        std::vector<Telltale> telltales;
        double reef = 1.0;
        std::vector<std::uint32_t> pins;
        std::vector<sail::Vec3> pin_rest;
        std::vector<sailvis::Vec3f> pin_targets;
        // Per triangle: the chordwise shape and the spanwise position between strip centres.
        std::vector<float> chord_weight;
        std::vector<float> span;
        std::vector<float> luff_band;
        std::vector<float> leech_band;
        std::vector<float> pressure;
        std::unique_ptr<sailvis::Cloth> cloth;
    };

    struct CostWindow {
        static constexpr int kSize = 60;
        std::array<double, kSize> samples{};
        int count = 0;
        int next = 0;
        double mean = 0.0;
        double last = 0.0;
        void record(double us);
        void reset() { *this = CostWindow{}; }
    };

    struct StripLoad {
        double pascals = 0.0;
        bool luffing = false;
        bool backed = false;
        double flutter = 0.0;
        double flutter_phase = 0.0;
        double aoa = 0.0;
        double aws = 0.0;
        // Whether the wind meets the sail's starboard face, backing included.
        bool wind_on_starboard = true;
        double luff_osc = 0.0;
        double leech_osc = 0.0;
    };

    SailBoat* find_boat() const;
    void build(const SailBoat& boat);
    void ensure_built(const SailBoat& boat);
    std::unique_ptr<SailShape> make_shape(const sail::SailSpec& spec, double reef) const;
    void start_cloth(SailShape& shape, const SailBoat& boat, double swing);
    void choose_shape(const SailBoat& boat, double reef, double swing);
    void place_pins(SailShape& shape, const SailBoat& boat, double reef, double swing);
    void read_loads(const SailBoat& boat);
    void apply_pressure(SailShape& shape);
    void gather(const SailBoat& boat);
    // The three phases of an advance: prepare() and finish() on the main thread, run_steps() on
    // any thread, touching nothing but the active cloth and the pending_* fields.
    void prepare(double delta);
    void run_steps();
    void finish();
    static void run_steps_task(void* cloth);
    static void advance_cloths(const std::vector<SailCloth*>& cloths, double delta);
    void write_mesh();
    void setup_telltale_buffers(const SailShape& shape);
    void step_telltales();
    void write_telltales();
    void place_node(const SailBoat& boat);
    void fail(const char* what, const char* detail);

    godot::NodePath boat_path_;
    godot::String sail_ = "main";
    int target_particles_ = 1000;
    double step_hz_ = 60.0;
    double substep_hz_ = 480.0;
    int max_steps_per_frame_ = 2;
    double pressure_scale_ = 1.0;

    std::uint64_t built_generation_ = 0;
    bool built_ = false;
    bool failed_ = false;
    std::uint64_t failed_generation_ = 0;
    godot::String last_error_;
    std::size_t index_ = 0;
    sailvis::SailKind kind_ = sailvis::SailKind::main;
    sail::Vec3 tack_ = sail::Vec3::Zero();
    std::unique_ptr<SailShape> full_;
    std::unique_ptr<SailShape> reefed_;
    SailShape* active_ = nullptr;
    std::optional<sailvis::Capsule> mast_;
    std::array<StripLoad, sail::kSailStrips> loads_{};
    double accumulator_ = 0.0;

    SailBoat* pending_boat_ = nullptr;
    int pending_steps_ = 0;
    float pending_dt_ = 0.0f;
    double pending_cpu_us_ = 0.0;
    std::string pending_error_;
    std::uint64_t group_frame_ = ~std::uint64_t{0};

    godot::Ref<godot::ArrayMesh> array_mesh_;
    godot::PackedVector3Array vertices_;
    godot::PackedVector3Array normals_;
    godot::PackedVector2Array uvs_;
    godot::PackedInt32Array indices_;

    sailvis::TelltaleBands bands_;
    godot::MeshInstance3D* telltale_node_ = nullptr;
    godot::Ref<godot::ArrayMesh> telltale_mesh_;
    godot::PackedVector3Array telltale_vertices_;
    godot::PackedVector3Array telltale_normals_;
    godot::PackedColorArray telltale_colors_;
    godot::PackedInt32Array telltale_indices_;
    double ribbon_clock_ = 0.0;

    CostWindow own_cost_;
    CostWindow group_cost_;
};

}  // namespace sailgd
