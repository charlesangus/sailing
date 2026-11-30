#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/string.hpp>

#include <sail/rigid_body.hpp>
#include <sail/sails.hpp>
#include <sailvis/cloth.hpp>
#include <sailvis/sail_mesh.hpp>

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
// A reefing sail keeps its current mesh with the pins scaled about the tack, so the cloth gathers
// or stretches through the transition, and swaps to the other mesh once the reef reaches it.
// A headsail gets the mast as a capsule collider, from the dossier's mast windage strips.
class SailCloth : public godot::MeshInstance3D {
    GDCLASS(SailCloth, godot::MeshInstance3D)

public:
    SailCloth();
    ~SailCloth() override;

    // Builds the mesh at rest, so the sail shows before its first step.
    void _ready() override;
    void _process(double delta) override;

    // Steps the cloth by `delta` of wall time at the fixed step, at most max_steps_per_frame steps,
    // the rest dropped, and refreshes the mesh and the node's placement.
    void advance(double delta);

    // Empty finds the nearest SailBoat ancestor.
    void set_boat_path(const godot::NodePath& path);
    godot::NodePath get_boat_path() const { return boat_path_; }
    void set_sail(const godot::String& sail);
    godot::String get_sail() const { return sail_; }
    void set_target_particles(int n);
    int get_target_particles() const { return target_particles_; }
    void set_step_hz(double hz);
    double get_step_hz() const { return step_hz_; }
    void set_max_steps_per_frame(int n);
    int get_max_steps_per_frame() const { return max_steps_per_frame_; }
    void set_pressure_scale(double s);
    double get_pressure_scale() const { return pressure_scale_; }

    bool is_active() const { return active_ != nullptr; }
    bool is_reefed_mesh() const { return active_ == reefed_.get() && reefed_ != nullptr; }
    int get_particle_count() const;
    godot::String get_last_error() const { return last_error_; }
    // Thread CPU time of advance(), us: the mean over the last kCostWindow calls that stepped, and
    // the latest call that stepped.
    double get_frame_cost_us() const { return frame_cost_us_; }
    double get_last_frame_cost_us() const { return last_frame_cost_us_; }
    // Per strip, foot to head: the pressure applied (Pa, before the chordwise shape) and the
    // luff and flutter state it was read with.
    godot::Array get_strip_loads() const;
    // The clew particle in global coordinates.
    godot::Vector3 get_clew_global() const;
    // Whether the extension was built with NDEBUG, as the release presets are; the frame cost is
    // only comparable to the budget in such a build.
    static bool is_release_build();

protected:
    static void _bind_methods();

private:
    struct SailShape {
        sailvis::SailMesh mesh;
        double reef = 1.0;
        std::vector<std::uint32_t> pins;
        std::vector<sail::Vec3> pin_rest;
        std::vector<sailvis::Vec3f> pin_targets;
        // Per triangle: the chordwise shape and the spanwise position between strip centres.
        std::vector<float> chord_weight;
        std::vector<float> span;
        std::vector<float> pressure;
        std::unique_ptr<sailvis::Cloth> cloth;
    };

    struct StripLoad {
        double pascals = 0.0;
        bool luffing = false;
        bool backed = false;
        double flutter = 0.0;
        double flutter_phase = 0.0;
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
    void step_once(const SailBoat& boat);
    void write_mesh();
    void place_node(const SailBoat& boat);
    void fail(const char* what, const char* detail);
    void record_cost(double us);

    godot::NodePath boat_path_;
    godot::String sail_ = "main";
    int target_particles_ = 1000;
    double step_hz_ = 60.0;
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

    godot::Ref<godot::ArrayMesh> array_mesh_;
    godot::PackedVector3Array vertices_;
    godot::PackedVector3Array normals_;
    godot::PackedVector2Array uvs_;
    godot::PackedInt32Array indices_;

    static constexpr int kCostWindow = 60;
    std::array<double, kCostWindow> costs_{};
    int cost_count_ = 0;
    int cost_next_ = 0;
    double frame_cost_us_ = 0.0;
    double last_frame_cost_us_ = 0.0;
};

}  // namespace sailgd
