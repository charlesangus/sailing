#include "sail_cloth.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>

#include <time.h>

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/memory.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <sail/windage.hpp>

#include "frames.hpp"
#include "rig_bend.hpp"
#include "sail_boat.hpp"

namespace sailgd {

namespace {

constexpr double kGravity = 9.81;
// The chordwise shape's softening at the luff, as a fraction of the chord: without it the flat
// plate's inverse-square-root peak would put most of the load on the first row of triangles.
constexpr float kLuffSoftening = 0.05f;
constexpr double kReefMatch = 1e-4;
// The luff bubble and leech flutter act on the chord fractions u < kLuffBand and u > 1 - kLeechBand.
constexpr float kLuffBand = 0.2f;
constexpr float kLeechBand = 0.15f;
// Oscillating pressure as a fraction of the strip's dynamic pressure: the luff bubble from the
// edge of luffing to a fully eased sail, and the leech flutter of a stalled strip.
constexpr double kBubbleMin = 0.25;
constexpr double kBubbleMax = 1.0;
constexpr double kLeechFlutter = 0.15;

sailvis::Vec3f to_f(const sail::Vec3& p) {
    return {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

sail::Vec3 to_d(const sailvis::Vec3f& p) { return sail::Vec3(p.x, p.y, p.z); }

godot::Vector3 to_godot(const sailvis::Vec3f& p) {
    return godot::Vector3(static_cast<godot::real_t>(p.x), static_cast<godot::real_t>(p.y),
                          static_cast<godot::real_t>(p.z));
}

// The mast as the capsule through the dossier's mast windage strips, which are equal-height boxes
// on the mast axis; none with fewer than two, whose spacing would be unknown.
std::optional<sailvis::Capsule> mast_capsule(const sail::WindageParams& windage) {
    std::vector<const sail::WindageBox*> strips;
    for (const sail::WindageBox& b : windage.boxes) {
        if (b.group == sail::WindageGroup::mast) strips.push_back(&b);
    }
    if (strips.size() < 2) return std::nullopt;
    std::sort(strips.begin(), strips.end(), [](const sail::WindageBox* a, const sail::WindageBox* b) {
        return a->centre.z() < b->centre.z();
    });
    const sail::Vec3 low = strips.front()->centre;
    const sail::Vec3 high = strips.back()->centre;
    const double spacing = (high.z() - low.z()) / static_cast<double>(strips.size() - 1);
    if (!(spacing > 0.0)) return std::nullopt;
    const sail::Vec3& area = strips.front()->area;
    const double half = 0.5 * spacing;
    sailvis::Capsule c;
    c.a = to_f(low - sail::Vec3(0.0, 0.0, half));
    c.b = to_f(high + sail::Vec3(0.0, 0.0, half));
    c.radius = static_cast<float>(0.5 * std::max(area.x(), area.y()) / spacing);
    return c;
}

std::optional<std::array<sail::Vec3, 2>> forestay(const sail::WindageParams& windage) {
    for (const sail::WindageWire& w : windage.wires) {
        if (w.name == "forestay") return std::array<sail::Vec3, 2>{w.a, w.b};
    }
    return std::nullopt;
}

// CPU time of the calling thread rather than wall time, so that a sail's own cost reads the same
// on a host busy with other work and is not inflated by waiting for the other sails.
double thread_cpu_us() {
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return static_cast<double>(t.tv_sec) * 1e6 + static_cast<double>(t.tv_nsec) * 1e-3;
}

double wall_us() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double, std::micro>(clock::now().time_since_epoch()).count();
}

constexpr float kTelltaleWidth = 0.025f;
// Lifts the ribbon root clear of the cloth so the two do not z-fight.
constexpr float kTelltaleStandoff = 0.012f;
constexpr double kTelltaleHzPerAws = 0.5;
constexpr double kTelltaleHzMin = 2.0;
constexpr double kTelltaleHzMax = 12.0;
constexpr float kJibTelltaleHeights[] = {0.25f, 0.5f, 0.75f};
constexpr float kMainTelltaleHeights[] = {0.2f, 0.4f, 0.6f, 0.8f};
constexpr float kJibTelltaleU = 0.1f;
constexpr float kMainTelltaleU = 0.96f;
constexpr float kChordProbe = 0.08f;
constexpr float kTelltaleLength = 0.14f;

std::uint32_t nearest_particle(const std::vector<sailvis::SailUV>& uv, float u, float v) {
    u = std::clamp(u, 0.0f, 1.0f);
    std::uint32_t best = 0;
    float best_d = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i < uv.size(); ++i) {
        const float du = uv[i].u - u;
        const float dv = uv[i].v - v;
        const float d = du * du + dv * dv;
        if (d < best_d) {
            best_d = d;
            best = static_cast<std::uint32_t>(i);
        }
    }
    return best;
}

// The SailCloth nodes in the tree, in the order they entered it; touched on the main thread only.
std::vector<SailCloth*>& live_cloths() {
    static std::vector<SailCloth*> cloths;
    return cloths;
}

}  // namespace

SailCloth::SailCloth() { array_mesh_.instantiate(); }

SailCloth::~SailCloth() = default;

void SailCloth::fail(const char* what, const char* detail) {
    active_ = nullptr;
    full_.reset();
    reefed_.reset();
    built_ = false;
    failed_ = true;
    if (const SailBoat* boat = find_boat()) failed_generation_ = boat->sim_generation();
    last_error_ = godot::String("SailCloth ") + what + ": " + godot::String::utf8(detail);
    godot::UtilityFunctions::push_error(last_error_);
}

SailBoat* SailCloth::find_boat() const {
    if (!boat_path_.is_empty()) {
        return godot::Object::cast_to<SailBoat>(get_node_or_null(boat_path_));
    }
    for (godot::Node* n = get_parent(); n != nullptr; n = n->get_parent()) {
        if (SailBoat* boat = godot::Object::cast_to<SailBoat>(n)) return boat;
    }
    return nullptr;
}

std::unique_ptr<SailCloth::SailShape> SailCloth::make_shape(const sail::SailSpec& spec,
                                                            double reef) const {
    auto shape = std::make_unique<SailShape>();
    sailvis::SailMeshParams mp;
    mp.target_particles = target_particles_;
    mp.reef = reef;
    shape->mesh = sailvis::build_sail_mesh(spec, mp);
    shape->reef = reef;
    shape->pins = sailvis::pin_set(shape->mesh, kind_);
    shape->luff_pins = shape->mesh.luff.size();
    for (std::uint32_t p : shape->pins) {
        shape->pin_rest.push_back(to_d(shape->mesh.cloth.positions[p]));
    }
    shape->pin_targets.resize(shape->pins.size());

    const auto& pos = shape->mesh.cloth.positions;
    const auto& uv = shape->mesh.uv;
    const std::size_t nt = shape->mesh.cloth.triangles.size();
    shape->chord_weight.resize(nt);
    shape->span.resize(nt);
    shape->pressure.resize(nt);
    shape->luff_band.resize(nt);
    shape->leech_band.resize(nt);
    double weighted = 0.0;
    double total = 0.0;
    constexpr float strips = static_cast<float>(sail::kSailStrips);
    for (std::size_t t = 0; t < nt; ++t) {
        const auto& tri = shape->mesh.cloth.triangles[t];
        const float u = (uv[tri[0]].u + uv[tri[1]].u + uv[tri[2]].u) / 3.0f;
        const float v = (uv[tri[0]].v + uv[tri[1]].v + uv[tri[2]].v) / 3.0f;
        const float area =
            0.5f * sailvis::length(sailvis::cross(pos[tri[1]] - pos[tri[0]], pos[tri[2]] - pos[tri[0]]));
        const float w = std::sqrt(std::max(0.0f, 1.0f - u) / (u + kLuffSoftening));
        shape->chord_weight[t] = w;
        shape->luff_band[t] = std::max(0.0f, 1.0f - u / kLuffBand);
        shape->leech_band[t] = std::max(0.0f, 1.0f - (1.0f - u) / kLeechBand);
        // In units of strips with strip k's centre at k, clamped so the end strips hold outside.
        shape->span[t] = std::clamp(v * strips - 0.5f, 0.0f, strips - 1.0f);
        weighted += static_cast<double>(area) * w;
        total += area;
    }
    if (!(weighted > 0.0)) throw std::runtime_error("sail mesh has no area");
    const float norm = static_cast<float>(total / weighted);
    for (float& w : shape->chord_weight) w *= norm;

    const bool is_main = kind_ == sailvis::SailKind::main;
    const std::span<const float> heights =
        is_main ? std::span<const float>(kMainTelltaleHeights) : std::span<const float>(kJibTelltaleHeights);
    const float u = is_main ? kMainTelltaleU : kJibTelltaleU;
    for (const float v : heights) {
        for (const float side : {1.0f, -1.0f}) {
            Telltale t;
            t.root = nearest_particle(uv, u, v);
            t.behind = nearest_particle(uv, u - kChordProbe, v);
            t.ahead = nearest_particle(uv, u + kChordProbe, v);
            t.v = v;
            t.side = side;
            t.length = kTelltaleLength;
            t.role = is_main ? sailvis::TelltaleRole::main_leech : sailvis::TelltaleRole::jib_luff;
            shape->telltales.push_back(t);
        }
    }
    return shape;
}

void SailCloth::build(const SailBoat& boat) {
    active_ = nullptr;
    full_.reset();
    reefed_.reset();
    built_ = false;
    const sail::BoatSim& sim = *boat.sim();
    const std::optional<std::size_t> index = boat.sail_index(sail_);
    if (!index) {
        const godot::CharString name = sail_.utf8();
        throw std::runtime_error(std::string("the boat has no sail named '") + name.get_data() + "'");
    }
    index_ = *index;
    const sail::SailSpec& spec = sim.sails().params().sails.at(index_);
    kind_ = spec.coefficients->params().role == sail::SailRole::main ? sailvis::SailKind::main
                                                                     : sailvis::SailKind::headsail;
    tack_ = spec.tack;
    {
        const sail::SailCoefficientParams& cp = spec.coefficients->params();
        bands_ = {cp.luff_aoa, cp.aoa_design, cp.stall_width};
    }
    full_ = make_shape(spec, 1.0);

    const sail::SheetParams& sheets = sim.sheets().params();
    for (const sail::SheetedSailParams* p : {&sheets.main, &sheets.jib}) {
        if (p->sail == spec.name && p->reefed_area_fraction < 1.0) {
            reefed_ = make_shape(spec, std::sqrt(p->reefed_area_fraction));
        }
    }

    mast_ = mast_capsule(sim.windage().params());
    forestay_ = forestay(sim.windage().params());

    accumulator_ = 0.0;
    own_cost_.reset();
    group_cost_.reset();
    built_generation_ = boat.sim_generation();
    built_ = true;
    failed_ = false;
    last_error_ = godot::String();
    set_mesh(array_mesh_);
}

void SailCloth::start_cloth(SailShape& shape, const SailBoat& boat, double swing) {
    sailvis::ClothMesh start = shape.mesh.cloth;
    if (const sail::SheetGeometry* g = boat.sail_geometry(index_)) {
        for (sailvis::Vec3f& p : start.positions) p = to_f(g->rotated(to_d(p), swing));
    }
    sailvis::ClothParams params;
    params.substep_hz = static_cast<float>(substep_hz_);
    shape.cloth = std::make_unique<sailvis::Cloth>(start, shape.pins, params);
    if (mast_ && kind_ == sailvis::SailKind::headsail) {
        bend_mast_collider(boat.get_backstay());
        shape.cloth->set_colliders(mast_collider_);
    }
    for (Telltale& t : shape.telltales) t.primed = false;

    const std::size_t n = start.positions.size();
    uvs_.resize(static_cast<int64_t>(n));
    godot::Vector2* uv = uvs_.ptrw();
    for (std::size_t i = 0; i < n; ++i) {
        uv[i] = godot::Vector2(shape.mesh.uv[i].u, shape.mesh.uv[i].v);
    }
    // Godot's front faces are clockwise and the mesh's counter-clockwise, so two vertices swap
    // to keep the port face, the one the normals point out of, the front.
    const auto& tris = shape.mesh.cloth.triangles;
    indices_.resize(static_cast<int64_t>(tris.size() * 3));
    int32_t* idx = indices_.ptrw();
    for (std::size_t t = 0; t < tris.size(); ++t) {
        idx[3 * t] = static_cast<int32_t>(tris[t][0]);
        idx[3 * t + 1] = static_cast<int32_t>(tris[t][2]);
        idx[3 * t + 2] = static_cast<int32_t>(tris[t][1]);
    }
    vertices_.resize(static_cast<int64_t>(n));
    normals_.resize(static_cast<int64_t>(n));
    setup_telltale_buffers(shape);
    active_ = &shape;
}

void SailCloth::choose_shape(const SailBoat& boat, double reef, double swing) {
    if (active_ == nullptr) {
        SailShape* pick = full_.get();
        if (reefed_ && std::abs(reef - reefed_->reef) < std::abs(reef - full_->reef)) {
            pick = reefed_.get();
        }
        start_cloth(*pick, boat, swing);
        return;
    }
    SailShape* other = active_ == full_.get() ? reefed_.get() : full_.get();
    if (other && std::abs(reef - other->reef) < kReefMatch) {
        active_->cloth.reset();
        start_cloth(*other, boat, swing);
    }
}

void SailCloth::place_pins(SailShape& shape, const SailBoat& boat, double reef, double swing) {
    const double scale = reef / shape.reef;
    const double backstay = boat.get_backstay();
    const sail::SheetGeometry* g = boat.sail_geometry(index_);
    for (std::size_t k = 0; k < shape.pin_rest.size(); ++k) {
        const sail::Vec3 p = tack_ + scale * (shape.pin_rest[k] - tack_);
        sail::Vec3 q = g ? g->rotated(p, swing) : p;
        if (k < shape.luff_pins) q += luff_offset(q, backstay);
        shape.pin_targets[k] = to_f(q);
    }
    shape.cloth->set_pins(shape.pin_targets);
    if (mast_ && kind_ == sailvis::SailKind::headsail) {
        bend_mast_collider(backstay);
        shape.cloth->set_colliders(mast_collider_);
    }
}

sail::Vec3 SailCloth::luff_offset(const sail::Vec3& p, double backstay) const {
    if (kind_ == sailvis::SailKind::main) {
        if (!mast_) return sail::Vec3::Zero();
        const double s = (p.z() - mast_->a.z) / (mast_->b.z - mast_->a.z);
        return sail::Vec3(rig_bend::mast_bend(backstay) * rig_bend::bow(s), 0.0, 0.0);
    }
    if (!forestay_) return sail::Vec3::Zero();
    const sail::Vec3& deck = (*forestay_)[0];
    const sail::Vec3 along = (*forestay_)[1] - deck;
    const double length2 = along.squaredNorm();
    if (!(length2 > 0.0)) return sail::Vec3::Zero();
    sail::Vec3 aft = sail::Vec3(-along.z(), 0.0, along.x()).normalized();
    if (aft.x() > 0.0) aft = -aft;
    const double s = (p - deck).dot(along) / length2;
    return aft * (rig_bend::forestay_sag(backstay) * rig_bend::bow(s));
}

void SailCloth::bend_mast_collider(double backstay) {
    const sailvis::Capsule& straight = *mast_;
    const float bend = static_cast<float>(rig_bend::mast_bend(backstay));
    const auto at = [&](int i) {
        const float s = static_cast<float>(i) / kMastSegments;
        return straight.a + (straight.b - straight.a) * s +
               sailvis::Vec3f{bend * static_cast<float>(rig_bend::bow(s)), 0.0f, 0.0f};
    };
    for (int i = 0; i < kMastSegments; ++i) {
        sailvis::Capsule& c = mast_collider_[static_cast<std::size_t>(i)];
        c.a = at(i);
        c.b = at(i + 1);
        c.radius = straight.radius;
    }
}

void SailCloth::read_loads(const SailBoat& boat) {
    const sail::SailSet& sails = boat.sim()->sails();
    const auto& states = sails.last_result().sails;
    if (index_ >= states.size()) {
        loads_ = {};
        return;
    }
    const double rho = sails.params().air_density;
    const auto& strips = states[index_].strips;
    const auto& coefficients = sails.params().sails[index_].coefficients;
    const double luff_aoa = coefficients ? coefficients->params().luff_aoa : 0.0;
    for (std::size_t k = 0; k < strips.size(); ++k) {
        const sail::SailStrip& s = strips[k];
        const double q = 0.5 * rho * s.wind.aws_sail * s.wind.aws_sail;
        const double cn = s.cl * std::cos(s.aoa) + s.cd * std::sin(s.aoa);
        const double p = pressure_scale_ * q * cn;
        loads_[k].pascals = std::isfinite(p) ? p : 0.0;
        loads_[k].luffing = s.luffing;
        loads_[k].backed = s.backed;
        loads_[k].flutter = s.flutter;
        loads_[k].flutter_phase = s.flutter_phase;
        loads_[k].aoa = std::isfinite(s.aoa) ? s.aoa : 0.0;
        loads_[k].aws = std::isfinite(s.wind.aws_sail) ? s.wind.aws_sail : 0.0;
        loads_[k].wind_on_starboard = (s.wind.awa_sail >= 0.0) != s.backed;

        // The sim's flutter phase is the only clock, so the oscillation replays with the sim.
        double bubble = 0.0;
        double leech = 0.0;
        if (s.flutter > 0.0 && luff_aoa > 0.0) {
            const double depth = std::clamp(1.0 - std::abs(s.aoa) / luff_aoa, 0.0, 1.0);
            bubble = q * (kBubbleMin + (kBubbleMax - kBubbleMin) * depth) * s.flutter *
                     std::sin(s.flutter_phase);
        } else if (s.stalled) {
            leech = q * kLeechFlutter * std::cos(s.flutter_phase);
        }
        loads_[k].luff_osc = std::isfinite(bubble) ? pressure_scale_ * bubble : 0.0;
        loads_[k].leech_osc = std::isfinite(leech) ? pressure_scale_ * leech : 0.0;
    }
}

void SailCloth::apply_pressure(SailShape& shape) {
    const std::size_t last = sail::kSailStrips - 1;
    for (std::size_t t = 0; t < shape.pressure.size(); ++t) {
        const float s = shape.span[t];
        const std::size_t k0 = std::min(static_cast<std::size_t>(s), last);
        const std::size_t k1 = std::min(k0 + 1, last);
        const double f = static_cast<double>(s) - static_cast<double>(k0);
        const double p = loads_[k0].pascals + f * (loads_[k1].pascals - loads_[k0].pascals);
        const double lo = loads_[k0].luff_osc + f * (loads_[k1].luff_osc - loads_[k0].luff_osc);
        const double ro = loads_[k0].leech_osc + f * (loads_[k1].leech_osc - loads_[k0].leech_osc);
        shape.pressure[t] = static_cast<float>(p) * shape.chord_weight[t] +
                            shape.luff_band[t] * static_cast<float>(lo) +
                            shape.leech_band[t] * static_cast<float>(ro);
    }
    shape.cloth->set_pressure(shape.pressure);
}

void SailCloth::gather(const SailBoat& boat) {
    const sail::BoatSim& sim = *boat.sim();
    const double reef = sim.sails().trim(index_).reef;
    const double swing = boat.sail_swing(index_);
    choose_shape(boat, reef, swing);
    read_loads(boat);
    SailShape& shape = *active_;
    place_pins(shape, boat, reef, swing);
    apply_pressure(shape);
    if (const sail::State* state = boat.sim_state()) {
        const sail::Vec3 g = state->orientation.conjugate() * sail::Vec3(0.0, 0.0, -kGravity);
        shape.cloth->params().gravity = to_f(g);
    }
    shape.cloth->params().substep_hz = static_cast<float>(substep_hz_);
}

void SailCloth::write_mesh() {
    const sailvis::Cloth& cloth = *active_->cloth;
    const auto x = cloth.positions();
    const std::size_t n = x.size();
    godot::Vector3* v = vertices_.ptrw();
    godot::Vector3* nrm = normals_.ptrw();
    for (std::size_t i = 0; i < n; ++i) {
        v[i] = to_godot(x[i]);
        nrm[i] = godot::Vector3();
    }
    for (const auto& t : cloth.triangles()) {
        const sailvis::Vec3f a = x[t[0]];
        const godot::Vector3 face = to_godot(sailvis::cross(x[t[1]] - a, x[t[2]] - a));
        nrm[t[0]] += face;
        nrm[t[1]] += face;
        nrm[t[2]] += face;
    }
    for (std::size_t i = 0; i < n; ++i) {
        const godot::real_t len = nrm[i].length();
        nrm[i] = len > 0.0f ? nrm[i] / len : godot::Vector3(0.0f, 1.0f, 0.0f);
    }
    godot::Array arrays;
    arrays.resize(godot::Mesh::ARRAY_MAX);
    arrays[godot::Mesh::ARRAY_VERTEX] = vertices_;
    arrays[godot::Mesh::ARRAY_NORMAL] = normals_;
    arrays[godot::Mesh::ARRAY_TEX_UV] = uvs_;
    arrays[godot::Mesh::ARRAY_INDEX] = indices_;
    array_mesh_->clear_surfaces();
    array_mesh_->add_surface_from_arrays(godot::Mesh::PRIMITIVE_TRIANGLES, arrays);
}

void SailCloth::setup_telltale_buffers(const SailShape& shape) {
    constexpr int points = sailvis::kRibbonSegments + 1;
    const int count = static_cast<int>(shape.telltales.size());
    telltale_vertices_.resize(static_cast<int64_t>(count) * 2 * points);
    telltale_normals_.resize(static_cast<int64_t>(count) * 2 * points);
    telltale_colors_.resize(static_cast<int64_t>(count) * 2 * points);
    telltale_indices_.resize(static_cast<int64_t>(count) * sailvis::kRibbonSegments * 6);
    int32_t* idx = telltale_indices_.ptrw();
    godot::Color* col = telltale_colors_.ptrw();
    int64_t w = 0;
    for (int t = 0; t < count; ++t) {
        const int base = t * 2 * points;
        const godot::Color c = shape.telltales[static_cast<std::size_t>(t)].side > 0.0f
                                   ? godot::Color(0.95f, 0.1f, 0.1f)
                                   : godot::Color(0.1f, 0.85f, 0.2f);
        for (int i = 0; i < 2 * points; ++i) col[base + i] = c;
        for (int i = 0; i < sailvis::kRibbonSegments; ++i) {
            const int a = base + 2 * i;
            idx[w++] = a;
            idx[w++] = a + 1;
            idx[w++] = a + 2;
            idx[w++] = a + 1;
            idx[w++] = a + 3;
            idx[w++] = a + 2;
        }
    }
}

void SailCloth::step_telltales() {
    SailShape& shape = *active_;
    const auto x = shape.cloth->positions();
    const godot::Vector3* nrm = normals_.ptr();
    const sailvis::Vec3f up{0.0f, 0.0f, 1.0f};

    std::array<double, sail::kSailStrips> aoa{};
    double aws = 0.0;
    for (std::size_t k = 0; k < loads_.size(); ++k) {
        aoa[k] = loads_[k].aoa;
        aws += loads_[k].aws / static_cast<double>(loads_.size());
    }
    const double hz = std::clamp(kTelltaleHzPerAws * aws, kTelltaleHzMin, kTelltaleHzMax);
    const float dt = pending_dt_;
    const double clock_rate = 2.0 * std::numbers::pi * hz;

    constexpr float strips = static_cast<float>(sail::kSailStrips);
    std::size_t n = 0;
    for (Telltale& t : shape.telltales) {
        const std::size_t k = std::min(static_cast<std::size_t>(t.v * strips), sail::kSailStrips - 1);
        const bool starboard = t.side < 0.0f;
        const bool windward = starboard == loads_[k].wind_on_starboard;
        t.state = sailvis::telltale_state(t.role, windward, sailvis::strip_value_at(aoa, t.v), bands_);

        const godot::Vector3& gn = nrm[t.root];
        const sailvis::Vec3f surface{gn.x, gn.y, gn.z};
        sailvis::RibbonFrame f = sailvis::make_ribbon_frame(
            x[t.root], x[t.ahead] - x[t.behind], up, surface, t.side);
        f.root += f.normal * kTelltaleStandoff;
        t.normal = f.normal;
        t.span = f.span;
        if (!t.primed) {
            sailvis::reset_ribbon(t.ribbon, f, t.length);
            t.primed = true;
        }
        double clock = ribbon_clock_;
        const double offset = 1.9 * static_cast<double>(n++);
        for (int s = 0; s < pending_steps_; ++s) {
            clock += clock_rate * static_cast<double>(dt);
            sailvis::step_ribbon(t.ribbon, f, t.state, t.length, static_cast<float>(std::fmod(clock + offset, 2.0 * std::numbers::pi)), dt);
        }
    }
    ribbon_clock_ = std::fmod(ribbon_clock_ + clock_rate * static_cast<double>(dt) * pending_steps_,
                              2.0 * std::numbers::pi);
}

void SailCloth::write_telltales() {
    if (telltale_node_ == nullptr) return;
    constexpr int points = sailvis::kRibbonSegments + 1;
    godot::Vector3* v = telltale_vertices_.ptrw();
    godot::Vector3* nr = telltale_normals_.ptrw();
    int base = 0;
    for (const Telltale& t : active_->telltales) {
        for (int i = 0; i < points; ++i) {
            const auto idx = static_cast<std::size_t>(i);
            const sailvis::Vec3f a = t.ribbon.x[i > 0 ? idx - 1 : idx];
            const sailvis::Vec3f b = t.ribbon.x[i < points - 1 ? idx + 1 : idx];
            const sailvis::Vec3f dir = b - a;
            sailvis::Vec3f wide = sailvis::cross(dir, t.normal);
            const float len = sailvis::length(wide);
            wide = len > 1e-6f ? wide * (0.5f * kTelltaleWidth / len) : t.span * (0.5f * kTelltaleWidth);
            const sailvis::Vec3f p = t.ribbon.x[idx];
            v[base + 2 * i] = to_godot(p - wide);
            v[base + 2 * i + 1] = to_godot(p + wide);
            const sailvis::Vec3f nn = sailvis::cross(dir, wide);
            const float nl = sailvis::length(nn);
            const godot::Vector3 normal = nl > 1e-9f ? to_godot(nn * (1.0f / nl)) : to_godot(t.normal);
            nr[base + 2 * i] = normal;
            nr[base + 2 * i + 1] = normal;
        }
        base += 2 * points;
    }
    godot::Array arrays;
    arrays.resize(godot::Mesh::ARRAY_MAX);
    arrays[godot::Mesh::ARRAY_VERTEX] = telltale_vertices_;
    arrays[godot::Mesh::ARRAY_NORMAL] = telltale_normals_;
    arrays[godot::Mesh::ARRAY_COLOR] = telltale_colors_;
    arrays[godot::Mesh::ARRAY_INDEX] = telltale_indices_;
    telltale_mesh_->clear_surfaces();
    telltale_mesh_->add_surface_from_arrays(godot::Mesh::PRIMITIVE_TRIANGLES, arrays);
}

void SailCloth::place_node(const SailBoat& boat) {
    if (!is_inside_tree() || !boat.is_inside_tree()) return;
    const sail::Vec3 cg = boat.sim()->mass_model().cg();
    const godot::Transform3D hull(frames::to_basis(frames::body_map()), frames::body_to_local(-cg));
    set_global_transform(boat.get_global_transform() * hull);
}

void SailCloth::CostWindow::record(double us) {
    last = us;
    samples[next] = us;
    next = (next + 1) % kSize;
    count = std::min(count + 1, kSize);
    double sum = 0.0;
    for (int i = 0; i < count; ++i) sum += samples[i];
    mean = sum / count;
}

void SailCloth::_ready() {
    if (godot::Engine::get_singleton()->is_editor_hint()) return;
    if (telltale_node_ == nullptr) {
        telltale_mesh_.instantiate();
        godot::Ref<godot::StandardMaterial3D> material;
        material.instantiate();
        material->set_shading_mode(godot::BaseMaterial3D::SHADING_MODE_UNSHADED);
        material->set_flag(godot::BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
        material->set_cull_mode(godot::BaseMaterial3D::CULL_DISABLED);
        telltale_node_ = memnew(godot::MeshInstance3D);
        telltale_node_->set_name("Telltales");
        telltale_node_->set_mesh(telltale_mesh_);
        telltale_node_->set_material_override(material);
        add_child(telltale_node_);
    }
    SailBoat* boat = find_boat();
    if (!boat || !boat->sim()) return;
    if (failed_ && failed_generation_ == boat->sim_generation()) return;
    try {
        ensure_built(*boat);
        place_node(*boat);
    } catch (const std::exception& e) {
        fail("build", e.what());
    } catch (...) {
        fail("build", "unknown exception");
    }
}

void SailCloth::_enter_tree() { live_cloths().push_back(this); }

void SailCloth::_exit_tree() {
    std::vector<SailCloth*>& live = live_cloths();
    live.erase(std::remove(live.begin(), live.end(), this), live.end());
}

void SailCloth::_process(double delta) {
    godot::Engine* engine = godot::Engine::get_singleton();
    if (engine->is_editor_hint()) return;
    const std::uint64_t frame = engine->get_process_frames();
    if (group_frame_ == frame) return;
    const SailBoat* boat = find_boat();
    std::vector<SailCloth*> group;
    for (SailCloth* c : live_cloths()) {
        if (c == this || (c->is_inside_tree() && c->is_processing() && c->can_process() &&
                          c->group_frame_ != frame && c->find_boat() == boat)) {
            c->group_frame_ = frame;
            group.push_back(c);
        }
    }
    advance_cloths(group, delta);
}

void SailCloth::ensure_built(const SailBoat& boat) {
    if (built_ && built_generation_ == boat.sim_generation()) return;
    build(boat);
    choose_shape(boat, boat.sim()->sails().trim(index_).reef, boat.sail_swing(index_));
    write_mesh();
}

bool SailCloth::is_release_build() {
#ifdef NDEBUG
    return true;
#else
    return false;
#endif
}

void SailCloth::prepare(double delta) {
    pending_boat_ = nullptr;
    pending_steps_ = 0;
    pending_cpu_us_ = 0.0;
    pending_error_.clear();
    SailBoat* boat = find_boat();
    if (!boat || !boat->sim() || !std::isfinite(delta) || delta < 0.0) return;
    if (failed_ && failed_generation_ == boat->sim_generation()) return;

    const double start = thread_cpu_us();
    try {
        ensure_built(*boat);
        accumulator_ += delta;
        const double h = 1.0 / step_hz_;
        int steps = 0;
        while (accumulator_ >= h && steps < max_steps_per_frame_) {
            accumulator_ -= h;
            ++steps;
        }
        // A hitch longer than the cap is dropped rather than carried into later frames.
        if (accumulator_ >= h) accumulator_ = 0.0;
        // The sim does not move between the steps of one advance, so one gather serves them all:
        // after a step the pins rest on their targets and hold there.
        if (steps > 0) gather(*boat);
        pending_steps_ = steps;
        pending_dt_ = static_cast<float>(h);
    } catch (const std::exception& e) {
        fail("update", e.what());
        return;
    } catch (...) {
        fail("update", "unknown exception");
        return;
    }
    pending_boat_ = boat;
    pending_cpu_us_ = thread_cpu_us() - start;
}

void SailCloth::run_steps() {
    if (pending_steps_ == 0) return;
    const double start = thread_cpu_us();
    try {
        sailvis::Cloth& cloth = *active_->cloth;
        for (int k = 0; k < pending_steps_; ++k) cloth.step(pending_dt_);
    } catch (const std::exception& e) {
        pending_error_ = e.what();
    } catch (...) {
        pending_error_ = "unknown exception";
    }
    pending_cpu_us_ += thread_cpu_us() - start;
}

void SailCloth::run_steps_task(void* cloth) { static_cast<SailCloth*>(cloth)->run_steps(); }

void SailCloth::finish() {
    SailBoat* boat = pending_boat_;
    pending_boat_ = nullptr;
    if (!boat) return;
    if (!pending_error_.empty()) {
        fail("update", pending_error_.c_str());
        return;
    }
    const double start = thread_cpu_us();
    try {
        if (pending_steps_ > 0) {
            write_mesh();
            step_telltales();
            write_telltales();
        }
        place_node(*boat);
    } catch (const std::exception& e) {
        fail("update", e.what());
        return;
    } catch (...) {
        fail("update", "unknown exception");
        return;
    }
    if (pending_steps_ > 0) own_cost_.record(pending_cpu_us_ + thread_cpu_us() - start);
}

void SailCloth::advance_cloths(const std::vector<SailCloth*>& cloths, double delta) {
    const double start = wall_us();
    // Marks a manual advance too, so _process does not step the same cloths again this frame.
    const std::uint64_t frame = godot::Engine::get_singleton()->get_process_frames();
    for (SailCloth* c : cloths) c->group_frame_ = frame;
    std::vector<SailCloth*> stepping;
    for (SailCloth* c : cloths) {
        c->prepare(delta);
        if (c->pending_steps_ > 0) stepping.push_back(c);
    }

    // The caller steps the first cloth itself rather than idling while the pool does.
    godot::WorkerThreadPool* pool = godot::WorkerThreadPool::get_singleton();
    std::vector<godot::WorkerThreadPool::TaskID> tasks;
    for (std::size_t i = 1; i < stepping.size(); ++i) {
        if (pool) {
            tasks.push_back(pool->add_native_task(&SailCloth::run_steps_task, stepping[i], true));
        } else {
            stepping[i]->run_steps();
        }
    }
    if (!stepping.empty()) stepping.front()->run_steps();
    for (godot::WorkerThreadPool::TaskID t : tasks) pool->wait_for_task_completion(t);

    for (SailCloth* c : cloths) c->finish();
    if (stepping.empty()) return;
    const double cost = wall_us() - start;
    for (SailCloth* c : cloths) c->group_cost_.record(cost);
}

void SailCloth::advance(double delta) { advance_cloths({this}, delta); }

void SailCloth::advance_group(const godot::Array& cloths, double delta) {
    std::vector<SailCloth*> group;
    for (int64_t i = 0; i < cloths.size(); ++i) {
        SailCloth* c = godot::Object::cast_to<SailCloth>(static_cast<godot::Object*>(cloths[i]));
        if (c && std::find(group.begin(), group.end(), c) == group.end()) group.push_back(c);
    }
    advance_cloths(group, delta);
}

void SailCloth::set_boat_path(const godot::NodePath& path) {
    boat_path_ = path;
    built_ = false;
    failed_ = false;
}

void SailCloth::set_sail(const godot::String& sail) {
    sail_ = sail;
    built_ = false;
    failed_ = false;
}

void SailCloth::set_target_particles(int n) {
    if (n < 16) {
        godot::UtilityFunctions::push_error("SailCloth: target_particles must be at least 16");
        return;
    }
    target_particles_ = n;
    built_ = false;
    failed_ = false;
}

void SailCloth::set_step_hz(double hz) {
    if (!std::isfinite(hz) || hz <= 0.0) {
        godot::UtilityFunctions::push_error("SailCloth: step_hz must be finite and > 0");
        return;
    }
    step_hz_ = hz;
}

void SailCloth::set_substep_hz(double hz) {
    if (!std::isfinite(hz) || hz <= 0.0) {
        godot::UtilityFunctions::push_error("SailCloth: substep_hz must be finite and > 0");
        return;
    }
    substep_hz_ = hz;
}

double SailCloth::get_effective_substep_hz() const {
    if (!active_ || !active_->cloth) return 0.0;
    const sailvis::Cloth& cloth = *active_->cloth;
    const float dt = static_cast<float>(1.0 / step_hz_);
    const float simulated = cloth.simulated_dt(dt);
    return simulated > 0.0f ? cloth.substeps_for(dt) / static_cast<double>(simulated) : 0.0;
}

void SailCloth::set_max_steps_per_frame(int n) {
    if (n < 1) {
        godot::UtilityFunctions::push_error("SailCloth: max_steps_per_frame must be at least 1");
        return;
    }
    max_steps_per_frame_ = n;
}

void SailCloth::set_pressure_scale(double s) {
    if (!std::isfinite(s) || s < 0.0) {
        godot::UtilityFunctions::push_error("SailCloth: pressure_scale must be finite and >= 0");
        return;
    }
    pressure_scale_ = s;
}

int SailCloth::get_particle_count() const {
    return active_ && active_->cloth ? static_cast<int>(active_->cloth->particle_count()) : 0;
}

godot::Array SailCloth::get_strip_loads() const {
    godot::Array out;
    if (!active_) return out;
    for (const StripLoad& l : loads_) {
        godot::Dictionary d;
        d["pressure_pa"] = l.pascals;
        d["luffing"] = l.luffing;
        d["backed"] = l.backed;
        d["flutter"] = l.flutter;
        d["flutter_phase"] = l.flutter_phase;
        out.push_back(d);
    }
    return out;
}

godot::PackedInt32Array SailCloth::get_telltale_states() const {
    godot::PackedInt32Array out;
    if (active_ == nullptr) return out;
    for (const Telltale& t : active_->telltales) out.push_back(static_cast<int32_t>(t.state));
    return out;
}

double SailCloth::get_min_mast_clearance() const {
    if (!mast_ || kind_ != sailvis::SailKind::headsail || !active_ || !active_->cloth) {
        return std::numeric_limits<double>::infinity();
    }
    float best = std::numeric_limits<float>::max();
    for (const sailvis::Vec3f& x : active_->cloth->positions()) {
        for (const sailvis::Capsule& c : mast_collider_) {
            const sailvis::Vec3f axis = c.b - c.a;
            const float t = std::clamp(sailvis::dot(x - c.a, axis) / sailvis::dot(axis, axis), 0.0f, 1.0f);
            best = std::min(best, sailvis::length(x - (c.a + axis * t)) - c.radius);
        }
    }
    return best;
}

godot::Vector3 SailCloth::get_clew_global() const {
    if (!active_ || !active_->cloth || !is_inside_tree()) return godot::Vector3();
    return to_global(to_godot(active_->cloth->positions()[active_->mesh.clew]));
}

void SailCloth::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    using godot::PropertyInfo;

    ClassDB::bind_method(D_METHOD("advance", "delta"), &SailCloth::advance);
    ClassDB::bind_static_method("SailCloth", D_METHOD("advance_group", "cloths", "delta"),
                                &SailCloth::advance_group);
    ClassDB::bind_method(D_METHOD("set_boat_path", "path"), &SailCloth::set_boat_path);
    ClassDB::bind_method(D_METHOD("get_boat_path"), &SailCloth::get_boat_path);
    ClassDB::bind_method(D_METHOD("set_sail", "sail"), &SailCloth::set_sail);
    ClassDB::bind_method(D_METHOD("get_sail"), &SailCloth::get_sail);
    ClassDB::bind_method(D_METHOD("set_target_particles", "n"), &SailCloth::set_target_particles);
    ClassDB::bind_method(D_METHOD("get_target_particles"), &SailCloth::get_target_particles);
    ClassDB::bind_method(D_METHOD("set_step_hz", "hz"), &SailCloth::set_step_hz);
    ClassDB::bind_method(D_METHOD("get_step_hz"), &SailCloth::get_step_hz);
    ClassDB::bind_method(D_METHOD("set_substep_hz", "hz"), &SailCloth::set_substep_hz);
    ClassDB::bind_method(D_METHOD("get_substep_hz"), &SailCloth::get_substep_hz);
    ClassDB::bind_method(D_METHOD("get_effective_substep_hz"),
                         &SailCloth::get_effective_substep_hz);
    ClassDB::bind_method(D_METHOD("set_max_steps_per_frame", "n"),
                         &SailCloth::set_max_steps_per_frame);
    ClassDB::bind_method(D_METHOD("get_max_steps_per_frame"), &SailCloth::get_max_steps_per_frame);
    ClassDB::bind_method(D_METHOD("set_pressure_scale", "scale"), &SailCloth::set_pressure_scale);
    ClassDB::bind_method(D_METHOD("get_pressure_scale"), &SailCloth::get_pressure_scale);
    ClassDB::bind_method(D_METHOD("is_active"), &SailCloth::is_active);
    ClassDB::bind_method(D_METHOD("is_reefed_mesh"), &SailCloth::is_reefed_mesh);
    ClassDB::bind_method(D_METHOD("get_particle_count"), &SailCloth::get_particle_count);
    ClassDB::bind_method(D_METHOD("get_last_error"), &SailCloth::get_last_error);
    ClassDB::bind_method(D_METHOD("get_frame_cost_us"), &SailCloth::get_frame_cost_us);
    ClassDB::bind_method(D_METHOD("get_last_frame_cost_us"), &SailCloth::get_last_frame_cost_us);
    ClassDB::bind_method(D_METHOD("get_group_cost_us"), &SailCloth::get_group_cost_us);
    ClassDB::bind_method(D_METHOD("get_last_group_cost_us"), &SailCloth::get_last_group_cost_us);
    ClassDB::bind_method(D_METHOD("get_strip_loads"), &SailCloth::get_strip_loads);
    ClassDB::bind_method(D_METHOD("get_telltale_states"), &SailCloth::get_telltale_states);
    ClassDB::bind_method(D_METHOD("get_clew_global"), &SailCloth::get_clew_global);
    ClassDB::bind_method(D_METHOD("get_min_mast_clearance"), &SailCloth::get_min_mast_clearance);
    ClassDB::bind_static_method("SailCloth", D_METHOD("is_release_build"),
                                &SailCloth::is_release_build);

    ADD_PROPERTY(PropertyInfo(godot::Variant::NODE_PATH, "boat_path",
                              godot::PROPERTY_HINT_NODE_PATH_VALID_TYPES, "SailBoat"),
                 "set_boat_path", "get_boat_path");
    ADD_PROPERTY(PropertyInfo(godot::Variant::STRING, "sail"), "set_sail", "get_sail");
    ADD_PROPERTY(PropertyInfo(godot::Variant::INT, "target_particles", godot::PROPERTY_HINT_RANGE,
                              "16,5000,1"),
                 "set_target_particles", "get_target_particles");
    ADD_PROPERTY(PropertyInfo(godot::Variant::FLOAT, "step_hz"), "set_step_hz", "get_step_hz");
    ADD_PROPERTY(PropertyInfo(godot::Variant::FLOAT, "substep_hz"), "set_substep_hz",
                 "get_substep_hz");
    ADD_PROPERTY(PropertyInfo(godot::Variant::INT, "max_steps_per_frame",
                              godot::PROPERTY_HINT_RANGE, "1,8,1"),
                 "set_max_steps_per_frame", "get_max_steps_per_frame");
    ADD_PROPERTY(PropertyInfo(godot::Variant::FLOAT, "pressure_scale"), "set_pressure_scale",
                 "get_pressure_scale");
    ADD_PROPERTY(PropertyInfo(godot::Variant::FLOAT, "frame_cost_us", godot::PROPERTY_HINT_NONE, "",
                              godot::PROPERTY_USAGE_READ_ONLY | godot::PROPERTY_USAGE_EDITOR),
                 "", "get_frame_cost_us");
    ADD_PROPERTY(PropertyInfo(godot::Variant::FLOAT, "group_cost_us", godot::PROPERTY_HINT_NONE, "",
                              godot::PROPERTY_USAGE_READ_ONLY | godot::PROPERTY_USAGE_EDITOR),
                 "", "get_group_cost_us");
}

}  // namespace sailgd
