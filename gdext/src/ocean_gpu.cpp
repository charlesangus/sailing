#include "ocean_gpu.hpp"

#include <cmath>
#include <cstring>
#include <exception>
#include <optional>
#include <vector>

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <sail/gravity.hpp>

#include "frames.hpp"

namespace sailgd {

namespace {

void report(const char* what, const char* detail) {
    godot::UtilityFunctions::push_error(godot::String("OceanGpu ") + what + ": " +
                                        godot::String::utf8(detail));
}

}  // namespace

OceanGpu::OceanGpu() = default;

OceanGpu::~OceanGpu() = default;

bool OceanGpu::configure(double hs_m, double tp_s, double from_deg, int64_t seed,
                         double choppiness) {
    if (amplitudes_) {
        report("configure", "already configured; a new sea needs a new OceanGpu");
        return false;
    }
    if (!std::isfinite(hs_m) || !std::isfinite(tp_s) || !std::isfinite(from_deg) ||
        !std::isfinite(choppiness) || choppiness < 0.0) {
        report("configure", "Hs, Tp and direction must be finite and choppiness finite and >= 0");
        return false;
    }
    try {
        sail::ocean::WindSeaParams sea;
        sea.from_direction_deg = from_deg;
        sea.hs_override_m = hs_m;
        sea.tp_override_s = tp_s;
        const sail::ocean::OceanSpectrum spectrum(sea, std::nullopt);
        amplitudes_ = std::make_shared<const sail::ocean::OceanAmplitudes>(
            spectrum, static_cast<std::uint64_t>(seed));
        params_.choppiness = choppiness;
        return true;
    } catch (const std::exception& e) {
        report("configure", e.what());
    } catch (...) {
        report("configure", "unknown exception");
    }
    return false;
}

bool OceanGpu::valid_cascade(int cascade, int count, const char* what) const {
    if (!amplitudes_) {
        report(what, "not configured");
        return false;
    }
    if (cascade < 0 || cascade >= count) {
        report(what, "cascade index out of range");
        return false;
    }
    return true;
}

godot::PackedFloat32Array OceanGpu::get_h0(int cascade) const {
    godot::PackedFloat32Array out;
    if (!valid_cascade(cascade, sail::ocean::kCascadeCount, "get_h0")) return out;
    const std::vector<float>& data = amplitudes_->cascade(cascade);
    out.resize(static_cast<int64_t>(data.size()));
    std::memcpy(out.ptrw(), data.data(), data.size() * sizeof(float));
    return out;
}

double OceanGpu::get_patch_m(int cascade) const {
    if (!valid_cascade(cascade, sail::ocean::kCascadeCount, "get_patch_m")) return 0.0;
    return amplitudes_->bands()[static_cast<std::size_t>(cascade)].patch_m;
}

double OceanGpu::get_gravity() const { return sail::kGravity; }

double OceanGpu::get_significant_height() const {
    return amplitudes_ ? amplitudes_->significant_height() : 0.0;
}

double OceanGpu::reference_height(int cascade, const godot::Vector3& point, double t, bool choppy) {
    if (!valid_cascade(cascade, sail::ocean::kPhysicsCascades, "reference_height")) return 0.0;
    if (!std::isfinite(t)) {
        report("reference_height", "time must be finite");
        return 0.0;
    }
    try {
        auto& field = references_[static_cast<std::size_t>(cascade)][choppy ? 1 : 0];
        if (!field) {
            std::array<std::vector<float>, sail::ocean::kPhysicsCascades> blocks;
            std::array<double, sail::ocean::kPhysicsCascades> patch{};
            for (int i = 0; i < sail::ocean::kPhysicsCascades; ++i) {
                const auto at = static_cast<std::size_t>(i);
                blocks[at] = amplitudes_->central_block(i);
                if (i != cascade) blocks[at].assign(blocks[at].size(), 0.0f);
                patch[at] = amplitudes_->bands()[at].patch_m;
            }
            sail::ocean::HeightfieldParams params = params_;
            if (!choppy) params.choppiness = 0.0;
            field = std::make_unique<sail::ocean::OceanHeightfield>(blocks, patch, params);
        }
        field->advance_to(t);
        const sail::Vec3 at = frames::godot_to_world(point);
        return field->height(at.x(), at.y(), t);
    } catch (const std::exception& e) {
        report("reference_height", e.what());
    } catch (...) {
        report("reference_height", "unknown exception");
    }
    return 0.0;
}

void OceanGpu::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;

    ClassDB::bind_method(D_METHOD("configure", "hs_m", "tp_s", "from_deg", "seed", "choppiness"),
                         &OceanGpu::configure, DEFVAL(1.0));
    ClassDB::bind_method(D_METHOD("is_configured"), &OceanGpu::is_configured);
    ClassDB::bind_method(D_METHOD("get_cascade_count"), &OceanGpu::get_cascade_count);
    ClassDB::bind_method(D_METHOD("get_resolution"), &OceanGpu::get_resolution);
    ClassDB::bind_method(D_METHOD("get_h0", "cascade"), &OceanGpu::get_h0);
    ClassDB::bind_method(D_METHOD("get_patch_m", "cascade"), &OceanGpu::get_patch_m);
    ClassDB::bind_method(D_METHOD("get_choppiness"), &OceanGpu::get_choppiness);
    ClassDB::bind_method(D_METHOD("get_gravity"), &OceanGpu::get_gravity);
    ClassDB::bind_method(D_METHOD("get_significant_height"), &OceanGpu::get_significant_height);
    ClassDB::bind_method(D_METHOD("reference_height", "cascade", "point", "t", "choppy"),
                         &OceanGpu::reference_height);
}

}  // namespace sailgd
