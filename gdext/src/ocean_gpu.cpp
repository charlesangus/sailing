#include "ocean_gpu.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <exception>
#include <optional>
#include <stdexcept>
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

constexpr double kKnot = 1852.0 / 3600.0;

sail::ocean::OceanSpectrum make_spectrum(double tws_kn, bool wind_sea_on, double fetch_m,
                                         double wind_from_deg, double swell_hs_m,
                                         double swell_tp_s, double swell_from_deg,
                                         double hs_override_m, double tp_override_s) {
    for (const double v : {tws_kn, fetch_m, wind_from_deg, swell_hs_m, swell_tp_s, swell_from_deg,
                           hs_override_m, tp_override_s}) {
        if (!std::isfinite(v)) throw std::invalid_argument("sea arguments must be finite");
    }
    sail::ocean::WindSeaParams wind;
    wind.wind_speed_mps = wind_sea_on ? std::max(tws_kn, 0.0) * kKnot : 0.0;
    wind.fetch_m = fetch_m;
    wind.from_direction_deg = wind_from_deg;
    if (wind_sea_on && hs_override_m > 0.0) wind.hs_override_m = hs_override_m;
    if (wind_sea_on && tp_override_s > 0.0) wind.tp_override_s = tp_override_s;
    std::optional<sail::ocean::SwellParams> swell;
    if (swell_hs_m > 0.0) {
        sail::ocean::SwellParams params;
        params.hs_m = swell_hs_m;
        params.tp_s = swell_tp_s;
        params.from_direction_deg = swell_from_deg;
        swell = params;
    }
    return sail::ocean::OceanSpectrum(wind, swell);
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

bool OceanGpu::configure_sea(double tws_kn, bool wind_sea_on, double fetch_m, double wind_from_deg,
                             double swell_hs_m, double swell_tp_s, double swell_from_deg,
                             double hs_override_m, double tp_override_s, int64_t seed,
                             double choppiness) {
    if (amplitudes_) {
        report("configure_sea", "already configured; a new sea needs a new OceanGpu");
        return false;
    }
    if (!std::isfinite(choppiness) || choppiness < 0.0) {
        report("configure_sea", "choppiness must be finite and >= 0");
        return false;
    }
    try {
        const sail::ocean::OceanSpectrum spectrum =
            make_spectrum(tws_kn, wind_sea_on, fetch_m, wind_from_deg, swell_hs_m, swell_tp_s,
                          swell_from_deg, hs_override_m, tp_override_s);
        if (spectrum.significant_height() <= 0.0) return false;
        amplitudes_ = std::make_shared<const sail::ocean::OceanAmplitudes>(
            spectrum, static_cast<std::uint64_t>(seed));
        params_.choppiness = choppiness;
        return true;
    } catch (const std::exception& e) {
        report("configure_sea", e.what());
    } catch (...) {
        report("configure_sea", "unknown exception");
    }
    return false;
}

double OceanGpu::sea_significant_height(double tws_kn, bool wind_sea_on, double fetch_m,
                                        double wind_from_deg, double swell_hs_m,
                                        double swell_tp_s, double swell_from_deg,
                                        double hs_override_m, double tp_override_s) {
    try {
        return make_spectrum(tws_kn, wind_sea_on, fetch_m, wind_from_deg, swell_hs_m, swell_tp_s,
                             swell_from_deg, hs_override_m, tp_override_s)
            .significant_height();
    } catch (const std::exception& e) {
        report("sea_significant_height", e.what());
    } catch (...) {
        report("sea_significant_height", "unknown exception");
    }
    return 0.0;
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
    ClassDB::bind_method(
        D_METHOD("configure_sea", "tws_kn", "wind_sea_on", "fetch_m", "wind_from_deg",
                 "swell_hs_m", "swell_tp_s", "swell_from_deg", "hs_override_m", "tp_override_s",
                 "seed", "choppiness"),
        &OceanGpu::configure_sea, DEFVAL(1.0));
    ClassDB::bind_static_method(
        "OceanGpu",
        D_METHOD("sea_significant_height", "tws_kn", "wind_sea_on", "fetch_m", "wind_from_deg",
                 "swell_hs_m", "swell_tp_s", "swell_from_deg", "hs_override_m", "tp_override_s"),
        &OceanGpu::sea_significant_height);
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
