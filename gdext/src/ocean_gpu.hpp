#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <sail/ocean/heightfield.hpp>
#include <sail/ocean/spectrum.hpp>

namespace sailgd {

// One sea state, shared by the physics and the GPU ocean so both see the same amplitudes: a
// SailBoat given it builds its heightfield from them, and the Ocean script uploads them with
// get_h0(). It is configured once and immutable after, so the two can never drift apart; a new sea
// is a new OceanGpu.
//
// Like SailBoat, every bound method catches what the core throws and reports it with push_error.
class OceanGpu : public godot::RefCounted {
    GDCLASS(OceanGpu, godot::RefCounted)

public:
    OceanGpu();
    ~OceanGpu() override;

    // A JONSWAP wind sea of significant height hs_m and peak period tp_s, coming from the compass
    // bearing from_deg, with the seeded phases of OceanAmplitudes. False on bad input or when
    // already configured.
    bool configure(double hs_m, double tp_s, double from_deg, int64_t seed, double choppiness = 1.0);
    // A wind sea grown by tws_kn over fetch_m from the bearing wind_from_deg (none when
    // wind_sea_on is false), plus a swell of hs m significant height, tp s and bearing
    // swell_from_deg when swell_hs_m > 0. hs_override_m and tp_override_s above zero replace the
    // wind sea's fetch-limited values. A sea of no height configures nothing and returns false.
    bool configure_sea(double tws_kn, bool wind_sea_on, double fetch_m, double wind_from_deg,
                       double swell_hs_m, double swell_tp_s, double swell_from_deg,
                       double hs_override_m, double tp_override_s, int64_t seed,
                       double choppiness = 1.0);
    // m, the combined significant height the core spectrum has for the same arguments as
    // configure_sea, 0 for a flat sea or bad input.
    static double sea_significant_height(double tws_kn, bool wind_sea_on, double fetch_m,
                                         double wind_from_deg, double swell_hs_m,
                                         double swell_tp_s, double swell_from_deg,
                                         double hs_override_m, double tp_override_s);
    bool is_configured() const { return amplitudes_ != nullptr; }

    int get_cascade_count() const { return sail::ocean::kCascadeCount; }
    int get_resolution() const { return sail::ocean::kCascadeResolution; }
    // The centred h0 grid of one cascade, in the layout of OceanAmplitudes::cascade: interleaved
    // re, im, row-major, cell (row, col) at k = ((col - N/2) dk, (row - N/2) dk) in core axes.
    godot::PackedFloat32Array get_h0(int cascade) const;
    double get_patch_m(int cascade) const;
    double get_choppiness() const { return params_.choppiness; }
    double get_gravity() const;
    double get_significant_height() const;

    // m, the core heightfield of physics cascade 0 or 1 alone, at the Godot point's horizontal
    // position and time t, with the configured choppiness or, for choppy false, none. A reference
    // for checking the GPU cascades; it transforms on every call that changes t.
    double reference_height(int cascade, const godot::Vector3& point, double t, bool choppy);

    const std::shared_ptr<const sail::ocean::OceanAmplitudes>& amplitudes() const {
        return amplitudes_;
    }
    const sail::ocean::HeightfieldParams& params() const { return params_; }

protected:
    static void _bind_methods();

private:
    bool valid_cascade(int cascade, int count, const char* what) const;

    std::shared_ptr<const sail::ocean::OceanAmplitudes> amplitudes_;
    sail::ocean::HeightfieldParams params_;
    // Per physics cascade, smooth then choppy.
    std::array<std::array<std::unique_ptr<sail::ocean::OceanHeightfield>, 2>,
               sail::ocean::kPhysicsCascades>
        references_;
};

}  // namespace sailgd
