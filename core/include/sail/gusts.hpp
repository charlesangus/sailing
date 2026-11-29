#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "sail/wind.hpp"

namespace sail {

struct GustParams {
    // Standard deviation of the 10 m wind speed perturbation, knots. 0 disables the speed term.
    double sigma_speed_kn = 0.0;
    // Standard deviation of the wind direction perturbation, degrees. 0 disables the shift term.
    double sigma_dir_deg = 0.0;
    // Wavelength of the coarse noise octave, metres. A second octave at half this size is added.
    double puff_scale_m = 200.0;
    // Seconds for the pattern to change by one puff scale in the frame moving with the wind.
    // 0 freezes the pattern, which then only translates.
    double time_scale_s = 120.0;
    std::uint64_t seed = 1;
};

// Decorates a base field with a spatially coherent speed and direction perturbation. The speed
// term scales the base velocity by 1 + sigma f / U10, with U10 the base speed at 10 m, so the
// vertical profile is kept. The direction term rotates the horizontal velocity about z. The
// pattern is advected with the base wind at (0, 0, 10 m) at t = 0, by advection(t). Not
// thread-safe against set_params or continue_advection.
class GustWind final : public WindField {
public:
    // Throws std::invalid_argument for a null base, negative sigmas or time scale, or a puff
    // scale that is not positive.
    GustWind(std::shared_ptr<const WindField> base, const GustParams& params);

    Vec3 sample(const Vec3& world_point, double t) const override;

    // Same validation as the constructor.
    void set_params(const GustParams& params);
    const GustParams& params() const { return params_; }

    // m, the pattern's horizontal displacement at time t from where it lay at t = 0 with no
    // advection.
    Vec3 advection(double t) const;
    // From time t on, advects the pattern from where `previous` had it at t, at this field's
    // mean wind, so a field rebuilt for a new mean wind leaves the puffs where they were then.
    void continue_advection(const GustWind& previous, double t);

    // Ratio of the perturbed to the unperturbed 10 m speed (1 when the speed term is off),
    // row-major with x east fastest and row 0 at the southern edge, for an n x n grid of cell
    // centres covering a square of side size_m centred on (centre_x, centre_y) at time t.
    // `out` must hold n * n floats.
    void sample_speed_ratio_grid(double centre_x, double centre_y, double size_m, int n, double t,
                                 float* out) const;

private:
    double noise_field(double x, double y, double t, double offset) const;
    double speed_ratio(double x, double y, double t, double u10) const;

    std::shared_ptr<const WindField> base_;
    GustParams params_;
    Vec3 mean_velocity_;
    Vec3 advection_origin_ = Vec3::Zero();
    double advection_time_ = 0.0;
    std::array<std::uint8_t, 512> perm_{};
};

}  // namespace sail
