#pragma once

#include <array>
#include <complex>
#include <cstdint>
#include <vector>

#include "sail/hull_forces.hpp"
#include "sail/hydrostatics.hpp"
#include "sail/ocean/spectrum.hpp"
#include "sail/rigid_body.hpp"

namespace sail::ocean {

inline constexpr int kPhysicsCascades = 2;

struct HeightfieldParams {
    // Scale of the horizontal (choppy) displacement; 0 gives the plain linear Airy surface, 1 the
    // Gerstner surface.
    double choppiness = 1.0;
    // Hz, rate of the FFT updates that sample() interpolates between.
    double update_rate_hz = 50.0;
};

struct WaveSample {
    // m, world z of the free surface.
    double height = 0.0;
    // m/s, world-frame orbital velocity of the water.
    Vec3 velocity = Vec3::Zero();
    // m, the wave's dynamic pressure over rho g at the query point: each cascade's height times
    // exp(k min(z - height, 0)). The total pressure head there is dynamic_head - z.
    double dynamic_head = 0.0;
};

// The physics view of the ocean: the central kPhysicsBlock^2 sub-blocks of cascades 0 and 1,
// transformed on the CPU at update_rate_hz. Each update holds the fields at update times n / rate
// and (n + 1) / rate, and queries in between interpolate linearly in time, so results depend only
// on the amplitudes, the parameters and the bracket the owner advanced to, never on query order.
//
// Waves travel toward +k: a cell's h0(k) evolves as h0(k) e^(-i omega t), so a single cell of
// amplitude h0 is the wave 2 |h0| cos(k.x - omega t + arg h0) travelling along k, matching the
// spectrum's travel direction.
class OceanHeightfield final : public WaterSurface, public WaterCurrent {
public:
    explicit OceanHeightfield(const OceanAmplitudes& amplitudes, const HeightfieldParams& params = {});
    // Raw amplitudes in the layout of OceanAmplitudes::central_block, with each cascade's patch side
    // in metres. Throws std::invalid_argument for a block of the wrong size, a patch side that is
    // not positive, a non-positive update rate, a negative choppiness, or a non-zero amplitude in
    // the k = 0 cell or on the kPhysicsBlock / 2 Nyquist row or column, which have no distinct
    // mirror on the grid.
    OceanHeightfield(const std::array<std::vector<float>, kPhysicsCascades>& blocks,
                     const std::array<double, kPhysicsCascades>& patch_m,
                     const HeightfieldParams& params = {});

    // Makes the bracket [n, n + 1] / rate with n = floor(t * rate) current. Stepping forward by
    // one update costs one transform; any other jump recomputes the bracket from scratch.
    void advance_to(double t);
    // s, the bracket of the most recent advance_to.
    double bracket_start() const;
    double bracket_end() const;

    // Surface height at world (x, y), and orbital velocity and dynamic pressure head at world
    // (x, y, z). The velocity decays as exp(k z) below the mean level and takes the surface value
    // above it. The pressure decays with the depth below the instantaneous surface instead,
    // Wheeler's stretching in deep water, so that the total head dynamic_head - z is exactly zero
    // on the surface, as linear theory's exp(k z) is not under a crest or over a trough. Times
    // outside the bracket are clamped to its ends.
    WaveSample sample(double x, double y, double t, double z = 0.0) const;

    double height(double x, double y, double t) const override;
    double height_and_velocity(const Vec3& world_point, double t, Vec3& velocity) const override;
    double height_and_pressure(const Vec3& world_point, double t, double& pressure_head,
                               Vec3* velocity) const override;
    Vec3 velocity(const Vec3& world_point, double t) const override;

    // rad/m, the variance-weighted mean |k| of a cascade, which sets the depth decay of its
    // velocity and pressure.
    double decay_wavenumber(int cascade) const;

private:
    struct ActiveCell {
        std::uint32_t index = 0;
        std::complex<double> h0;
        std::complex<double> h0_mirror_conj;
        double khat_x = 0.0;
        double khat_y = 0.0;
        double omega = 0.0;
    };

    struct Cascade {
        double cells_per_m = 0.0;
        double decay_k = 0.0;
        std::vector<ActiveCell> cells;
        // Per active cell, e^(-i omega / rate) and e^(-i omega t) at the newest field's update
        // time, as separate arrays so the per-update rotation vectorises.
        std::vector<double> step_re;
        std::vector<double> step_im;
        std::vector<double> phasor_re;
        std::vector<double> phasor_im;
        // Per grid point, for each of the two slots in turn: height, vertical velocity, x and y
        // displacement. Everything a height query reads at a point sits in one 32-byte run.
        std::vector<float> surface;
        // Per grid point, for each of the two slots in turn: x and y velocity.
        std::vector<float> flow;
        // Per grid point, the surface lanes blended to the time of the latest advance_to.
        std::vector<float> blended;
    };

    void build_cascade(int index, const std::vector<float>& block, double patch_m);
    void set_phasors(std::int64_t update);
    void step_phasors(std::int64_t update);
    void transform(int slot);
    void cache_blend(double t);
    double blend_weight(double t) const;
    WaveSample evaluate(double x, double y, double t, double z, bool with_velocity,
                        bool with_pressure) const;
    template <typename Fetch>
    WaveSample evaluate_with(double x, double y, double z, bool with_velocity, bool with_pressure,
                             float wa, float wb, Fetch fetch) const;

    HeightfieldParams params_;
    // Only active cells of the packed spectra are ever written, and they transform out of place
    // into transformed_, so every other entry keeps its initial zero.
    std::vector<std::complex<float>> spectra_;
    std::vector<std::complex<float>> transformed_;
    std::array<Cascade, kPhysicsCascades> cascades_;
    std::int64_t update_ = 0;
    // Slot holding the field at update_ (the other holds update_ + 1).
    int start_slot_ = 0;
    bool any_waves_ = false;
    // Time-blend weight that Cascade::blended holds, or negative when it is stale.
    double blend_weight_ = -1.0;
};

}  // namespace sail::ocean
