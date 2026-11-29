#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace sail::ocean {

// Directions are meteorological, as for the wind field: the compass bearing the waves come FROM,
// degrees true, 0 = from north (travelling south), 90 = from east, clockwise. Deep water
// throughout, omega^2 = g k.

// JONSWAP wind sea. Without overrides, Hs and Tp follow the fetch-limited growth relations of the
// Coastal Engineering Manual (II-2), g Hs / U^2 = 1.6e-3 sqrt(X) and g Tp / U = 0.286 X^(1/3)
// with X = g F / U^2, capped at the fully developed sea (g Hs / U^2 = 0.2433, g Tp / U = 8.134).
struct WindSeaParams {
    // 10 m wind speed, m/s.
    double wind_speed_mps = 0.0;
    double fetch_m = 50000.0;
    double from_direction_deg = 0.0;
    // Replaces the fetch-limited Hs. When set without tp_override_s, Tp is the fetch-limited Tp
    // of the fetch that would grow this Hs at wind_speed_mps (the fully developed Tp for this Hs
    // when that fetch exceeds full development or the wind is calm).
    std::optional<double> hs_override_m;
    std::optional<double> tp_override_s;
    double gamma = 3.3;
    // Exponent s of the cos-2s spreading, D(theta) proportional to cos^(2s)((theta - mean) / 2).
    double spreading_s = 10.0;
};

struct SwellParams {
    double hs_m = 0.0;
    double tp_s = 12.0;
    double from_direction_deg = 0.0;
    double gamma = 5.0;
    double spreading_s = 40.0;
};

// Resolved parameters of one spectral component. hs_m == 0 means the component is absent.
struct SeaState {
    double hs_m = 0.0;
    double tp_s = 0.0;
    double gamma = 3.3;
    double spreading_s = 10.0;
    // rad, counter-clockwise from world +x (east): the direction the waves travel TOWARD.
    double mean_travel_rad = 0.0;
};

// Throws std::invalid_argument for a negative speed, Hs or spreading, a fetch or gamma that is
// not positive, or a non-positive Tp where one is needed.
SeaState resolve_wind_sea(const WindSeaParams& params);
SeaState resolve_swell(const SwellParams& params);

// Wind sea plus optional swell, as continuous densities.
class OceanSpectrum {
public:
    // Same validation as resolve_wind_sea and resolve_swell.
    OceanSpectrum(const WindSeaParams& wind_sea, const std::optional<SwellParams>& swell);

    const SeaState& wind_sea() const { return wind_sea_; }
    const SeaState& swell() const { return swell_; }

    // m^2 s, one-sided frequency spectrum S(omega), omega in rad/s, summed over components.
    // Integrates to (Hs / 4)^2 of each component, so Hs_total^2 = Hs_wind^2 + Hs_swell^2.
    double frequency_density(double omega) const;
    // m^4, Cartesian wavenumber density F(kx, ky), rad/m, so that its integral over the plane is
    // the elevation variance. `component` 0 is the wind sea, 1 the swell.
    double wavenumber_density(int component, double kx, double ky) const;
    double wavenumber_density(double kx, double ky) const;
    // m, 4 sqrt(m0) of both components together.
    double significant_height() const;

private:
    SeaState wind_sea_;
    SeaState swell_;
    std::array<double, 2> shape_scale_{};
    std::array<double, 2> spreading_norm_{};
};

inline constexpr int kCascadeCount = 3;
inline constexpr int kCascadeResolution = 256;
// Side of the central sub-block of cascades 0 and 1 that the physics transforms.
inline constexpr int kPhysicsBlock = 64;

struct CascadeLayout {
    // m, patch side of each cascade, strictly decreasing.
    std::array<double, kCascadeCount> patch_m{512.0, 128.0, 32.0};
};

struct CascadeBand {
    double patch_m = 0.0;
    // rad/m, grid spacing 2 pi / patch_m.
    double dk = 0.0;
    // rad/m: the cascade holds amplitudes for k_min <= |k| < k_max, zero elsewhere.
    double k_min = 0.0;
    double k_max = 0.0;
};

// Bands that tile the wavenumber plane without overlap: cascade i < last ends at
// (kPhysicsBlock / 2) dk_i, so every non-zero cell of cascades 0 and 1 lies inside its central
// kPhysicsBlock^2 sub-block, and the last cascade ends at its Nyquist wavenumber. Because each band
// is a disc or annulus with a strict outer bound, the mirror -k of every non-zero cell is also on
// the grid (and inside the sub-block). Throws std::invalid_argument unless the patch sizes are
// positive and strictly decreasing.
std::array<CascadeBand, kCascadeCount> cascade_bands(const CascadeLayout& layout);

// Initial complex amplitudes h0(k) of every cascade, for the surface
// h(x, t) = sum_k [h0(k) e^(-i omega t) + conj(h0(-k)) e^(i omega t)] e^(i k.x), so each wave
// travels along its k.
// Cell (row, col) of a cascade is wavenumber ((col - N/2) dk, (row - N/2) dk), N =
// kCascadeResolution, x east along a row, y north down the rows; the central sub-block is rows and
// cols [N/2 - kPhysicsBlock/2, N/2 + kPhysicsBlock/2). Each cell carries a fixed magnitude
// sqrt(E/2) and a seeded uniform phase, E being the cell's share of the variance, so the surface
// variance is 2 sum |h0|^2 = (Hs / 4)^2 exactly for any seed. Point-sampling a peaked spectrum on
// the coarse 512 m grid misplaces several per cent of its energy, so each component's cell energies
// are rescaled to its requested Hs.
class OceanAmplitudes {
public:
    // Throws std::invalid_argument for an invalid layout, or for a component with Hs > 0 none of
    // whose energy falls on a resolved cell.
    OceanAmplitudes(const OceanSpectrum& spectrum, std::uint64_t seed,
                    const CascadeLayout& layout = {});

    const std::array<CascadeBand, kCascadeCount>& bands() const { return bands_; }

    // m, interleaved re, im, row-major: 2 * kCascadeResolution^2 floats for GPU upload.
    const std::vector<float>& cascade(int index) const;
    // The central kPhysicsBlock^2 cells of a cascade, same layout with N = kPhysicsBlock.
    std::vector<float> central_block(int index) const;

    // m, 4 sqrt(2 sum |h0|^2) over all cascades.
    double significant_height() const;

private:
    std::array<CascadeBand, kCascadeCount> bands_;
    std::array<std::vector<float>, kCascadeCount> data_;
};

}  // namespace sail::ocean
