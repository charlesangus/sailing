#include "sail/ocean/spectrum.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include "sail/gravity.hpp"

namespace sail::ocean {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kFetchHsCoeff = 1.6e-3;
constexpr double kFetchTpCoeff = 0.286;
constexpr double kFullyDevelopedHs = 0.2433;
constexpr double kFullyDevelopedTp = 8.134;
constexpr double kSigmaLow = 0.07;
constexpr double kSigmaHigh = 0.09;

std::uint64_t splitmix(std::uint64_t& s) {
    s += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = s;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

void require(bool ok, const char* what) {
    if (!ok) throw std::invalid_argument(std::string("ocean spectrum: ") + what);
}

double travel_rad(double from_direction_deg) {
    const double from = from_direction_deg * kPi / 180.0;
    return std::atan2(-std::cos(from), -std::sin(from));
}

// Unnormalised JONSWAP shape in x = omega / omega_p.
double jonswap_shape(double x, double gamma) {
    if (x <= 0.0) return 0.0;
    const double sigma = x <= 1.0 ? kSigmaLow : kSigmaHigh;
    const double r = std::exp(-(x - 1.0) * (x - 1.0) / (2.0 * sigma * sigma));
    const double x4 = x * x * x * x;
    return std::exp(-1.25 / x4) * std::pow(gamma, r) / (x4 * x);
}

double jonswap_shape_integral(double gamma) {
    constexpr double kLo = 0.2;
    constexpr double kHi = 20.0;
    constexpr int kSteps = 40000;
    const double h = (kHi - kLo) / kSteps;
    double sum = jonswap_shape(kLo, gamma) + jonswap_shape(kHi, gamma);
    for (int i = 1; i < kSteps; ++i) {
        sum += (i % 2 == 1 ? 4.0 : 2.0) * jonswap_shape(kLo + i * h, gamma);
    }
    const double tail = 1.0 / (4.0 * kHi * kHi * kHi * kHi);
    return sum * h / 3.0 + tail;
}

double spreading_norm(double s) {
    return std::exp((2.0 * s - 1.0) * std::log(2.0) + 2.0 * std::lgamma(s + 1.0) -
                    std::lgamma(2.0 * s + 1.0)) /
           kPi;
}

double tp_from_hs(double hs, double wind_speed) {
    const double g = kGravity;
    if (wind_speed <= 0.0 || g * hs / (wind_speed * wind_speed) >= kFullyDevelopedHs) {
        return kFullyDevelopedTp * std::sqrt(hs / (kFullyDevelopedHs * g));
    }
    const double ratio = g * hs / (kFetchHsCoeff * wind_speed * wind_speed);
    const double x = ratio * ratio;
    return kFetchTpCoeff * std::cbrt(x) * wind_speed / g;
}

}  // namespace

SeaState resolve_wind_sea(const WindSeaParams& p) {
    require(p.wind_speed_mps >= 0.0, "wind speed must be non-negative");
    require(p.fetch_m > 0.0, "fetch must be positive");
    require(p.gamma > 0.0, "gamma must be positive");
    require(p.spreading_s >= 0.0, "spreading exponent must be non-negative");
    require(!p.hs_override_m || *p.hs_override_m >= 0.0, "Hs must be non-negative");
    require(!p.tp_override_s || *p.tp_override_s > 0.0, "Tp must be positive");

    SeaState s;
    s.gamma = p.gamma;
    s.spreading_s = p.spreading_s;
    s.mean_travel_rad = travel_rad(p.from_direction_deg);

    const double u = p.wind_speed_mps;
    if (p.hs_override_m) {
        s.hs_m = *p.hs_override_m;
    } else if (u > 0.0) {
        const double x = kGravity * p.fetch_m / (u * u);
        s.hs_m = std::min(kFetchHsCoeff * std::sqrt(x), kFullyDevelopedHs) * u * u / kGravity;
    }
    if (s.hs_m == 0.0) return s;
    s.tp_s = p.tp_override_s ? *p.tp_override_s : tp_from_hs(s.hs_m, u);
    return s;
}

SeaState resolve_swell(const SwellParams& p) {
    require(p.hs_m >= 0.0, "swell Hs must be non-negative");
    require(p.gamma > 0.0, "swell gamma must be positive");
    require(p.spreading_s >= 0.0, "swell spreading exponent must be non-negative");
    require(p.hs_m == 0.0 || p.tp_s > 0.0, "swell Tp must be positive");
    SeaState s;
    s.hs_m = p.hs_m;
    s.tp_s = p.hs_m > 0.0 ? p.tp_s : 0.0;
    s.gamma = p.gamma;
    s.spreading_s = p.spreading_s;
    s.mean_travel_rad = travel_rad(p.from_direction_deg);
    return s;
}

OceanSpectrum::OceanSpectrum(const WindSeaParams& wind_sea, const std::optional<SwellParams>& swell)
    : wind_sea_(resolve_wind_sea(wind_sea)), swell_(swell ? resolve_swell(*swell) : SeaState{}) {
    const std::array<const SeaState*, 2> comps{&wind_sea_, &swell_};
    for (std::size_t c = 0; c < comps.size(); ++c) {
        const SeaState& s = *comps[c];
        if (s.hs_m <= 0.0) continue;
        const double wp = 2.0 * kPi / s.tp_s;
        const double m0 = 0.25 * s.hs_m * 0.25 * s.hs_m;
        const double wp4 = wp * wp * wp * wp;
        shape_scale_[c] = m0 * wp4 / jonswap_shape_integral(s.gamma);
        spreading_norm_[c] = spreading_norm(s.spreading_s);
    }
}

double OceanSpectrum::frequency_density(double omega) const {
    double sum = 0.0;
    const std::array<const SeaState*, 2> comps{&wind_sea_, &swell_};
    for (std::size_t c = 0; c < comps.size(); ++c) {
        const SeaState& s = *comps[c];
        if (s.hs_m <= 0.0) continue;
        const double wp = 2.0 * kPi / s.tp_s;
        sum += shape_scale_[c] * jonswap_shape(omega / wp, s.gamma) / (wp * wp * wp * wp * wp);
    }
    return sum;
}

double OceanSpectrum::wavenumber_density(int component, double kx, double ky) const {
    require(component == 0 || component == 1, "component must be 0 or 1");
    const SeaState& s = component == 0 ? wind_sea_ : swell_;
    const auto c = static_cast<std::size_t>(component);
    const double k = std::hypot(kx, ky);
    if (s.hs_m <= 0.0 || k <= 0.0) return 0.0;
    const double omega = std::sqrt(kGravity * k);
    const double wp = 2.0 * kPi / s.tp_s;
    const double s_omega =
        shape_scale_[c] * jonswap_shape(omega / wp, s.gamma) / (wp * wp * wp * wp * wp);
    const double dtheta = std::remainder(std::atan2(ky, kx) - s.mean_travel_rad, 2.0 * kPi);
    const double d = spreading_norm_[c] * std::pow(std::cos(0.5 * dtheta), 2.0 * s.spreading_s);
    const double domega_dk = kGravity / (2.0 * omega);
    return s_omega * d * domega_dk / k;
}

double OceanSpectrum::wavenumber_density(double kx, double ky) const {
    return wavenumber_density(0, kx, ky) + wavenumber_density(1, kx, ky);
}

double OceanSpectrum::significant_height() const {
    return std::hypot(wind_sea_.hs_m, swell_.hs_m);
}

std::array<CascadeBand, kCascadeCount> cascade_bands(const CascadeLayout& layout) {
    std::array<CascadeBand, kCascadeCount> bands{};
    for (int i = 0; i < kCascadeCount; ++i) {
        const double l = layout.patch_m[static_cast<std::size_t>(i)];
        require(l > 0.0, "cascade patch sizes must be positive");
        require(i == 0 || l < layout.patch_m[static_cast<std::size_t>(i - 1)],
                "cascade patch sizes must be strictly decreasing");
        CascadeBand& b = bands[static_cast<std::size_t>(i)];
        b.patch_m = l;
        b.dk = 2.0 * kPi / l;
        const int outer = i + 1 < kCascadeCount ? kPhysicsBlock / 2 : kCascadeResolution / 2;
        b.k_max = outer * b.dk;
        b.k_min = i == 0 ? 0.0 : bands[static_cast<std::size_t>(i - 1)].k_max;
    }
    return bands;
}

OceanAmplitudes::OceanAmplitudes(const OceanSpectrum& spectrum, std::uint64_t seed,
                                 const CascadeLayout& layout)
    : bands_(cascade_bands(layout)) {
    constexpr int n = kCascadeResolution;
    constexpr int half = n / 2;
    constexpr std::size_t cells = static_cast<std::size_t>(n) * n;

    std::array<std::array<std::vector<double>, 2>, kCascadeCount> energy;
    std::array<double, 2> raw{0.0, 0.0};
    for (int i = 0; i < kCascadeCount; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const CascadeBand& b = bands_[ui];
        const int outer = i + 1 < kCascadeCount ? kPhysicsBlock / 2 : half;
        const long outer2 = static_cast<long>(outer) * outer;
        // In this cascade's grid units the inner edge is rarely an integer radius, so it carries
        // a tolerance; the outer edge is an exact integer so a boundary cell is never in two bands.
        const double inner = b.k_min / b.dk;
        const double inner2 = inner * inner * (1.0 - 1e-9);
        const double dk2 = b.dk * b.dk;
        for (auto& e : energy[ui]) e.assign(cells, 0.0);
        for (int row = 0; row < n; ++row) {
            const int my = row - half;
            for (int col = 0; col < n; ++col) {
                const int mx = col - half;
                const long r2 = static_cast<long>(mx) * mx + static_cast<long>(my) * my;
                if (r2 == 0 || r2 >= outer2 || static_cast<double>(r2) < inner2) continue;
                const std::size_t idx = static_cast<std::size_t>(row) * n + col;
                for (int c = 0; c < 2; ++c) {
                    const double e = spectrum.wavenumber_density(c, mx * b.dk, my * b.dk) * dk2;
                    energy[ui][static_cast<std::size_t>(c)][idx] = e;
                    raw[static_cast<std::size_t>(c)] += e;
                }
            }
        }
    }

    const std::array<double, 2> hs{spectrum.wind_sea().hs_m, spectrum.swell().hs_m};
    std::array<double, 2> scale{0.0, 0.0};
    for (std::size_t c = 0; c < 2; ++c) {
        if (hs[c] <= 0.0) continue;
        require(raw[c] > 0.0, "spectrum has no energy on the resolved wavenumbers");
        scale[c] = 0.25 * hs[c] * 0.25 * hs[c] / raw[c];
    }

    for (int i = 0; i < kCascadeCount; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        std::vector<float>& out = data_[ui];
        out.assign(2 * cells, 0.0f);
        std::uint64_t state = seed ^ (0xD1B54A32D192ED03ULL * static_cast<std::uint64_t>(i + 1));
        for (std::size_t idx = 0; idx < cells; ++idx) {
            // Drawn for every cell so a cell's phase does not depend on which cells are non-zero.
            const double phase =
                static_cast<double>(splitmix(state) >> 11) * 0x1.0p-53 * 2.0 * kPi;
            const double e = scale[0] * energy[ui][0][idx] + scale[1] * energy[ui][1][idx];
            if (e <= 0.0) continue;
            const double amp = std::sqrt(0.5 * e);
            out[2 * idx] = static_cast<float>(amp * std::cos(phase));
            out[2 * idx + 1] = static_cast<float>(amp * std::sin(phase));
        }
    }
}

const std::vector<float>& OceanAmplitudes::cascade(int index) const {
    require(index >= 0 && index < kCascadeCount, "cascade index out of range");
    return data_[static_cast<std::size_t>(index)];
}

std::vector<float> OceanAmplitudes::central_block(int index) const {
    const std::vector<float>& src = cascade(index);
    constexpr int n = kCascadeResolution;
    constexpr int p = kPhysicsBlock;
    constexpr int start = n / 2 - p / 2;
    std::vector<float> out(2 * static_cast<std::size_t>(p) * p);
    for (int row = 0; row < p; ++row) {
        for (int col = 0; col < p; ++col) {
            const std::size_t s = 2 * (static_cast<std::size_t>(start + row) * n + start + col);
            const std::size_t d = 2 * (static_cast<std::size_t>(row) * p + col);
            out[d] = src[s];
            out[d + 1] = src[s + 1];
        }
    }
    return out;
}

double OceanAmplitudes::significant_height() const {
    double sum = 0.0;
    for (const auto& data : data_) {
        for (const float v : data) sum += static_cast<double>(v) * v;
    }
    return 4.0 * std::sqrt(2.0 * sum);
}

}  // namespace sail::ocean
