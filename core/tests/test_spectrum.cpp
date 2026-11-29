#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>

#include "sail/gravity.hpp"
#include "sail/ocean/spectrum.hpp"

namespace {

using namespace sail::ocean;

constexpr double kPi = std::numbers::pi;
constexpr int kN = kCascadeResolution;

WindSeaParams wind_sea(double hs, double from_deg = 225.0) {
    WindSeaParams p;
    p.wind_speed_mps = 10.0;
    p.fetch_m = 50000.0;
    p.from_direction_deg = from_deg;
    p.hs_override_m = hs;
    return p;
}

double hs_from_frequency_integral(const OceanSpectrum& s) {
    constexpr double kLo = 0.02;
    constexpr double kHi = 40.0;
    constexpr int kSteps = 200000;
    const double h = (kHi - kLo) / kSteps;
    double sum = 0.5 * (s.frequency_density(kLo) + s.frequency_density(kHi));
    for (int i = 1; i < kSteps; ++i) sum += s.frequency_density(kLo + i * h);
    return 4.0 * std::sqrt(sum * h);
}

double hs_from_wavenumber_integral(const OceanSpectrum& s) {
    constexpr int kRadial = 1500;
    constexpr int kAngular = 360;
    const double log_lo = std::log(1e-4);
    const double log_hi = std::log(200.0);
    const double dl = (log_hi - log_lo) / kRadial;
    const double dth = 2.0 * kPi / kAngular;
    double sum = 0.0;
    for (int i = 0; i < kRadial; ++i) {
        const double k = std::exp(log_lo + (i + 0.5) * dl);
        for (int j = 0; j < kAngular; ++j) {
            const double th = (j + 0.5) * dth;
            sum += s.wavenumber_density(k * std::cos(th), k * std::sin(th)) * k * k * dl * dth;
        }
    }
    return 4.0 * std::sqrt(sum);
}

bool all_zero(const OceanAmplitudes& a) {
    for (int c = 0; c < kCascadeCount; ++c) {
        for (const float v : a.cascade(c)) {
            if (v != 0.0f) return false;
        }
    }
    return true;
}

}  // namespace

TEST_CASE("spectrum_integrated_hs_matches_request") {
    for (const double hs : {0.5, 1.5, 3.0}) {
        CAPTURE(hs);
        const OceanSpectrum s(wind_sea(hs), std::nullopt);
        CHECK(s.significant_height() == doctest::Approx(hs));
        CHECK(hs_from_frequency_integral(s) == doctest::Approx(hs).epsilon(0.05));
        CHECK(hs_from_wavenumber_integral(s) == doctest::Approx(hs).epsilon(0.05));
    }

    SwellParams swell;
    swell.hs_m = 1.0;
    swell.tp_s = 11.0;
    swell.from_direction_deg = 270.0;
    const OceanSpectrum mixed(wind_sea(1.0), swell);
    CHECK(hs_from_frequency_integral(mixed) == doctest::Approx(std::sqrt(2.0)).epsilon(0.05));
    CHECK(hs_from_wavenumber_integral(mixed) == doctest::Approx(std::sqrt(2.0)).epsilon(0.05));
}

TEST_CASE("spectrum_amplitude_hs_matches_request") {
    for (const double hs : {0.5, 1.5, 3.0}) {
        CAPTURE(hs);
        const OceanSpectrum s(wind_sea(hs), std::nullopt);
        const OceanAmplitudes a(s, 42);
        CHECK(a.significant_height() == doctest::Approx(hs).epsilon(0.05));

        double sum = 0.0;
        for (int c = 0; c < kCascadeCount; ++c) {
            REQUIRE(a.cascade(c).size() == 2u * kN * kN);
            for (const float v : a.cascade(c)) sum += static_cast<double>(v) * v;
        }
        CHECK(4.0 * std::sqrt(2.0 * sum) == doctest::Approx(hs).epsilon(0.05));
    }

    SwellParams swell;
    swell.hs_m = 1.2;
    swell.tp_s = 13.0;
    swell.from_direction_deg = 300.0;
    const OceanAmplitudes mixed(OceanSpectrum(wind_sea(0.9), swell), 3);
    CHECK(mixed.significant_height() == doctest::Approx(std::hypot(0.9, 1.2)).epsilon(0.05));
}

TEST_CASE("spectrum_same_seed_reproduces_arrays") {
    SwellParams swell;
    swell.hs_m = 0.8;
    const OceanSpectrum s(wind_sea(1.5), swell);
    const OceanAmplitudes a(s, 1234);
    const OceanAmplitudes b(s, 1234);
    const OceanAmplitudes c(s, 1235);
    bool any_differs = false;
    for (int i = 0; i < kCascadeCount; ++i) {
        CHECK(a.cascade(i) == b.cascade(i));
        if (a.cascade(i) != c.cascade(i)) any_differs = true;
    }
    CHECK(any_differs);
}

TEST_CASE("spectrum_zero_hs_gives_all_zero_amplitudes") {
    const OceanAmplitudes from_override(OceanSpectrum(wind_sea(0.0), std::nullopt), 9);
    CHECK(all_zero(from_override));
    CHECK(from_override.significant_height() == 0.0);

    WindSeaParams calm;
    calm.wind_speed_mps = 0.0;
    SwellParams no_swell;
    no_swell.hs_m = 0.0;
    const OceanAmplitudes from_calm(OceanSpectrum(calm, no_swell), 9);
    CHECK(all_zero(from_calm));
}

TEST_CASE("spectrum_cascade_bands_tile_without_overlap") {
    const auto bands = cascade_bands({});
    CHECK(bands[0].k_min == 0.0);
    for (int i = 1; i < kCascadeCount; ++i) CHECK(bands[i].k_min == bands[i - 1].k_max);
    CHECK(bands[kCascadeCount - 1].k_max ==
          doctest::Approx(kN / 2 * bands[kCascadeCount - 1].dk));

    SwellParams swell;
    swell.hs_m = 1.0;
    swell.tp_s = 9.0;
    swell.spreading_s = 2.0;
    const OceanAmplitudes a(OceanSpectrum(wind_sea(2.0), swell), 77);

    for (int c = 0; c < 2; ++c) {
        CAPTURE(c);
        const auto& full = a.cascade(c);
        const auto block = a.central_block(c);
        REQUIRE(block.size() == 2u * kPhysicsBlock * kPhysicsBlock);
        double full_sum = 0.0, block_sum = 0.0;
        for (const float v : full) full_sum += static_cast<double>(v) * v;
        for (const float v : block) block_sum += static_cast<double>(v) * v;
        CHECK(full_sum > 0.0);
        CHECK(block_sum == doctest::Approx(full_sum).epsilon(1e-12));
    }

    for (int c = 0; c < kCascadeCount; ++c) {
        CAPTURE(c);
        const auto& d = a.cascade(c);
        const double dk = a.bands()[c].dk;
        for (int row = 0; row < kN; ++row) {
            for (int col = 0; col < kN; ++col) {
                const std::size_t idx = static_cast<std::size_t>(row) * kN + col;
                if (d[2 * idx] == 0.0f && d[2 * idx + 1] == 0.0f) continue;
                const double k = std::hypot((col - kN / 2) * dk, (row - kN / 2) * dk);
                CHECK(k >= a.bands()[c].k_min * (1.0 - 1e-9));
                CHECK(k < a.bands()[c].k_max);
                const int mrow = kN - row;
                const int mcol = kN - col;
                CHECK(mrow < kN);
                CHECK(mcol < kN);
            }
        }
    }
}

TEST_CASE("spectrum_fetch_limited_wind_sea") {
    WindSeaParams p;
    p.wind_speed_mps = 10.0;
    p.fetch_m = 10000.0;
    const double g = sail::kGravity;
    const double x = g * p.fetch_m / 100.0;
    const SeaState short_fetch = resolve_wind_sea(p);
    CHECK(short_fetch.hs_m == doctest::Approx(1.6e-3 * std::sqrt(x) * 100.0 / g));
    CHECK(short_fetch.tp_s == doctest::Approx(0.286 * std::cbrt(x) * 10.0 / g));

    p.fetch_m = 1e7;
    const SeaState developed = resolve_wind_sea(p);
    CHECK(developed.hs_m == doctest::Approx(0.2433 * 100.0 / g));
    CHECK(developed.tp_s == doctest::Approx(8.134 * 10.0 / g));

    p.fetch_m = 10000.0;
    p.hs_override_m = short_fetch.hs_m;
    CHECK(resolve_wind_sea(p).tp_s == doctest::Approx(short_fetch.tp_s));

    p.hs_override_m = -1.0;
    CHECK_THROWS_AS(resolve_wind_sea(p), std::invalid_argument);
}

TEST_CASE("spectrum_direction_is_where_waves_come_from") {
    const SeaState from_north = resolve_wind_sea(wind_sea(1.0, 0.0));
    CHECK(from_north.mean_travel_rad == doctest::Approx(-kPi / 2.0));
    const SeaState from_east = resolve_wind_sea(wind_sea(1.0, 90.0));
    CHECK(std::abs(from_east.mean_travel_rad) == doctest::Approx(kPi));

    const OceanSpectrum s(wind_sea(1.0, 0.0), std::nullopt);
    const double k = 0.5;
    CHECK(s.wavenumber_density(0.0, -k) > 100.0 * s.wavenumber_density(0.0, k));
}
