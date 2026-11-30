#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>

#include "sail/gravity.hpp"
#include "sail/ocean/heightfield.hpp"
#include "sail/ocean/spectrum.hpp"

namespace {

using namespace sail::ocean;
using sail::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr int kP = kPhysicsBlock;
constexpr double kPatch0 = 512.0;
constexpr double kPatch1 = 128.0;

#ifdef NDEBUG
constexpr bool kTimingUnreliable = false;
#else
constexpr bool kTimingUnreliable = true;
#endif

std::vector<float> empty_block() { return std::vector<float>(2 * kP * kP, 0.0f); }

void set_cell(std::vector<float>& block, int mx, int my, std::complex<double> h0) {
    const std::size_t i = 2 * (static_cast<std::size_t>(my + kP / 2) * kP + (mx + kP / 2));
    block[i] = static_cast<float>(h0.real());
    block[i + 1] = static_cast<float>(h0.imag());
}

// One wave of amplitude `a` on wavenumber cell (mx, my) of a cascade with patch side `patch`.
struct Wave {
    double a = 0.0;
    double phase = 0.0;
    double kx = 0.0;
    double ky = 0.0;
    double k = 0.0;
    double omega = 0.0;

    Wave(int mx, int my, double patch, double amplitude, double phi)
        : a(amplitude), phase(phi), kx(mx * 2.0 * kPi / patch), ky(my * 2.0 * kPi / patch),
          k(std::hypot(kx, ky)), omega(std::sqrt(sail::kGravity * k)) {}

    double theta(double x, double y, double t) const { return kx * x + ky * y - omega * t + phase; }
};

// Kepler's equation theta0 - c sin(theta0) = theta, which inverts the trochoid's horizontal
// displacement along the wave.
double trochoid_label_phase(double theta, double c) {
    double e = theta;
    for (int i = 0; i < 50; ++i) e -= (e - c * std::sin(e) - theta) / (1.0 - c * std::cos(e));
    return e;
}

void check_wave(const OceanHeightfield& field, const Wave& w, double chop, double x, double y,
                double z, double t) {
    const double theta = w.theta(x, y, t);
    const double th0 = chop > 0.0 ? trochoid_label_phase(theta, chop * w.k * w.a) : theta;
    const double decay = std::exp(w.k * std::min(z, 0.0));
    const double speed = w.a * w.omega * decay;

    const WaveSample s = field.sample(x, y, t, z);
    CHECK(std::abs(s.height - w.a * std::cos(th0)) <= 0.01 * w.a);
    CHECK(std::abs(s.velocity.x() - speed * std::cos(th0) * w.kx / w.k) <= 0.01 * w.a * w.omega);
    CHECK(std::abs(s.velocity.y() - speed * std::cos(th0) * w.ky / w.k) <= 0.01 * w.a * w.omega);
    CHECK(std::abs(s.velocity.z() - speed * std::sin(th0)) <= 0.01 * w.a * w.omega);
}

void sweep(OceanHeightfield& field, const Wave& w, double chop) {
    for (int step = 0; step < 400; ++step) {
        const double t = 0.005 * step;
        field.advance_to(t);
        for (int i = 0; i < 9; ++i) {
            const double x = -700.0 + 173.3 * i;
            const double y = 41.0 - 97.1 * i;
            check_wave(field, w, chop, x, y, 0.0, t);
            check_wave(field, w, chop, x, y, -4.0, t);
        }
    }
}

}  // namespace

TEST_CASE("heightfield: a single component matches the analytic Airy wave") {
    const Wave w(1, 1, kPatch0, 0.4, 0.7);
    std::vector<float> b0 = empty_block();
    set_cell(b0, 1, 1, std::polar(0.5 * w.a, w.phase));
    HeightfieldParams params;
    params.choppiness = 0.0;
    OceanHeightfield field({b0, empty_block()}, {kPatch0, kPatch1}, params);
    CHECK(field.decay_wavenumber(0) == doctest::Approx(w.k));
    CHECK(field.decay_wavenumber(1) == 0.0);
    sweep(field, w, 0.0);
}

TEST_CASE("heightfield: a single choppy component matches the analytic Gerstner wave") {
    const Wave w(-1, 1, kPatch1, 0.6, -1.9);
    std::vector<float> b1 = empty_block();
    set_cell(b1, -1, 1, std::polar(0.5 * w.a, w.phase));
    OceanHeightfield field({empty_block(), b1}, {kPatch0, kPatch1});
    sweep(field, w, 1.0);
}

TEST_CASE("heightfield: the surface interfaces return the sample") {
    std::vector<float> b0 = empty_block();
    std::vector<float> b1 = empty_block();
    set_cell(b0, 3, -2, std::polar(0.3, 0.2));
    set_cell(b1, 2, 5, std::polar(0.05, 1.1));
    OceanHeightfield field({b0, b1}, {kPatch0, kPatch1});
    field.advance_to(3.31);
    const sail::WaterSurface& surface = field;
    const sail::WaterCurrent& current = field;
    const WaveSample s = field.sample(12.0, -40.0, 3.31, -1.5);
    CHECK(surface.height(12.0, -40.0, 3.31) == s.height);
    const Vec3 v = current.velocity(Vec3(12.0, -40.0, -1.5), 3.31);
    CHECK(v.x() == s.velocity.x());
    CHECK(v.y() == s.velocity.y());
    CHECK(v.z() == s.velocity.z());
}

TEST_CASE("heightfield: zero Hs gives exactly zero height and velocity") {
    WindSeaParams calm;
    calm.hs_override_m = 0.0;
    const OceanAmplitudes amplitudes(OceanSpectrum(calm, SwellParams{}), 3);
    OceanHeightfield field(amplitudes);
    for (int step = 0; step < 20; ++step) {
        const double t = 0.013 * step;
        field.advance_to(t);
        for (int i = 0; i < 10; ++i) {
            const WaveSample s = field.sample(31.0 * i - 100.0, 7.0 * i, t, -0.5 * i);
            CHECK(s.height == 0.0);
            CHECK(s.velocity.x() == 0.0);
            CHECK(s.velocity.y() == 0.0);
            CHECK(s.velocity.z() == 0.0);
        }
    }
}

TEST_CASE("heightfield: waves travel toward the spectrum's travel direction") {
    WindSeaParams sea;
    sea.wind_speed_mps = 10.0;
    sea.from_direction_deg = 0.0;
    sea.hs_override_m = 1.5;
    const OceanAmplitudes amplitudes(OceanSpectrum(sea, std::nullopt), 11);
    OceanHeightfield field(amplitudes);
    field.advance_to(5.0);
    // A wave's horizontal orbital velocity is in phase with its elevation along the travel
    // direction, so height times northward velocity averages negative for waves going south.
    double north = 0.0;
    double east = 0.0;
    for (int i = 0; i < 64; ++i) {
        for (int j = 0; j < 64; ++j) {
            const WaveSample s = field.sample(8.0 * i, 8.0 * j, 5.0);
            north += s.height * s.velocity.y();
            east += s.height * s.velocity.x();
        }
    }
    CHECK(north < 0.0);
    CHECK(std::abs(east) < 0.2 * std::abs(north));
}

TEST_CASE("heightfield: the field at a time does not depend on how it was reached") {
    WindSeaParams sea;
    sea.wind_speed_mps = 12.0;
    sea.from_direction_deg = 225.0;
    const OceanAmplitudes amplitudes(OceanSpectrum(sea, SwellParams{1.0, 11.0, 270.0}), 5);
    OceanHeightfield stepped(amplitudes);
    OceanHeightfield jumped(amplitudes);
    for (int step = 0; step <= 400; ++step) stepped.advance_to(0.005 * step);
    jumped.advance_to(1.733);
    jumped.advance_to(2.0);
    CHECK(stepped.bracket_start() == jumped.bracket_start());
    for (int i = 0; i < 25; ++i) {
        const double x = 13.7 * i - 150.0;
        const double y = 300.0 - 29.3 * i;
        const WaveSample a = stepped.sample(x, y, 2.004, -1.0);
        const WaveSample b = jumped.sample(x, y, 2.004, -1.0);
        CHECK(a.height == b.height);
        CHECK(a.velocity.x() == b.velocity.x());
        CHECK(a.velocity.y() == b.velocity.y());
        CHECK(a.velocity.z() == b.velocity.z());
    }
}

TEST_CASE("heightfield: invalid input is rejected") {
    std::vector<float> dc = empty_block();
    set_cell(dc, 0, 0, 0.1);
    std::vector<float> nyquist = empty_block();
    set_cell(nyquist, -kP / 2, 3, 0.1);
    const std::vector<float> short_block(10, 0.0f);
    CHECK_THROWS_AS(OceanHeightfield({dc, empty_block()}, {kPatch0, kPatch1}), std::invalid_argument);
    CHECK_THROWS_AS(OceanHeightfield({empty_block(), nyquist}, {kPatch0, kPatch1}),
                    std::invalid_argument);
    CHECK_THROWS_AS(OceanHeightfield({short_block, empty_block()}, {kPatch0, kPatch1}),
                    std::invalid_argument);
    CHECK_THROWS_AS(OceanHeightfield({empty_block(), empty_block()}, {0.0, kPatch1}),
                    std::invalid_argument);
    HeightfieldParams bad_rate;
    bad_rate.update_rate_hz = 0.0;
    CHECK_THROWS_AS(OceanHeightfield({empty_block(), empty_block()}, {kPatch0, kPatch1}, bad_rate),
                    std::invalid_argument);
}

// Each 200 Hz physics step samples the surface height at every hydrostatics vertex (801 hull and
// 2385 appendage) plus one volume correction, and the current at four foil and hull points.
// Ocean physics within 10% of a core leaves 2 ms per 50 Hz update interval.
TEST_CASE("bench_budget: one 50 Hz interval of ocean physics, 4 steps of 3191 samples, under 2 ms" *
          doctest::skip(kTimingUnreliable)) {
    WindSeaParams sea;
    sea.wind_speed_mps = 14.0;
    sea.from_direction_deg = 200.0;
    const OceanAmplitudes amplitudes(OceanSpectrum(sea, SwellParams{1.2, 12.0, 250.0}), 21);
    OceanHeightfield field(amplitudes);
    const sail::WaterSurface& surface = field;
    const sail::WaterCurrent& current = field;

    constexpr int kIntervals = 200;
    constexpr int kStepsPerInterval = 4;
    constexpr int kHeights = 3187;
    constexpr int kVelocities = 4;
    double sink = 0.0;
    const auto start = std::chrono::steady_clock::now();
    for (int step = 1; step <= kIntervals * kStepsPerInterval; ++step) {
        const double t = step / 200.0;
        field.advance_to(t);
        const double bx = 3.0 * t;
        const double by = -1.5 * t;
        for (int i = 0; i < kHeights; ++i) {
            const double x = bx + 0.21 * (i % 57) - 6.0;
            const double y = by + 0.17 * ((i / 57) % 24) - 2.0;
            sink += surface.height(x, y, t);
        }
        for (int i = 0; i < kVelocities; ++i) {
            sink += current.velocity(Vec3(bx + 1.3 * i - 2.0, by + 0.2 * i, -0.8 * i), t).x();
        }
    }
    const double micros =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    const double per_interval = micros / kIntervals;
    MESSAGE("ocean physics per 50 Hz interval: " << per_interval << " us");
    CHECK(std::isfinite(sink));
    CHECK(per_interval < 2000.0);
}
