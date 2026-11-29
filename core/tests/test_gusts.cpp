#include <doctest/doctest.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

#include "sail/gusts.hpp"

namespace {

using namespace sail;

constexpr double kKnot = 0.514444444444;

std::shared_ptr<const WindField> base_wind() {
    return std::make_shared<LogProfileWind>(12.0 * kKnot, 225.0);
}

struct Stats {
    double mean_speed = 0.0;
    double speed_sigma = 0.0;
    double dir_sigma_deg = 0.0;
};

Stats measure(const GustWind& gust, const WindField& base) {
    std::mt19937_64 rng(7);
    std::uniform_real_distribution<double> pos(-20000.0, 20000.0);
    std::uniform_real_distribution<double> time(0.0, 3600.0);
    constexpr int kN = 100000;
    double s1 = 0.0, s2 = 0.0, d2 = 0.0;
    for (int i = 0; i < kN; ++i) {
        const Vec3 p(pos(rng), pos(rng), 10.0);
        const double t = time(rng);
        const Vec3 v = gust.sample(p, t);
        const Vec3 b = base.sample(p, t);
        const double sp = v.head<2>().norm();
        s1 += sp;
        s2 += sp * sp;
        const double d = std::atan2(v.x() * b.y() - v.y() * b.x(), v.x() * b.x() + v.y() * b.y());
        d2 += d * d;
    }
    Stats out;
    out.mean_speed = s1 / kN;
    out.speed_sigma = std::sqrt(s2 / kN - out.mean_speed * out.mean_speed);
    out.dir_sigma_deg = std::sqrt(d2 / kN) * 180.0 / std::numbers::pi;
    return out;
}

}  // namespace

TEST_CASE("gusts_statistics_match_settings") {
    const auto base = base_wind();
    GustParams params;
    params.sigma_speed_kn = 2.0;
    params.sigma_dir_deg = 8.0;
    const GustWind gust(base, params);
    const Stats s = measure(gust, *base);
    const double u = 12.0 * kKnot;
    CHECK(s.mean_speed == doctest::Approx(u).epsilon(0.02));
    CHECK(s.speed_sigma == doctest::Approx(2.0 * kKnot).epsilon(0.10));
    CHECK(s.dir_sigma_deg == doctest::Approx(8.0).epsilon(0.10));
}

TEST_CASE("gusts_zero_strength_is_bitwise_the_base_field") {
    const auto base = base_wind();
    const GustWind gust(base, GustParams{});
    for (double z : {0.5, 3.0, 10.0, 15.0}) {
        const Vec3 p(123.4, -567.8, z);
        const Vec3 a = gust.sample(p, 42.0);
        const Vec3 b = base->sample(p, 42.0);
        CHECK(std::memcmp(a.data(), b.data(), sizeof(double) * 3) == 0);
    }
}

TEST_CASE("gusts_pattern_translates_with_the_mean_wind") {
    const auto base = base_wind();
    GustParams params;
    params.sigma_speed_kn = 3.0;
    params.sigma_dir_deg = 10.0;
    params.time_scale_s = 0.0;
    const GustWind gust(base, params);
    const Vec3 u = base->sample(Vec3(0.0, 0.0, 10.0), 0.0);
    for (double dt : {5.0, 60.0, 600.0}) {
        for (double x : {-300.0, 0.0, 411.0}) {
            const Vec3 p(x, 2.0 * x + 50.0, 10.0);
            const Vec3 a = gust.sample(p, 10.0);
            const Vec3 b = gust.sample(p + u * dt, 10.0 + dt);
            CHECK((a - b).norm() < 1e-8);
        }
    }
}

TEST_CASE("gusts_time_evolution_changes_the_pattern") {
    const auto base = base_wind();
    GustParams params;
    params.sigma_speed_kn = 3.0;
    params.time_scale_s = 30.0;
    const GustWind gust(base, params);
    const Vec3 u = base->sample(Vec3(0.0, 0.0, 10.0), 0.0);
    const Vec3 p(10.0, 20.0, 10.0);
    CHECK((gust.sample(p, 10.0) - gust.sample(p + u * 60.0, 70.0)).norm() > 1e-3);
}

TEST_CASE("gusts_deterministic_for_seed_and_different_across_seeds") {
    const auto base = base_wind();
    GustParams params;
    params.sigma_speed_kn = 2.0;
    params.sigma_dir_deg = 5.0;
    params.seed = 11;
    const GustWind a(base, params);
    const GustWind b(base, params);
    params.seed = 12;
    const GustWind c(base, params);
    int differing = 0;
    for (int i = 0; i < 50; ++i) {
        const Vec3 p(37.0 * i, -91.0 * i, 10.0);
        CHECK(a.sample(p, 3.0 * i) == b.sample(p, 3.0 * i));
        if ((a.sample(p, 3.0 * i) - c.sample(p, 3.0 * i)).norm() > 1e-6) ++differing;
    }
    CHECK(differing > 40);
}

TEST_CASE("gusts_speed_perturbation_keeps_the_log_profile") {
    const auto base = base_wind();
    GustParams params;
    params.sigma_speed_kn = 3.0;
    const GustWind gust(base, params);
    const Vec3 lo(100.0, 200.0, 2.0), hi(100.0, 200.0, 10.0);
    const double ratio_gust = gust.sample(lo, 5.0).norm() / gust.sample(hi, 5.0).norm();
    const double ratio_base = base->sample(lo, 5.0).norm() / base->sample(hi, 5.0).norm();
    CHECK(ratio_gust == doctest::Approx(ratio_base).epsilon(1e-9));
}

TEST_CASE("gusts_runtime_parameters_and_validation") {
    const auto base = base_wind();
    GustWind gust(base, GustParams{});
    const Vec3 p(50.0, 60.0, 10.0);
    CHECK(gust.sample(p, 1.0) == base->sample(p, 1.0));
    GustParams params;
    params.sigma_speed_kn = 2.0;
    gust.set_params(params);
    CHECK(gust.sample(p, 1.0) != base->sample(p, 1.0));
    params.puff_scale_m = 0.0;
    CHECK_THROWS_AS(gust.set_params(params), std::invalid_argument);
    CHECK_THROWS_AS(GustWind(nullptr, GustParams{}), std::invalid_argument);
}

TEST_CASE("gusts_grid_matches_point_samples") {
    const auto base = base_wind();
    GustParams params;
    params.sigma_speed_kn = 2.5;
    const GustWind gust(base, params);
    constexpr int n = 8;
    std::vector<float> grid(n * n);
    gust.sample_speed_ratio_grid(100.0, -50.0, 400.0, n, 20.0, grid.data());
    const double cell = 400.0 / n;
    for (int row : {0, 3, 7}) {
        for (int col : {0, 4, 7}) {
            const Vec3 p(100.0 - 200.0 + (col + 0.5) * cell, -50.0 - 200.0 + (row + 0.5) * cell,
                         10.0);
            const double expected = gust.sample(p, 20.0).norm() / base->sample(p, 20.0).norm();
            CHECK(grid[row * n + col] == doctest::Approx(expected).epsilon(1e-5));
        }
    }
}

TEST_CASE("gusts_rebuilt_for_a_new_mean_wind_keep_the_puffs_in_place") {
    GustParams p;
    p.sigma_speed_kn = 3.0;
    const auto before = std::make_shared<LogProfileWind>(10.0 * kKnot, 225.0);
    const auto after = std::make_shared<LogProfileWind>(14.0 * kKnot, 200.0);
    const GustWind old_field(before, p);
    GustWind new_field(after, p);
    const double t = 600.0;
    new_field.continue_advection(old_field, t);
    CHECK((new_field.advection(t) - old_field.advection(t)).norm() < 1e-9);

    // The speed term is sigma f / U10, so f is the same where the puffs have not moved.
    const auto f = [](const GustWind& g, const WindField& base, double x, double y, double tt) {
        const double u10 = base.sample(Vec3(x, y, 10.0), tt).norm();
        return (g.sample(Vec3(x, y, 10.0), tt).norm() / u10 - 1.0) * u10;
    };
    for (const double x : {-300.0, 0.0, 450.0}) {
        for (const double y : {-200.0, 150.0}) {
            CHECK(f(new_field, *after, x, y, t) == doctest::Approx(f(old_field, *before, x, y, t)));
        }
    }

    // Then the pattern moves on at the new mean wind.
    const Vec3 u = after->sample(Vec3(0.0, 0.0, 10.0), 0.0);
    const double dt = 30.0;
    CHECK((new_field.advection(t + dt) - new_field.advection(t) - dt * Vec3(u.x(), u.y(), 0.0))
              .norm() < 1e-9);

    // Without it the pattern would have jumped by the change in mean velocity times t.
    const GustWind fresh(after, p);
    CHECK((fresh.advection(t) - old_field.advection(t)).norm() > 100.0);
}
