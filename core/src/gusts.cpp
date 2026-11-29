#include "sail/gusts.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace sail {

namespace {

constexpr double kKnot = 0.514444444444;
constexpr double kSecondOctaveWeight = 0.5;

std::uint64_t splitmix(std::uint64_t& s) {
    s += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = s;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

std::array<std::uint8_t, 512> make_permutation(std::uint64_t seed) {
    std::array<std::uint8_t, 256> p{};
    std::iota(p.begin(), p.end(), std::uint8_t{0});
    std::uint64_t state = seed;
    for (int i = 255; i > 0; --i) {
        const auto j = static_cast<int>(splitmix(state) % static_cast<std::uint64_t>(i + 1));
        std::swap(p[i], p[j]);
    }
    std::array<std::uint8_t, 512> out{};
    for (int i = 0; i < 512; ++i) out[i] = p[i & 255];
    return out;
}

constexpr int kGrad3[12][3] = {{1, 1, 0}, {-1, 1, 0}, {1, -1, 0}, {-1, -1, 0},
                               {1, 0, 1}, {-1, 0, 1}, {1, 0, -1}, {-1, 0, -1},
                               {0, 1, 1}, {0, -1, 1}, {0, 1, -1}, {0, -1, -1}};

// Gustavson's 3D simplex noise, roughly in [-1, 1].
double simplex3(const std::array<std::uint8_t, 512>& perm, double x, double y, double z) {
    constexpr double F3 = 1.0 / 3.0;
    constexpr double G3 = 1.0 / 6.0;
    const double s = (x + y + z) * F3;
    const int i = static_cast<int>(std::floor(x + s));
    const int j = static_cast<int>(std::floor(y + s));
    const int k = static_cast<int>(std::floor(z + s));
    const double t = (i + j + k) * G3;
    const double x0 = x - (i - t);
    const double y0 = y - (j - t);
    const double z0 = z - (k - t);

    int i1, j1, k1, i2, j2, k2;
    if (x0 >= y0) {
        if (y0 >= z0) { i1 = 1; j1 = 0; k1 = 0; i2 = 1; j2 = 1; k2 = 0; }
        else if (x0 >= z0) { i1 = 1; j1 = 0; k1 = 0; i2 = 1; j2 = 0; k2 = 1; }
        else { i1 = 0; j1 = 0; k1 = 1; i2 = 1; j2 = 0; k2 = 1; }
    } else {
        if (y0 < z0) { i1 = 0; j1 = 0; k1 = 1; i2 = 0; j2 = 1; k2 = 1; }
        else if (x0 < z0) { i1 = 0; j1 = 1; k1 = 0; i2 = 0; j2 = 1; k2 = 1; }
        else { i1 = 0; j1 = 1; k1 = 0; i2 = 1; j2 = 1; k2 = 0; }
    }

    const double cx[4] = {x0, x0 - i1 + G3, x0 - i2 + 2.0 * G3, x0 - 1.0 + 3.0 * G3};
    const double cy[4] = {y0, y0 - j1 + G3, y0 - j2 + 2.0 * G3, y0 - 1.0 + 3.0 * G3};
    const double cz[4] = {z0, z0 - k1 + G3, z0 - k2 + 2.0 * G3, z0 - 1.0 + 3.0 * G3};
    const int di[4] = {0, i1, i2, 1};
    const int dj[4] = {0, j1, j2, 1};
    const int dk[4] = {0, k1, k2, 1};

    const int ii = i & 255, jj = j & 255, kk = k & 255;
    double n = 0.0;
    for (int c = 0; c < 4; ++c) {
        double a = 0.6 - cx[c] * cx[c] - cy[c] * cy[c] - cz[c] * cz[c];
        if (a < 0.0) continue;
        const int g = perm[ii + di[c] + perm[jj + dj[c] + perm[kk + dk[c]]]] % 12;
        a *= a;
        n += a * a * (kGrad3[g][0] * cx[c] + kGrad3[g][1] * cy[c] + kGrad3[g][2] * cz[c]);
    }
    return 32.0 * n;
}

// The raw noise has no closed-form variance, so it is measured once on a fixed pseudo-random cloud.
double unit_noise_rms() {
    static const double rms = [] {
        const auto perm = make_permutation(12345);
        std::uint64_t state = 99;
        constexpr int kSamples = 200000;
        double sum = 0.0;
        for (int n = 0; n < kSamples; ++n) {
            const double u[3] = {
                static_cast<double>(splitmix(state) >> 11) * 0x1.0p-53 * 400.0,
                static_cast<double>(splitmix(state) >> 11) * 0x1.0p-53 * 400.0,
                static_cast<double>(splitmix(state) >> 11) * 0x1.0p-53 * 400.0};
            const double v = simplex3(perm, u[0], u[1], u[2]);
            sum += v * v;
        }
        return std::sqrt(sum / kSamples);
    }();
    return rms;
}

}  // namespace

GustWind::GustWind(std::shared_ptr<const WindField> base, const GustParams& params)
    : base_(std::move(base)) {
    if (!base_) throw std::invalid_argument("GustWind: base field is null");
    set_params(params);
    mean_velocity_ = base_->sample(Vec3(0.0, 0.0, 10.0), 0.0);
    mean_velocity_.z() = 0.0;
}

Vec3 GustWind::advection(double t) const {
    return advection_origin_ + mean_velocity_ * (t - advection_time_);
}

void GustWind::continue_advection(const GustWind& previous, double t) {
    advection_origin_ = previous.advection(t);
    advection_time_ = t;
}

void GustWind::set_params(const GustParams& params) {
    if (!(params.sigma_speed_kn >= 0.0) || !(params.sigma_dir_deg >= 0.0) ||
        !(params.puff_scale_m > 0.0) || !(params.time_scale_s >= 0.0) ||
        !std::isfinite(params.puff_scale_m) || !std::isfinite(params.time_scale_s)) {
        throw std::invalid_argument("GustWind: invalid parameters");
    }
    perm_ = make_permutation(params.seed);
    params_ = params;
}

// Unit-variance field; `offset` decorrelates the direction field from the speed field.
double GustWind::noise_field(double x, double y, double t, double offset) const {
    const Vec3 shift = advection(t);
    const double ax = (x - shift.x()) / params_.puff_scale_m;
    const double ay = (y - shift.y()) / params_.puff_scale_m;
    const double az = params_.time_scale_s > 0.0 ? t / params_.time_scale_s : 0.0;
    const double n1 = simplex3(perm_, ax + offset, ay + offset, az + offset);
    const double n2 = simplex3(perm_, 2.0 * ax + offset + 17.3, 2.0 * ay + offset - 9.1,
                               2.0 * az + offset + 5.7);
    const double norm = unit_noise_rms() * std::sqrt(1.0 + kSecondOctaveWeight * kSecondOctaveWeight);
    return (n1 + kSecondOctaveWeight * n2) / norm;
}

double GustWind::speed_ratio(double x, double y, double t, double u10) const {
    if (params_.sigma_speed_kn == 0.0 || !(u10 > 0.0)) return 1.0;
    const double r = 1.0 + params_.sigma_speed_kn * kKnot * noise_field(x, y, t, 0.0) / u10;
    return std::max(r, 0.0);
}

Vec3 GustWind::sample(const Vec3& p, double t) const {
    Vec3 v = base_->sample(p, t);
    if (params_.sigma_speed_kn == 0.0 && params_.sigma_dir_deg == 0.0) return v;

    if (params_.sigma_speed_kn != 0.0) {
        const double u10 = base_->sample(Vec3(p.x(), p.y(), 10.0), t).norm();
        v *= speed_ratio(p.x(), p.y(), t, u10);
    }
    if (params_.sigma_dir_deg != 0.0) {
        const double d = params_.sigma_dir_deg * std::numbers::pi / 180.0 *
                         noise_field(p.x(), p.y(), t, 1000.5);
        const double c = std::cos(d), s = std::sin(d);
        v = Vec3(c * v.x() - s * v.y(), s * v.x() + c * v.y(), v.z());
    }
    return v;
}

void GustWind::sample_speed_ratio_grid(double centre_x, double centre_y, double size_m, int n,
                                       double t, float* out) const {
    if (n <= 0) return;
    const double cell = size_m / n;
    for (int row = 0; row < n; ++row) {
        const double y = centre_y - 0.5 * size_m + (row + 0.5) * cell;
        for (int col = 0; col < n; ++col) {
            const double x = centre_x - 0.5 * size_m + (col + 0.5) * cell;
            const double u10 = base_->sample(Vec3(x, y, 10.0), t).norm();
            out[static_cast<std::size_t>(row) * n + col] =
                static_cast<float>(speed_ratio(x, y, t, u10));
        }
    }
}

}  // namespace sail
