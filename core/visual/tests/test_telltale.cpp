#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <vector>

#include "sailvis/telltale.hpp"

namespace {

using sailvis::TelltaleBands;
using sailvis::TelltaleRole;
using sailvis::TelltaleState;
using sailvis::Vec3f;

constexpr double kDeg = std::numbers::pi / 180.0;

TelltaleBands jib_bands() { return {3.0 * kDeg, 18.0 * kDeg, 8.0 * kDeg}; }
TelltaleBands main_bands() { return {3.0 * kDeg, 25.0 * kDeg, 9.0 * kDeg}; }

TelltaleState jib(bool windward, double deg) {
    return sailvis::telltale_state(TelltaleRole::jib_luff, windward, deg * kDeg, jib_bands());
}
TelltaleState main_leech(bool windward, double deg) {
    return sailvis::telltale_state(TelltaleRole::main_leech, windward, deg * kDeg, main_bands());
}

sailvis::RibbonFrame frame() {
    return sailvis::make_ribbon_frame({0, 0, 1}, {-1, 0, 0}, {0, 0, 1}, {0, 1, 0}, 1.0f);
}

Vec3f run(TelltaleState state, int steps, float phase0 = 0.0f) {
    const sailvis::RibbonFrame f = frame();
    sailvis::Ribbon r;
    sailvis::reset_ribbon(r, f, 0.12f);
    for (int k = 0; k < steps; ++k) {
        sailvis::step_ribbon(r, f, state, 0.12f, phase0 + 0.3f * static_cast<float>(k), 1.0f / 60.0f);
    }
    return r.x.back();
}

}  // namespace

TEST_CASE("telltale: jib luff bands") {
    CHECK(jib(true, 2.0) == TelltaleState::lifting);
    CHECK(jib(true, 8.0) == TelltaleState::lifting);
    CHECK(jib(true, 12.0) == TelltaleState::streaming);
    CHECK(jib(true, 30.0) == TelltaleState::streaming);
    CHECK(jib(false, 2.0) == TelltaleState::streaming);
    CHECK(jib(false, 18.0) == TelltaleState::streaming);
    CHECK(jib(false, 21.0) == TelltaleState::streaming);
    CHECK(jib(false, 23.0) == TelltaleState::stalling);
    CHECK(jib(false, 40.0) == TelltaleState::stalling);
}

TEST_CASE("telltale: the sign of the angle of attack does not matter") {
    CHECK(jib(false, -30.0) == TelltaleState::stalling);
    CHECK(jib(true, -2.0) == TelltaleState::lifting);
}

TEST_CASE("telltale: main leech bands") {
    CHECK(main_leech(true, 5.0) == TelltaleState::lifting);
    CHECK(main_leech(true, 20.0) == TelltaleState::streaming);
    CHECK(main_leech(false, 5.0) == TelltaleState::streaming);
    CHECK(main_leech(false, 25.0) == TelltaleState::streaming);
    CHECK(main_leech(false, 33.0) == TelltaleState::streaming);
    CHECK(main_leech(false, 35.0) == TelltaleState::curling);
    CHECK(main_leech(true, 60.0) == TelltaleState::streaming);
}

TEST_CASE("telltale: band edges are ordered") {
    for (const TelltaleBands& b : {jib_bands(), main_bands()}) {
        CHECK(sailvis::lift_below(b) > b.luff_aoa);
        CHECK(sailvis::lift_below(b) < b.design_aoa);
        CHECK(sailvis::stall_above(b) > b.design_aoa);
        CHECK(sailvis::curl_above(b) > sailvis::stall_above(b));
    }
}

TEST_CASE("telltale: strip values interpolate between centres and hold at the ends") {
    const std::vector<double> strips{0.0, 3.0, 9.0};
    CHECK(sailvis::strip_value_at(strips, 0.0) == doctest::Approx(0.0));
    CHECK(sailvis::strip_value_at(strips, 1.0 / 6.0) == doctest::Approx(0.0));
    CHECK(sailvis::strip_value_at(strips, 0.5) == doctest::Approx(3.0));
    CHECK(sailvis::strip_value_at(strips, 0.25) == doctest::Approx(0.75));
    CHECK(sailvis::strip_value_at(strips, 5.0 / 6.0) == doctest::Approx(9.0));
    CHECK(sailvis::strip_value_at(strips, 1.0) == doctest::Approx(9.0));
}

TEST_CASE("telltale: ribbon frame is orthonormal with the requested sides") {
    const sailvis::RibbonFrame port = frame();
    const sailvis::RibbonFrame stbd =
        sailvis::make_ribbon_frame({0, 0, 1}, {-1, 0.2f, 0}, {0, 0, 1}, {0, 1, 0}, -1.0f);
    CHECK(port.normal.y == doctest::Approx(1.0f));
    CHECK(stbd.normal.y == doctest::Approx(-1.0f));
    for (const sailvis::RibbonFrame& f : {port, stbd}) {
        CHECK(sailvis::dot(f.chord, f.normal) == doctest::Approx(0.0f).epsilon(1e-5));
        CHECK(sailvis::dot(f.span, f.normal) == doctest::Approx(0.0f).epsilon(1e-5));
        CHECK(sailvis::dot(f.span, f.chord) == doctest::Approx(0.0f).epsilon(1e-5));
        CHECK(f.span.z > 0.0f);
    }
}

TEST_CASE("telltale: ribbons keep their length and stay finite in every state") {
    const sailvis::RibbonFrame f = frame();
    for (TelltaleState s : {TelltaleState::streaming, TelltaleState::lifting,
                            TelltaleState::stalling, TelltaleState::curling}) {
        sailvis::Ribbon r;
        sailvis::reset_ribbon(r, f, 0.12f);
        for (int k = 0; k < 600; ++k) {
            sailvis::step_ribbon(r, f, s, 0.12f, 0.4f * static_cast<float>(k), 1.0f / 60.0f);
        }
        float total = 0.0f;
        for (std::size_t i = 1; i < r.x.size(); ++i) {
            CHECK(std::isfinite(r.x[i].x + r.x[i].y + r.x[i].z));
            total += sailvis::length(r.x[i] - r.x[i - 1]);
        }
        CHECK(total == doctest::Approx(0.12f).epsilon(0.1));
        CHECK(sailvis::length(r.x[0] - f.root) == doctest::Approx(0.0f));
    }
}

TEST_CASE("telltale: states move the tip where they should") {
    const sailvis::RibbonFrame f = frame();
    const Vec3f streaming = run(TelltaleState::streaming, 120) - f.root;
    const Vec3f lifting = run(TelltaleState::lifting, 120) - f.root;
    const Vec3f stalling = run(TelltaleState::stalling, 120) - f.root;
    CHECK(sailvis::dot(streaming, f.chord) > 0.8f * 0.12f);
    CHECK(sailvis::dot(lifting, f.span) > 0.0f);
    CHECK(sailvis::dot(lifting, f.chord) < sailvis::dot(streaming, f.chord));
    CHECK(sailvis::dot(stalling, f.span) < 0.0f);
}

TEST_CASE("telltale: the same phases replay the same ribbon") {
    const Vec3f a = run(TelltaleState::lifting, 90, 1.0f);
    const Vec3f b = run(TelltaleState::lifting, 90, 1.0f);
    CHECK(a.x == b.x);
    CHECK(a.y == b.y);
    CHECK(a.z == b.z);
}
