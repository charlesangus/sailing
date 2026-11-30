#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include "sail/boat_data.hpp"
#include "sail/polar_table.hpp"

namespace {

using sail::PolarTable;

const std::filesystem::path kPolar =
    std::filesystem::path(SAIL_TEST_DATA_DIR) / "boats" / "j80" / "sim_polar.csv";

PolarTable small_table() {
    return PolarTable({6.0, 10.0}, {{40.0, 90.0, 180.0}, {45.0, 90.0, 170.0}},
                      {{4.0, 5.0, 3.0}, {6.0, 8.0, 5.0}});
}

}  // namespace

TEST_CASE("polar_table: every table point is reproduced exactly") {
    const PolarTable table = PolarTable::load(kPolar);
    REQUIRE(table.tws_kn().size() > 1);
    for (std::size_t row = 0; row < table.tws_kn().size(); ++row) {
        REQUIRE(table.twa_deg(row).size() > 1);
        for (std::size_t i = 0; i < table.twa_deg(row).size(); ++i) {
            CHECK(table.target_bsp_kn(table.tws_kn()[row], table.twa_deg(row)[i]) ==
                  doctest::Approx(table.bsp_kn(row)[i]).epsilon(1e-12));
        }
    }
}

TEST_CASE("polar_table: values between neighbouring points stay between them") {
    const PolarTable table = PolarTable::load(kPolar);
    for (std::size_t row = 0; row < table.tws_kn().size(); ++row) {
        const double tws = table.tws_kn()[row];
        for (std::size_t i = 1; i < table.twa_deg(row).size(); ++i) {
            const double a = table.twa_deg(row)[i - 1];
            const double b = table.twa_deg(row)[i];
            const double lo = std::min(table.bsp_kn(row)[i - 1], table.bsp_kn(row)[i]);
            const double hi = std::max(table.bsp_kn(row)[i - 1], table.bsp_kn(row)[i]);
            double previous = table.target_bsp_kn(tws, a);
            for (int k = 1; k <= 10; ++k) {
                const double v = table.target_bsp_kn(tws, a + (b - a) * k / 10.0);
                CHECK(v >= lo - 1e-12);
                CHECK(v <= hi + 1e-12);
                const bool rising = table.bsp_kn(row)[i] >= table.bsp_kn(row)[i - 1];
                CHECK((rising ? v >= previous - 1e-12 : v <= previous + 1e-12));
                previous = v;
            }
        }
    }
}

TEST_CASE("polar_table: interpolation is bilinear between rows") {
    const PolarTable table = small_table();
    CHECK(table.target_bsp_kn(8.0, 90.0) == doctest::Approx(6.5));
    CHECK(table.target_bsp_kn(6.0, 65.0) == doctest::Approx(4.5));
    CHECK(table.target_bsp_kn(8.0, 65.0) == doctest::Approx(0.5 * 4.5 + 0.5 * (6.0 + 2.0 * 20.0 / 45.0)));
}

TEST_CASE("polar_table: queries outside the table take the edge value") {
    const PolarTable table = small_table();
    CHECK(table.target_bsp_kn(2.0, 90.0) == doctest::Approx(5.0));
    CHECK(table.target_bsp_kn(30.0, 90.0) == doctest::Approx(8.0));
    CHECK(table.target_bsp_kn(6.0, 10.0) == doctest::Approx(4.0));
    CHECK(table.target_bsp_kn(6.0, 180.0) == doctest::Approx(3.0));
}

TEST_CASE("polar_table: the sign of the angle is ignored and it wraps") {
    const PolarTable table = small_table();
    CHECK(table.target_bsp_kn(8.0, -65.0) == doctest::Approx(table.target_bsp_kn(8.0, 65.0)));
    CHECK(table.target_bsp_kn(8.0, 295.0) == doctest::Approx(table.target_bsp_kn(8.0, 65.0)));
}

TEST_CASE("polar_table: malformed tables and files are rejected") {
    CHECK_THROWS_AS(PolarTable({6.0, 6.0}, {{40.0}, {40.0}}, {{1.0}, {1.0}}), std::invalid_argument);
    CHECK_THROWS_AS(PolarTable({6.0}, {{90.0, 40.0}}, {{1.0, 2.0}}), std::invalid_argument);
    CHECK_THROWS_AS(PolarTable({6.0}, {{}}, {{}}), std::invalid_argument);
    CHECK_THROWS_AS(PolarTable::load(kPolar.parent_path() / "no_such_polar.csv"), sail::BoatDataError);
}
