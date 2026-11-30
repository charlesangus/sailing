#pragma once

#include <filesystem>
#include <vector>

namespace sail {

// Target boat speed over (true wind speed, true wind angle), loaded from a calibration polar CSV
// with the columns tws_kn, twa_deg and bsp_kn (others are ignored). Rows need not share a TWA
// axis from one wind speed to the next, so the lookup interpolates each bracketing wind-speed row
// along its own angles and blends the two linearly in wind speed. The angle is folded to
// [0, 180], and queries outside the table take the nearest edge value.
class PolarTable {
public:
    // Throws BoatDataError on an unreadable file, a missing column or a malformed row.
    static PolarTable load(const std::filesystem::path& csv);

    // Throws std::invalid_argument unless the wind speeds are strictly increasing and every row
    // has at least one point with strictly increasing angles.
    PolarTable(std::vector<double> tws_kn, std::vector<std::vector<double>> twa_deg,
               std::vector<std::vector<double>> bsp_kn);

    // Knots. The sign of twa_deg is ignored.
    double target_bsp_kn(double tws_kn, double twa_deg) const;

    const std::vector<double>& tws_kn() const { return tws_; }
    const std::vector<double>& twa_deg(std::size_t row) const { return twa_.at(row); }
    const std::vector<double>& bsp_kn(std::size_t row) const { return bsp_.at(row); }

private:
    double along_row(std::size_t row, double twa_deg) const;

    std::vector<double> tws_;
    std::vector<std::vector<double>> twa_;
    std::vector<std::vector<double>> bsp_;
};

}  // namespace sail
