#include "sail/polar_table.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>

#include "sail/boat_data.hpp"

namespace sail {

namespace {

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) fields.push_back(field);
    return fields;
}

double parse_number(const std::filesystem::path& file, const std::string& where,
                    const std::string& text) {
    std::size_t used = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used == 0 || used != text.size() || !std::isfinite(value)) {
        throw BoatDataError(file, where + "'" + text + "' is not a number");
    }
    return value;
}

std::size_t column_of(const std::filesystem::path& file, const std::vector<std::string>& header,
                      const std::string& name) {
    const auto it = std::find(header.begin(), header.end(), name);
    if (it == header.end()) throw BoatDataError(file, "missing column '" + name + "'");
    return static_cast<std::size_t>(it - header.begin());
}

double fold_angle(double twa_deg) {
    const double wrapped = std::fmod(std::fabs(twa_deg), 360.0);
    return wrapped > 180.0 ? 360.0 - wrapped : wrapped;
}

}  // namespace

PolarTable::PolarTable(std::vector<double> tws_kn, std::vector<std::vector<double>> twa_deg,
                       std::vector<std::vector<double>> bsp_kn)
    : tws_(std::move(tws_kn)), twa_(std::move(twa_deg)), bsp_(std::move(bsp_kn)) {
    if (tws_.empty() || twa_.size() != tws_.size() || bsp_.size() != tws_.size()) {
        throw std::invalid_argument("PolarTable needs one angle row and one speed row per wind speed");
    }
    for (std::size_t i = 0; i < tws_.size(); ++i) {
        if (i > 0 && tws_[i] <= tws_[i - 1]) {
            throw std::invalid_argument("PolarTable wind speeds must be strictly increasing");
        }
        if (twa_[i].empty() || twa_[i].size() != bsp_[i].size()) {
            throw std::invalid_argument("PolarTable rows need matching, non-empty angle and speed lists");
        }
        for (std::size_t j = 1; j < twa_[i].size(); ++j) {
            if (twa_[i][j] <= twa_[i][j - 1]) {
                throw std::invalid_argument("PolarTable angles must be strictly increasing");
            }
        }
    }
}

PolarTable PolarTable::load(const std::filesystem::path& csv) {
    std::ifstream in(csv);
    if (!in) throw BoatDataError(csv, "cannot open file");

    std::string text;
    if (!std::getline(in, text)) throw BoatDataError(csv, "empty file");
    const std::vector<std::string> header = split_csv(text);
    const std::size_t tws_col = column_of(csv, header, "tws_kn");
    const std::size_t twa_col = column_of(csv, header, "twa_deg");
    const std::size_t bsp_col = column_of(csv, header, "bsp_kn");
    const std::size_t needed = std::max({tws_col, twa_col, bsp_col}) + 1;

    std::map<double, std::map<double, double>> rows;
    std::size_t line = 1;
    while (std::getline(in, text)) {
        ++line;
        if (text.find_first_not_of(" \t\r") == std::string::npos) continue;
        const std::string where = "line " + std::to_string(line) + ": ";
        const std::vector<std::string> fields = split_csv(text);
        if (fields.size() < needed) throw BoatDataError(csv, where + "too few fields");
        const double tws = parse_number(csv, where, fields[tws_col]);
        const double twa = parse_number(csv, where, fields[twa_col]);
        const double bsp = parse_number(csv, where, fields[bsp_col]);
        if (twa < 0.0 || twa > 180.0) throw BoatDataError(csv, where + "twa_deg outside [0, 180]");
        if (!rows[tws].emplace(twa, bsp).second) {
            throw BoatDataError(csv, where + "duplicate (tws_kn, twa_deg) point");
        }
    }
    if (rows.empty()) throw BoatDataError(csv, "no data rows");

    std::vector<double> tws;
    std::vector<std::vector<double>> twa;
    std::vector<std::vector<double>> bsp;
    for (const auto& [wind, points] : rows) {
        tws.push_back(wind);
        twa.emplace_back();
        bsp.emplace_back();
        for (const auto& [angle, speed] : points) {
            twa.back().push_back(angle);
            bsp.back().push_back(speed);
        }
    }
    return PolarTable(std::move(tws), std::move(twa), std::move(bsp));
}

double PolarTable::along_row(std::size_t row, double twa_deg) const {
    const std::vector<double>& angles = twa_[row];
    const std::vector<double>& speeds = bsp_[row];
    if (twa_deg <= angles.front()) return speeds.front();
    if (twa_deg >= angles.back()) return speeds.back();
    const std::size_t hi = static_cast<std::size_t>(
        std::upper_bound(angles.begin(), angles.end(), twa_deg) - angles.begin());
    const double f = (twa_deg - angles[hi - 1]) / (angles[hi] - angles[hi - 1]);
    return speeds[hi - 1] + f * (speeds[hi] - speeds[hi - 1]);
}

double PolarTable::target_bsp_kn(double tws_kn, double twa_deg) const {
    if (!std::isfinite(tws_kn) || !std::isfinite(twa_deg)) return std::nan("");
    const double twa = fold_angle(twa_deg);
    if (tws_kn <= tws_.front()) return along_row(0, twa);
    if (tws_kn >= tws_.back()) return along_row(tws_.size() - 1, twa);
    const std::size_t hi = static_cast<std::size_t>(
        std::upper_bound(tws_.begin(), tws_.end(), tws_kn) - tws_.begin());
    const double f = (tws_kn - tws_[hi - 1]) / (tws_[hi] - tws_[hi - 1]);
    const double low = along_row(hi - 1, twa);
    return low + f * (along_row(hi, twa) - low);
}

}  // namespace sail
