#include "sailvis/sail_mesh.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sailvis {

namespace {

Vec3f to_f(const Eigen::Vector3d& p) {
    return {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

}  // namespace

float mesh_area(const ClothMesh& mesh) {
    double sum = 0.0;
    for (const auto& t : mesh.triangles) {
        const Vec3f a = mesh.positions[t[0]];
        sum += 0.5 * length(cross(mesh.positions[t[1]] - a, mesh.positions[t[2]] - a));
    }
    return static_cast<float>(sum);
}

SailMesh build_sail_mesh(const sail::SailSpec& spec, const SailMeshParams& params) {
    if (!(params.reef > 0.0 && params.reef <= 1.0)) {
        throw std::invalid_argument("build_sail_mesh: reef outside (0, 1]");
    }
    if (params.target_particles < 16) {
        throw std::invalid_argument("build_sail_mesh: target_particles below 16");
    }
    const Eigen::Vector3d tack = spec.tack;
    const Eigen::Vector3d head = tack + (spec.head - spec.tack) * params.reef;
    const Eigen::Vector3d clew = tack + (spec.clew - spec.tack) * params.reef;
    const Eigen::Vector3d luff = head - tack;
    const Eigen::Vector3d leech = head - clew;
    const Eigen::Vector3d normal = luff.cross(clew - tack);
    const double triangle = 0.5 * normal.norm();
    if (!(triangle > 1e-9) || !(spec.area > 0.0)) {
        throw std::invalid_argument("build_sail_mesh: degenerate sail");
    }

    // A parabolic segment of chord L and height h has area 2/3 L h.
    const double area = spec.area * params.reef * params.reef;
    const double bulge = 1.5 * (area - triangle) / leech.norm();
    Eigen::Vector3d outward = normal.cross(leech).normalized();
    if (outward.dot(tack - clew) > 0.0) {
        outward = -outward;
    }

    const double cell = std::sqrt(area / params.target_particles);
    const int rows = std::max(2, static_cast<int>(std::lround(luff.norm() / cell)));
    const int cols = std::max(
        2, static_cast<int>(std::lround(static_cast<double>(params.target_particles) / rows)));

    SailMesh out;
    auto& pos = out.cloth.positions;
    const std::uint32_t apex = static_cast<std::uint32_t>(rows * (cols + 1));
    const auto id = [&](int k, int i) {
        return k == rows ? apex : static_cast<std::uint32_t>(k * (cols + 1) + i);
    };
    pos.reserve(apex + 1);
    out.uv.reserve(apex + 1);
    for (int k = 0; k < rows; ++k) {
        const double t = static_cast<double>(k) / rows;
        const Eigen::Vector3d left = tack + luff * t;
        const Eigen::Vector3d right = clew + (head - clew) * t + outward * (bulge * 4.0 * t * (1.0 - t));
        for (int i = 0; i <= cols; ++i) {
            const double s = static_cast<double>(i) / cols;
            pos.push_back(to_f(left + (right - left) * s));
            out.uv.push_back({static_cast<float>(s), static_cast<float>(t)});
        }
    }
    pos.push_back(to_f(head));
    out.uv.push_back({0.0f, 1.0f});

    auto& tris = out.cloth.triangles;
    for (int k = 0; k + 1 < rows; ++k) {
        for (int i = 0; i < cols; ++i) {
            const auto a = id(k, i);
            const auto b = id(k, i + 1);
            const auto c = id(k + 1, i + 1);
            const auto d = id(k + 1, i);
            // Alternating diagonals avoid a grain direction in the drape.
            if ((i + k) % 2 == 0) {
                tris.push_back({a, b, c});
                tris.push_back({a, c, d});
            } else {
                tris.push_back({a, b, d});
                tris.push_back({b, c, d});
            }
        }
    }
    for (int i = 0; i < cols; ++i) {
        tris.push_back({id(rows - 1, i), id(rows - 1, i + 1), apex});
    }

    const Vec3f n0 = cross(pos[tris[0][1]] - pos[tris[0][0]], pos[tris[0][2]] - pos[tris[0][0]]);
    if (n0.y < 0.0f) {
        for (auto& t : tris) {
            std::swap(t[1], t[2]);
        }
    }

    for (int k = 0; k <= rows; ++k) {
        out.luff.push_back(id(k, 0));
    }
    for (int i = 0; i <= cols; ++i) {
        out.foot.push_back(id(0, i));
    }
    out.tack = id(0, 0);
    out.clew = id(0, cols);
    out.head = apex;
    return out;
}

std::vector<std::uint32_t> pin_set(const SailMesh& mesh, SailKind kind) {
    std::vector<std::uint32_t> pins = mesh.luff;
    if (kind == SailKind::main) {
        pins.insert(pins.end(), mesh.foot.begin() + 1, mesh.foot.end());
    } else {
        pins.push_back(mesh.clew);
    }
    return pins;
}

}  // namespace sailvis
