#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <set>

#include "sail/sails.hpp"
#include "sailvis/cloth.hpp"
#include "sailvis/sail_mesh.hpp"

namespace {

using sailvis::build_sail_mesh;
using sailvis::Cloth;
using sailvis::mesh_area;
using sailvis::pin_set;
using sailvis::SailKind;
using sailvis::SailMesh;
using sailvis::SailMeshParams;
using sailvis::Vec3f;

const std::filesystem::path kDataDir(SAIL_TEST_DATA_DIR);

const sail::SailSpec& spec(const char* name) {
    static const sail::SailSetParams params = sail::load_sail_set_params(
        kDataDir / "boats" / "j80", kDataDir / "sails", sail::Vec3::Zero());
    for (const auto& s : params.sails) {
        if (s.name == name) {
            return s;
        }
    }
    throw std::runtime_error("no such sail");
}

Vec3f to_f(const Eigen::Vector3d& p) {
    return {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

float distance_to_segment(Vec3f p, Vec3f a, Vec3f b) {
    const Vec3f ab = b - a;
    const float t = std::clamp(sailvis::dot(p - a, ab) / sailvis::dot(ab, ab), 0.0f, 1.0f);
    return sailvis::length(p - (a + ab * t));
}

}  // namespace

TEST_CASE("sail_mesh: area matches the published area") {
    for (const char* name : {"main", "jib"}) {
        const auto& s = spec(name);
        const SailMesh m = build_sail_mesh(s);
        CHECK(mesh_area(m.cloth) == doctest::Approx(s.area).epsilon(0.02));
        CHECK(m.cloth.positions.size() > 2000);
        CHECK(m.cloth.positions.size() < 3000);
        CHECK(m.uv.size() == m.cloth.positions.size());
    }
}

TEST_CASE("sail_mesh: reefed main has reef^2 of the area and is a valid mesh") {
    const auto& s = spec("main");
    SailMeshParams p;
    p.reef = 0.7;
    const SailMesh m = build_sail_mesh(s, p);
    CHECK(mesh_area(m.cloth) == doctest::Approx(s.area * 0.49).epsilon(0.02));
    for (const auto& t : m.cloth.triangles) {
        for (auto v : t) {
            CHECK(v < m.cloth.positions.size());
        }
    }
    CHECK_THROWS_AS(build_sail_mesh(s, SailMeshParams{2500, 0.0}), std::invalid_argument);
    CHECK_THROWS_AS(build_sail_mesh(s, SailMeshParams{2500, 1.5}), std::invalid_argument);
}

TEST_CASE("sail_mesh: pins lie on the luff and foot edges") {
    const auto& s = spec("main");
    for (double reef : {1.0, 0.7}) {
        SailMeshParams p;
        p.reef = reef;
        const SailMesh m = build_sail_mesh(s, p);
        const Eigen::Vector3d tack = s.tack;
        const Vec3f t = to_f(tack);
        const Vec3f h = to_f(tack + (s.head - s.tack) * reef);
        const Vec3f c = to_f(tack + (s.clew - s.tack) * reef);
        const auto pins = pin_set(m, SailKind::main);
        for (auto i : m.luff) {
            CHECK(distance_to_segment(m.cloth.positions[i], t, h) < 1e-4f);
        }
        for (auto i : m.foot) {
            CHECK(distance_to_segment(m.cloth.positions[i], t, c) < 1e-4f);
        }
        CHECK(sailvis::length(m.cloth.positions[m.tack] - t) < 1e-4f);
        CHECK(sailvis::length(m.cloth.positions[m.head] - h) < 1e-4f);
        CHECK(sailvis::length(m.cloth.positions[m.clew] - c) < 1e-4f);
        CHECK(std::set<std::uint32_t>(pins.begin(), pins.end()).size() == pins.size());
        CHECK(pins.size() == m.luff.size() + m.foot.size() - 1);
    }
}

TEST_CASE("sail_mesh: headsail pins are the luff and the clew") {
    const auto& s = spec("jib");
    const SailMesh m = build_sail_mesh(s);
    const auto pins = pin_set(m, SailKind::headsail);
    CHECK(pins.size() == m.luff.size() + 1);
    CHECK(pins.front() == m.tack);
    CHECK(pins.back() == m.clew);
    CHECK(sailvis::length(m.cloth.positions[m.tack] - to_f(s.tack)) < 1e-4f);
    CHECK(sailvis::length(m.cloth.positions[m.clew] - to_f(s.clew)) < 1e-4f);
}

TEST_CASE("sail_mesh: normals point to port and the mesh feeds Cloth") {
    const auto& s = spec("main");
    const SailMesh m = build_sail_mesh(s);
    for (const auto& t : m.cloth.triangles) {
        const Vec3f a = m.cloth.positions[t[0]];
        const Vec3f n = sailvis::cross(m.cloth.positions[t[1]] - a, m.cloth.positions[t[2]] - a);
        CHECK(n.y > 0.0f);
    }
    const auto pins = pin_set(m, SailKind::main);
    Cloth cloth(m.cloth, pins);
    CHECK(cloth.pinned().size() == pins.size());
    cloth.step(1.0f / 60.0f);
    for (const auto& p : cloth.positions()) {
        CHECK(std::isfinite(p.x + p.y + p.z));
    }
}
