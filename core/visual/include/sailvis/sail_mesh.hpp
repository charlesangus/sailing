#pragma once

#include <cstdint>
#include <vector>

#include "sail/sails.hpp"
#include "sailvis/cloth.hpp"

namespace sailvis {

struct SailUV {
    // 0 at the luff, 1 at the leech.
    float u = 0.0f;
    // 0 at the foot, 1 at the head. Lines of constant v are the draft stripes.
    float v = 0.0f;
};

struct SailMeshParams {
    // The particle count lands within a few percent of this.
    int target_particles = 2500;
    // In (0, 1]. Shrinks the sail about its tack as SailTrim::reef does: edge lengths by reef,
    // area by reef^2.
    double reef = 1.0;
};

enum class SailKind {
    // Luff to the mast, foot to the boom, clew to the sheet point.
    main,
    // Luff to the forestay (tack included), clew to the jib sheet; the foot is free.
    headsail,
};

// A sail as a rest-state cloth mesh in the hull frame, lying in the sail's own plane exactly as
// sails.json places it. Triangle normals point to port (+y), the pressure sign cloth.hpp uses.
// The mesh is a grid of rows from the foot (row 0) to the head, which is a single particle.
struct SailMesh {
    ClothMesh cloth;
    // One per particle.
    std::vector<SailUV> uv;
    // Particle indices along the luff, tack to head, and along the foot, tack to clew.
    std::vector<std::uint32_t> luff;
    std::vector<std::uint32_t> foot;
    std::uint32_t tack = 0;
    std::uint32_t head = 0;
    std::uint32_t clew = 0;
};

// The leech is a parabolic arc whose bulge makes the mesh area equal spec.area * reef^2, so the
// roach follows from the sail's published area. Throws std::invalid_argument on a reef outside
// (0, 1], a target below 16 particles or a degenerate sail triangle.
SailMesh build_sail_mesh(const sail::SailSpec& spec, const SailMeshParams& params = {});

// The particles to hand to Cloth's constructor, without duplicates. Targets for set_pins() follow
// this order: for a main the luff tack to head, then the foot after the tack ending at the clew;
// for a headsail the luff tack to head, then the clew.
std::vector<std::uint32_t> pin_set(const SailMesh& mesh, SailKind kind);

float mesh_area(const ClothMesh& mesh);

}  // namespace sailvis
