#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "sailvis/cloth.hpp"

namespace sailvis {

enum class TelltaleState : std::uint8_t {
    streaming,
    // The windward telltale rises and twirls: the sail is under-trimmed or luffing.
    lifting,
    // The leeward telltale droops or wanders: the flow has separated, the sail is over-trimmed.
    stalling,
    // A main leech telltale pulled around the leech by deeply stalled flow.
    curling,
};

enum class TelltaleRole : std::uint8_t {
    jib_luff,
    main_leech,
};

// The angle-of-attack parameters of the sail's coefficient set, rad.
struct TelltaleBands {
    double luff_aoa = 0.0;
    double design_aoa = 0.0;
    double stall_width = 0.0;
};

// Band edges on |aoa|, rad. The windward telltale lifts below lift_below, which sits halfway
// between the luff angle and the design angle; the leeward one stalls above stall_above, half a
// stall width past the design angle; a leech telltale curls above curl_above, a full stall width
// past it.
double lift_below(const TelltaleBands& bands);
double stall_above(const TelltaleBands& bands);
double curl_above(const TelltaleBands& bands);

// `windward` is whether the telltale is on the face the wind meets. Jib luff telltales lift on the
// windward side and stall on the leeward side. Main leech telltales lift on the windward side and
// curl on the leeward side; their stalling band is the curl.
TelltaleState telltale_state(TelltaleRole role, bool windward, double aoa,
                             const TelltaleBands& bands);

// `strips` holds one value per spanwise strip, strip k centred at span fraction (k + 0.5) / n from
// the foot; the ends hold outside the first and last centres. v is the span fraction, 0 to 1.
double strip_value_at(std::span<const double> strips, double v);

inline constexpr int kRibbonSegments = 4;

// Orthonormal frame at a telltale's root. chord points aft along the local flow, normal away from
// the sail on the telltale's side, span toward the head.
struct RibbonFrame {
    Vec3f root;
    Vec3f chord;
    Vec3f normal;
    Vec3f span;
};

// `side` is +1 for the port face, whose normal the cloth's triangle normal points out of, and -1
// for starboard. The raw directions need not be unit or orthogonal; chord and span are made
// orthogonal to the normal and span takes the sign of span_hint.
RibbonFrame make_ribbon_frame(Vec3f root, Vec3f chord_hint, Vec3f span_hint, Vec3f surface_normal,
                              float side);

struct Ribbon {
    std::array<Vec3f, kRibbonSegments + 1> x{};
    std::array<Vec3f, kRibbonSegments + 1> prev{};
};

// Lays the ribbon out streaming from the root, at rest.
void reset_ribbon(Ribbon& ribbon, const RibbonFrame& frame, float length);

// One verlet step of dt seconds. `phase` (rad) is the caller's clock: the same phase replays the
// same motion, and nothing here reads wall time. Segment lengths are held at length / segments.
void step_ribbon(Ribbon& ribbon, const RibbonFrame& frame, TelltaleState state, float length,
                 float phase, float dt);

}  // namespace sailvis
