#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

namespace sailgd::rig_bend {

// The rig's visual answer to the backstay, shared by the drawn spars and the sail cloth's pins and
// mast collider so the cloth stays on the mast and stay that are drawn. The sim has no rig
// stiffness, so the amplitudes are chosen for the eye.
inline constexpr double kMaxMastBend = 0.12;
inline constexpr double kMaxForestaySag = 0.1;

// m, forward at mid height of the mast.
inline double mast_bend(double backstay) { return kMaxMastBend * std::clamp(backstay, 0.0, 1.0); }

// m, aft at mid length of the forestay: a slack backstay lets the stay fall off.
inline double forestay_sag(double backstay) {
    return kMaxForestaySag * (1.0 - std::clamp(backstay, 0.0, 1.0));
}

// The fraction of the mid-span displacement at `s` along a span pinned at both ends.
inline double bow(double s) { return std::sin(std::numbers::pi * std::clamp(s, 0.0, 1.0)); }

}  // namespace sailgd::rig_bend
