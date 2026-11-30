#pragma once

#include "sail/rigid_body.hpp"

namespace sail {

// Velocity of the water, world frame, m/s, at a world point and time t seconds.
class WaterCurrent {
public:
    virtual ~WaterCurrent() = default;
    virtual Vec3 velocity(const Vec3& world_point, double t) const = 0;
};

class StillWater final : public WaterCurrent {
public:
    Vec3 velocity(const Vec3&, double) const override { return Vec3::Zero(); }
};

}  // namespace sail
