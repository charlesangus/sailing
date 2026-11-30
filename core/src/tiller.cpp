#include "sail/tiller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sail {

Tiller::Tiller(const TillerParams& params, double max_angle)
    : params_(params), max_angle_(max_angle) {
    const bool ok = params.length > 0.0 && params.stiffness > 0.0 && params.damping >= 0.0 &&
                    max_angle > 0.0 && std::isfinite(params.length) &&
                    std::isfinite(params.stiffness) && std::isfinite(params.damping) &&
                    std::isfinite(max_angle);
    if (!ok) throw std::invalid_argument("Tiller: invalid length, stiffness, damping or stop");
}

void Tiller::set_command(double angle) {
    if (std::isfinite(angle)) command_ = std::clamp(angle, -max_angle_, max_angle_);
}

void Tiller::step(double dt, double hinge_moment_Nm) {
    if (!(dt > 0.0) || !std::isfinite(dt) || !std::isfinite(hinge_moment_Nm)) return;
    load_ = hinge_moment_Nm / params_.length;
    const double target =
        command_ + hinge_moment_Nm / (params_.stiffness * params_.length * params_.length);
    const double tau = params_.damping / params_.stiffness;
    const double blend = tau > 0.0 ? 1.0 - std::exp(-dt / tau) : 1.0;
    angle_ = std::clamp(angle_ + (target - angle_) * blend, -max_angle_, max_angle_);
}

void Tiller::reset(double angle) {
    angle_ = std::isfinite(angle) ? std::clamp(angle, -max_angle_, max_angle_) : 0.0;
    command_ = angle_;
    load_ = 0.0;
}

}  // namespace sail
