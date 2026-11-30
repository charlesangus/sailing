#pragma once

namespace sail {

struct TillerParams {
    // m, from the stock axis to the hand.
    double length = 1.2;
    // N/m at the hand. The default is stiff enough to read as a rigid link.
    double stiffness = 1.0e7;
    // N*s/m at the hand; 0 makes the tiller follow its target without lag.
    double damping = 0.0;
};

// The helmsman's arm as a spring-damper between the commanded tiller position and the tiller,
// loaded by the rudder's hinge moment through the tiller length. Angles are rad, right-handed
// about the rudder stock axis, and a hinge moment that tends to increase the angle pushes the
// tiller that way.
//
// With negligible tiller inertia, c * L^2 * d(theta)/dt = k * L^2 * (command - theta) + M. A
// steady moment M therefore settles the tiller M / (k * L^2) off the command, and the hand carries
// M / L. The step relaxes exactly toward that target, so it is stable at any dt.
class Tiller {
public:
    // Throws std::invalid_argument unless length and stiffness are positive and damping is not
    // negative, all finite; and unless max_angle is positive and finite.
    Tiller(const TillerParams& params, double max_angle);

    // The tiller's actual angle is held within +-max_angle, the rudder stop.
    void set_command(double angle);
    // Non-positive or non-finite dt, or a non-finite moment, does nothing.
    void step(double dt, double hinge_moment_Nm);
    // Puts the tiller and its command at `angle` with no load.
    void reset(double angle);

    double angle() const { return angle_; }
    double command() const { return command_; }
    // N at the hand, signed like the hinge moment: the force the hand holds against.
    double load_N() const { return load_; }
    const TillerParams& params() const { return params_; }

private:
    TillerParams params_;
    double max_angle_;
    double angle_ = 0.0;
    double command_ = 0.0;
    double load_ = 0.0;
};

}  // namespace sail
