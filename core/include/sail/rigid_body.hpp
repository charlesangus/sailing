#pragma once

#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

// Frames and units used throughout sailcore:
//   world: right-handed, x east, y north, z up.
//   body:  x forward, y to port, z up, origin at the centre of gravity.
// All quantities are SI (m, kg, s, rad, N, N*m).

namespace sail {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Quat = Eigen::Quaterniond;

// Kinematic state of one rigid body.
struct State {
    // CG position, world frame.
    Vec3 position = Vec3::Zero();
    // Rotates body-frame vectors into the world frame.
    Quat orientation = Quat::Identity();
    // CG velocity, body frame.
    Vec3 linear_velocity = Vec3::Zero();
    // Angular velocity, body frame.
    Vec3 angular_velocity = Vec3::Zero();

    // Body-to-world rotation matrix.
    Mat3 rotation() const { return orientation.toRotationMatrix(); }
    // CG velocity in the world frame.
    Vec3 world_linear_velocity() const { return orientation * linear_velocity; }
};

// rad, positive starboard down: the Euler roll atan2(R21, R22) of a body-to-world rotation, the
// heel that heel_trim_orientation (equilibrium.hpp) was given, whatever the trim.
inline double heel_angle(const Mat3& rotation) { return std::atan2(rotation(2, 1), rotation(2, 2)); }

// Force and moment acting on the body, both in the body frame, moment taken about the CG.
struct Wrench {
    Vec3 force = Vec3::Zero();
    Vec3 moment = Vec3::Zero();

    void clear() {
        force.setZero();
        moment.setZero();
    }
    Wrench& operator+=(const Wrench& other) {
        force += other.force;
        moment += other.moment;
        return *this;
    }
};

// Inertial properties. Generalised coordinates are ordered (surge, sway, heave, roll, pitch, yaw)
// in the body frame.
//
// With `heel_scale` empty the added mass is `added_mass`, fixed in the body frame. Otherwise it is
// fixed in the heel frame, the body frame rotated back about body x by heel_angle so that its y
// axis is horizontal, where it is S added_mass S with S = diag(sqrt(scale)) and `scale` the
// table interpolated at |heel|. That keeps a heeled hull's large heave term vertical instead of
// tilting it into the horizontal.
struct BodyProperties {
    // kg
    double mass = 1.0;
    // kg*m^2, body frame, about the CG.
    Mat3 inertia = Mat3::Identity();
    // Hydrodynamic added mass, same ordering and frame, upright.
    Mat6 added_mass = Mat6::Zero();
    // Multipliers on added_mass's diagonal at heel i * pi / (n - 1), i in [0, n); n is 0 or at
    // least 2. Interpolated by Catmull-Rom, mirrored about 0 and pi.
    std::vector<Vec6> heel_scale;
    // Fraction of the ideal-fluid added-mass Munk pitch moment, and of the Coriolis forces that
    // pair with it, that the integrator leaves out, 0 to 1. The pitch axis is the heel frame's y
    // axis (body y without a heel table). The yaw counterpart is HullForceModule's.
    double pitch_munk_correction = 0.0;

    // Rigid-body 6x6 mass matrix. No linear/angular coupling because the origin is the CG.
    Mat6 rigid_mass() const;
    // Effective mass M_rb + M_A upright.
    Mat6 generalised_mass() const;
    // Effective mass M_rb + M_A in the body frame at body-to-world `rotation`, used by the
    // integrator.
    Mat6 generalised_mass(const Mat3& rotation) const;
};

// The water the body moves through, world frame: its velocity at the body, m/s, and the rate of
// change of that velocity along the body's path, m/s^2. Irrotational, so it has no angular part.
struct WaterFlow {
    Vec3 velocity = Vec3::Zero();
    Vec3 acceleration = Vec3::Zero();
};

// Advances `state` by one step of length `dt` under `wrench`, which is held over the step, in the
// water `flow`, held over the step at its starting value and rate.
//
// The equations are Fossen's (Handbook of Marine Craft Hydrodynamics and Motion Control, 2011,
// ch. 10) for a body in a current nu_c = (R^T V, 0):
//   M_rb nu' + C_rb(nu) nu + M_A nu_r' + C_A(nu_r) nu_r = (F, Q) + H(nu_r),  nu_r = nu - nu_c,
// with ' the body-frame time derivative. M_rb is diagonal at the CG, so C_rb(nu) nu =
// (m omega x v, omega x I omega), and the equations are exactly
//   M nu_r' + C(nu_r) nu_r = (F - m R^T a, Q) + H(nu_r),  a = dV/dt,
// with the full generalised mass M = M_rb + M_A at the step's starting pose: Galilean invariant
// in a uniform constant current. The rigid-body Froude-Krylov force m a of an accelerating current
// is not added: it is in the pressure the hydrostatics integrate over the moving surface.
//
// nu_r = (v, omega) solves them in momentum form, p = M * nu_r = (p_lin, p_ang), at the step
// midpoint:
//   M (nu_r' - nu_r) / dt = (F - m R^T a, Q) - C(nu_mid) nu_mid + H(nu_r'),
//   C(nu) nu = (omega x p_lin, omega x p_ang + v x p_lin) - P(nu),
// by Newton iteration, with H = heel_force below and P the pitch Munk correction: the fraction
// body.pitch_munk_correction of the added-mass part of v x p_lin about the pitch axis e, with
// the force (omega . e) e x p_lin that pairs with it, so that C still does no work. Position and
// orientation then advance with nu_r' plus the current at the step's end, V + a dt, and the
// quaternion is renormalised. When M changes with the heel the momentum M nu_r', not the
// velocity, carries over to the new pose, scaled by 1 + O(dt^2) so that the kinetic energy changes
// by exactly the work of the wrench and H does none. With no wrench and no current, the kinetic
// energy nu . M nu / 2 is then conserved to round-off; with constant M (no heel table) and no
// pitch Munk correction so are |p_lin| and, without added mass, |p_ang|, for any spin axis. Heel
// is undefined at 90 deg pitch, where a heel-dependent M jumps.
//
// The added-mass Coriolis, Munk and heel terms are applied here: force modules must not add them.
void integrate_step(const BodyProperties& body, const Wrench& wrench, double dt, State& state,
                    const WaterFlow& flow = {});

// C(nu) nu above, without the pitch Munk correction, for the generalised mass `m`.
Vec6 gyroscopic(const Mat6& m, const Vec6& nu);

// C(nu) nu above, with the pitch Munk correction, for `body` at body-to-world `rotation` and the
// water-relative velocity `nu`.
Vec6 gyroscopic(const BodyProperties& body, const Mat3& rotation, const Vec6& nu);

// (0, 0, 0, nu . dM/dheel nu / 2 * dheel/dtheta): the generalised force from the added mass's
// dependence on heel, where dtheta is a small body-frame rotation and nu is water-relative. Zero
// without a heel table.
Vec6 heel_force(const BodyProperties& body, const Mat3& rotation, const Vec6& nu);

// M nu' - (F, Q) for the absolute velocity `nu` in `flow` at `rotation`: the generalised force the
// integrator adds to the wrench, as M times the rate of the absolute velocity.
Vec6 inertial_force(const BodyProperties& body, const Mat3& rotation, const Vec6& nu,
                    const WaterFlow& flow = {});

}  // namespace sail
