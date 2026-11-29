#pragma once

#include <cstddef>
#include <filesystem>
#include <limits>
#include <memory>

#include "sail/gravity.hpp"
#include "sail/hull_forces.hpp"
#include "sail/hydrostatics.hpp"
#include "sail/rigid_body.hpp"
#include "sail/simulation.hpp"

namespace sail {

struct WaveLoadParams {
    // kg/m^3
    double density = 1025.0;
    // Pressure drag D(w) = linear * w + quadratic * |w| * w per unit area, w the normal speed;
    // N*s/m^3 and N*s^2/m^4.
    double linear = 0.0;
    double quadratic = 0.0;
    // Slam pressure 0.5 * density * slam_coefficient * (w^2 - slam_threshold_speed^2), Pa, on
    // the wetted area within slam_band_depth (m) of the surface, at most slam_max_pressure (Pa)
    // per triangle and slam_max_force (N) in total.
    double slam_coefficient = 0.0;
    double slam_threshold_speed = 1.0;
    double slam_band_depth = 0.1;
    double slam_max_pressure = 0.0;
    double slam_max_force = 0.0;
    // The first triangle_count triangles of the hydrostatics mesh are the surface these loads
    // act on.
    std::size_t triangle_count = std::numeric_limits<std::size_t>::max();
    // Mesh-frame point where the water current is already applied to the hull as a whole (the
    // CLR); its horizontal part there is taken off the water velocity everywhere.
    Vec3 current_reference_point = Vec3::Zero();
};

// Reads wave_loads.json, and the water density from hull_resistance.json `water.density`, from a
// boat dossier directory, with the total slam cap the file's weight ratio times mass * gravity.
// triangle_count and current_reference_point keep their defaults. Throws BoatDataError on a
// missing or malformed file or field, or a negative or non-positive value.
WaveLoadParams load_wave_load_params(const std::filesystem::path& boat_dir, double mass,
                                     double gravity = kGravity);

struct WaveLoadResult {
    // Body frame, about the hydrostatics reference point.
    Wrench pressure_drag;
    // After the total cap.
    Wrench slam;
    // N, magnitude of the slam force before the total cap.
    double slam_force_uncapped = 0.0;
    std::size_t slamming_triangles = 0;
    Wrench wrench;
};

// Pressure drag and slamming from the unsteady, wave-relative flow over the wetted hull.
//
// Built on a HydrostaticsModule, whose per-vertex offsets, depths and water velocities it reuses
// instead of querying the surface again; register it after that module so both see the same
// state, otherwise it re-evaluates the hydrostatics module first. Allocates nothing per step.
//
// The hull velocity at a point is the CG's world-vertical velocity plus the horizontal part of the
// world angular velocity crossed with the arm: horizontal translation and yaw, which the
// calibrated hull resistance, side force and sway and yaw damping already cover, are left out.
// The water velocity is the surface's velocity at the point less the horizontal part of the
// current at current_reference_point, which the hull force module already applies.
//
// On each wetted (sub)triangle, area A and outward normal n, with w = n.(v_hull - u_water) and
// w0 = n.v_hull, the pressure drag is -A [D(w) - D(w0)] n: the still-water part D(w0) is what the
// lumped DampingModule already applies to the hull's own motion, so it is subtracted, which makes
// the drag exactly zero when the water does not move. With a FlatWater surface it is not computed.
//
// Slamming acts where the surface enters the water faster than the threshold, w > threshold,
// over the part of each triangle less than slam_band_depth deep, that is, the area that has just
// been wetted.
class WaveLoadModule final : public ForceModule {
public:
    // `hydrostatics` must outlive this module; velocity sampling is turned on in it. A null
    // `current` means none is applied to the hull as a whole.
    WaveLoadModule(HydrostaticsModule& hydrostatics, WaveLoadParams params,
                   std::shared_ptr<const WaterCurrent> current = nullptr);

    void accumulate(const State& state, double t, Wrench& wrench) override;

    void set_current(std::shared_ptr<const WaterCurrent> current) { current_ = std::move(current); }

    const WaveLoadParams& params() const { return params_; }
    const WaveLoadResult& last_result() const { return last_; }

private:
    HydrostaticsModule& hydrostatics_;
    WaveLoadParams params_;
    std::shared_ptr<const WaterCurrent> current_;
    WaveLoadResult last_;
};

}  // namespace sail
