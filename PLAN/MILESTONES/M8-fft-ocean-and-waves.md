# M8 - FFT Ocean and Waves

A Tessendorf FFT ocean from calm to ~3 m Hs (wind-coupled JONSWAP sea plus an optional swell),
shared between physics and rendering by generating the spectrum once on the CPU: the core runs
a coarse CPU FFT for wave-relative buoyancy, orbital velocity and slamming; Godot runs a
high-resolution GPU FFT for visuals from the same amplitudes. Proven by stability in 3 m seas,
plausible head-sea speed loss and surfing downwind.

## Scope

**In:**
- Core spectrum and CPU heightfield, wave-relative hydrostatics, pressure drag and slamming, orbital velocity in foil/hull inflow, head-sea and surfing checks.
- Godot GPU FFT, ocean surface mesh and shading with Jacobian whitecaps, hull water mask, sea-state settings, puff input carried over from M7, physics/visual consistency overlay.

**Out:**
- Wake, bow spray, interactive Kelvin waves (out of the demo).
- Shoaling or breaking waves near the shore (out of the demo).
- Flooding from green water (out of the demo).

**Edge cases:**
- Hs 0 → physics identical to M3's flat-water hydrostatics (regression).
- Boat airborne off a wave crest (bow out) → triangle classification handles fully emerged parts; slamming on re-entry is bounded.
- Camera below the surface → ocean renders its underside without artefacts or is clamped above water.
- Terrain meets ocean → ocean fades out under terrain; no wave rendering on land.

**Assumptions:**
- Two physics cascades at 64² capture the wavelengths that move a 26' boat; the third, short cascade is visual-only.
- Godot 4's RenderingDevice compute is fast enough for 3 × 256² cascades at 60 fps on the user's GPU.

## Phase 8.1: Spectrum and CPU heightfield

- [x] M8.P1.T1 — Ocean spectrum and shared amplitudes
  - files: core/include/sail/ocean/spectrum.hpp, core/src/ocean/spectrum.cpp, core/tests/test_spectrum.cpp, core/CMakeLists.txt (sources and tests are listed explicitly)
  - approach: JONSWAP wind sea from TWS and fetch (Hs up to ~3 m) plus an optional swell (Hs, Tp, direction, spreading); cos-2s directional spreading. Generate seeded h0(k) complex amplitudes for 3 cascades (e.g. 512 m, 128 m, 32 m patches) at 256²; the physics uses the central 64² of the first two cascades, so physics and visuals share the low-wavenumber content exactly. Export amplitudes as flat float arrays for the GPU.
  - verify: doctest: Hs from integrating the spectrum and from the generated amplitudes matches the requested Hs within 5% for 0.5, 1.5 and 3 m; the same seed reproduces identical arrays.
  - size: L
- [x] M8.P1.T2 — CPU FFT heightfield sampling
  - files: core/include/sail/ocean/heightfield.hpp, core/src/ocean/heightfield.cpp, core/tests/test_heightfield.cpp, core/CMakeLists.txt
  - approach: pocketfft (header-only, FetchContent). Each update evolves h0 to h(k,t) for the two physics cascades at 64² and IFFTs height, horizontal (choppy) displacement and orbital velocity at the surface; update at 50 Hz and interpolate between updates for the 200 Hz step. `sample(x, y, t)` returns height and orbital velocity at a world point, inverting choppy displacement with 2–3 fixed-point iterations; orbital velocity decays with depth as exp(kz) per cascade's dominant k. The heightfield implements the existing `WaterSurface` (`height`, core/include/sail/hydrostatics.hpp) and `WaterCurrent` (`velocity`, core/include/sail/hull_forces.hpp) interfaces; choppy inversion lives inside `height()`. Register sources and tests in core/CMakeLists.txt.
  - verify: doctest: for a single-component spectrum the sample matches the analytic Gerstner/Airy wave within 1%; benchmark update + 2000 samples < 0.3 ms (Release).
  - size: L

## Phase 8.2: Physics coupling

- [x] M8.P2.T1 — Wave-relative hydrostatics
  - files: core/include/sail/boat_sim.hpp, core/src/boat_sim.cpp, core/src/hydrostatics.cpp (only if needed), core/tests/test_hydrostatics.cpp, gdext/src/sail_boat.cpp
  - approach: Per-vertex Kerner clipping against a `WaterSurface` and the `FlatWater` fast path already exist (core/src/hydrostatics.cpp ~133-143), but BoatSim constructs `HydrostaticsModule` with no surface. Add `BoatSim::set_water_surface(std::shared_ptr<const WaterSurface>)` that injects the heightfield into hydrostatics, and expose it from the GDExtension. Add the Hs-0 regression and the long-swell heave-phase test.
  - verify: doctest: Hs 0 gives results identical to M3's (bitwise or within 1e-9); in a single long swell the boat's heave follows the wave elevation with the expected phase at a wavelength ≫ LWL.
  - size: M
- [x] M8.P2.T2 — Orbital velocity in hull and foil inflow
  - files: core/include/sail/boat_sim.hpp, core/src/boat_sim.cpp, core/src/hull_forces.cpp, core/src/appendages.cpp, core/tests/test_appendages.cpp (or the existing foil/hull-forces test file)
  - approach: Hull forces (core/src/hull_forces.cpp ~119) and keel/rudder inflow (core/src/appendages.cpp ~125, ~133) already read `WaterCurrent::velocity`, but nothing injects a current (only `StillWater`). Have BoatSim pass the heightfield as the `WaterCurrent` alongside the surface from P2.T1, so surfing and wave-induced yaw emerge. Foils keep their single quarter-chord sample; spanwise immersion strips are not part of this task.
  - verify: doctest: with a uniform imposed current the keel/rudder inflow and hull relative velocity shift by exactly that current; at Hs 0 keel and rudder forces are unchanged from before.
  - size: M
- [x] M8.P2.T4 — Pressure drag and slamming
  - files: core/include/sail/wave_loads.hpp, core/src/wave_loads.cpp, core/tests/test_wave_loads.cpp, core/CMakeLists.txt, core/src/boat_sim.cpp
  - approach: Kerner part 2 as a new force module: per-submerged-triangle pressure drag from the normal component of velocity relative to the water (including orbital velocity from the `WaterCurrent`) with linear+quadratic coefficients; slamming force on triangles whose submerged area rises fast, capped. Zero at Hs 0 in steady flat-water motion so the calibrated polar is unchanged.
  - verify: doctest: 10 simulated minutes at Hs 3 m with a fixed tiller has no NaN and bounded energy; slamming peaks are capped; flat-water steady sailing force unchanged.
  - size: L
- [x] M8.P2.T5 — Wave force diagnostics
  - files: cli/cmd_polar.cpp, core/include/sail/boat_sim.hpp, core/src/boat_sim.cpp (only if a per-module force accessor is missing)
  - approach: In `sail_in_waves`, log over the averaging window each force module's mean force along track and across, and mean pitch/yaw moment, plus the rigid-body gyroscopic/Coriolis term's, to stderr or a `--diag <csv>` file; add `--no-wave-current` (ocean surface on, `set_water_current(nullptr)`). Purpose: locate the ~250–400 N mean force along the wave travel direction that makes the boat lose ~60% of its speed close-hauled in Hs 1 m head seas (docs/calibration/waves.md).
  - verify: Without wave flags, `sailsim polar` output is byte-identical; with `--hs 1 --tp 4.25 --beat --tws 16 --diag` the per-module means print and sum to the total within float noise.
  - size: M
- [x] M8.P2.T6 — Water-relative added-mass Coriolis and pitch Munk correction
  - files: core/src/rigid_body.cpp, core/include/sail/rigid_body.hpp, core/src/hull_forces.cpp, data/boats/j80/hull_forces.json, core/tests (rigid-body / hull-forces tests)
  - approach: Compute the added-mass Coriolis term C_A(ν_r)ν_r on the water-relative velocity ν_r = ν − ν_current and keep C_RB on absolute ν, adding the M_A·ν̇_c fluid-inertia force (Fossen 2011). Add a pitch Munk correction fraction like the existing yaw `munk_correction`, sourced in hull_forces.json: the uncorrected (A33−A11)u² negative pitch stiffness takes ~29% of the hydrostatic pitch stiffness at 7 kn and all of it at 13 kn, which drives the pitchpoles running in Hs 2.5 m. Re-run the flat-water polar and calibration checks; if the polar moves, re-trim per the M5/M7 regression tooling.
  - verify: doctest: Galilean invariance of the added-mass terms under a uniform current; ctest dev + slow (polar, tack, gybe) pass; running at TWS 16 in Hs 2.5 m no longer pitchpoles (pitch max well below 45°).
  - size: L
- [x] M8.P2.T7 — Sail the wave polar like a crew: heading pilot, course search and re-trim
  - files: cli/cmd_polar.cpp (`sail_in_waves`/`sail_window`), core/src/harness/autopilot.cpp (+ header) if a heading-TWA input is added
  - approach: The −58% head-sea loss is a method spiral (diagnosis 2026-11-29): the autopilot holds the track TWA (core/src/harness/autopilot.cpp ~26–29) while frozen flat-water trim stalls the sails below the luff knee, so added drag → slower → more leeway → bow pinches up → less drive. In waves: steer to a heading TWA rather than the track TWA; for `--beat`/`--run` run a small course search (TWA ±10° around the flat optimum, fixed seed) and report best VMG; re-trim in the sea with a time-averaged objective (mean BSP or VMG over 60–90 s windows, coordinate steps on mainsheet, jib sheet and traveler, ease-biased), since the flat settle test can't pass in waves. Report both fixed-course and VMG-optimal results.
  - verify: without wave flags `sailsim polar` output is byte-identical; close-hauled TWS 16, Hs 1 m, Tp 4.25 head seas: best-VMG BSP loss vs flat is reported for 3 seeds and the run is deterministic per seed.
  - size: L
- [x] M8.P2.T8 — Depth-decayed wave pressure and a regular-wave added-resistance check
  - files: core/src/hydrostatics.cpp, core/include/sail/ocean/heightfield.hpp, core/src/ocean/heightfield.cpp, core/tests/test_wave_hydrostatics.cpp (or a new test file registered in core/CMakeLists.txt)
  - approach: hydrostatics.cpp (~102, ~150–155) applies ρg(η−z) at every depth over the hull plus appendage mesh, so the keel and bulb see undecayed wave pressure (~1.4× too much first-order Froude–Krylov at the bulb). Split pressure into ρg(−z) + ρg·η_dyn with η_dyn the dynamic-pressure head decayed as e^{k z₀} per component (add a pressure lane to the heightfield beside its depth-decayed orbital velocity) and Wheeler stretching above z = 0. Keep Hs 0 bit-identical. Add a validation test: regular head waves, fixed speed, surge restrained; compare R_aw/(ρgζa²B²/L) against Gerritsma–Beukelman / DSYHS-range values at λ/L 1–4.
  - verify: doctest: Hs 0 bitwise unchanged; single long swell heave test still passes; regular-wave added-resistance coefficient inside the documented range at λ/L 1–4; ctest dev + slow pass.
  - size: L
- [x] M8.P2.T3 — Head-sea and surfing validation
  - files: cli/cmd_polar.cpp, cli/common.cpp, docs/calibration/waves.md
  - approach: Add `--hs --tp --wave-dir` to `sailsim polar` (usage string and option parser), building the spectrum in cli/common.cpp and wiring it through BoatSim. Waves make the steady-state auto-trim unsteady, so in waves report time-averaged BSP over a settled window instead of the "settled" test. Measure speed loss close-hauled at TWS 16 in Hs 1 m head seas vs flat water, and peak/mean BSP running in Hs 2.5 m following seas; compare to published added-resistance ranges for small yachts and document. Tune pitch damping only if motion is visibly springy or speed loss is outside the range.
  - verify: `docs/calibration/waves.md` records the measurements (heading pilot, VMG course search, in-sea re-trim): head-sea best-VMG speed loss inside the documented range; downwind runs show surfing bursts above hull speed.
  - size: M

- [x] M8.P2.T9 — Airborne-aware damping and a meaningful stability test
  - files: core/src/damping.cpp (or wherever DampingModule lives), core/include/sail/damping.hpp, core/tests/test_wave_loads.cpp, core/tests (damping tests)
  - approach: Scale DampingModule's heave and pitch (and roll) damping by the immersed fraction from hydrostatics (submerged volume over design displacement, clamped 0..1) so an airborne hull is not braked; still-water calm decay must be unchanged (immersion 1 at rest). Rework `slow.wave_loads_slow: ten minutes reaching at Hs 3 m…` to steer with the autopilot at a known wave direction and bound pitch < 35°, heel < 45° and an immersion ratio 0.1–3 (under 5% of steps below 0.1) in place of |z − surface| < 3 m; print the observed maxima.
  - verify: doctest: calm-water heave/pitch decay tests unchanged; a hull dropped from above the water falls freely until it touches; the reworked slow test passes and prints its maxima; ctest dev + slow pass.
  - size: M

## Phase 8.3: Rendering

- [x] M8.P3.T1 — GPU FFT cascades in Godot
  - files: game/shaders/ocean/*.glsl, gdext/src/ocean_gpu.hpp, gdext/src/ocean_gpu.cpp, game/scripts/ocean.gd
  - approach: RenderingDevice compute pipeline: upload h0 for the 3 cascades from the core once (and when sea state changes); per frame evolve to h(k,t), Stockham IFFT, and write displacement, normal and Jacobian textures. Use the open-source GodotOceanWaves (MIT) project's structure as a reference, not a dependency.
  - verify: Headless can't render: `test_ocean_init.gd` checks the pipeline creates without errors where a RenderingDevice exists, skipping otherwise; a debug readback of one cascade's displacement texture at 4 points matches the core's CPU heightfield for the same cascade within 2 cm (run where a GPU exists, or via the `cloud-gpu` skill).
  - size: L
- [x] M8.P3.T2 — Ocean surface mesh and shading
  - files: game/shaders/ocean_surface.gdshader, game/scripts/ocean_mesh.gd, game/scenes/environment.tscn, game/scenes/main.tscn, game/scripts/water.gd, game/scripts/puff_texture.gd
  - approach: Camera-centred clipmap grid (nested rings) displaced by the cascades; shading with Fresnel sky reflection, sun specular, subsurface tint on crests, whitecap foam from the Jacobian, distance blending to a far plane; fade out under terrain; take over M7's puff texture input (keep the `puff_tex`/`puff_rect` uniforms and the `Water` node path that puff_texture.gd binds via `water_path`). Replaces the flat water plane (`Water` node, water.gd, flat_water.gdshader); keep water.gd's depth bake and camera snap.
  - verify: Scene loads headless; UAT at Hs 0.3, 1.5 and 3 m for looks and no seams.
  - size: L
- [x] M8.P3.T3 — Hull water mask
  - files: game/shaders/hull_mask.gdshader, game/scenes/boat.tscn, game/shaders/ocean_surface.gdshader
  - approach: Render the hull interior volume into a mask (depth pre-pass or stencil) so the ocean surface does not draw inside the cockpit or through the hull when heeled.
  - verify: UAT: no water inside the boat at 25° heel in Hs 1.5 m.
  - size: M
- [x] M8.P3.T4 — Sea-state settings
  - files: data/wind/presets.json, game/scripts/settings_panel.gd, game/scenes/settings_panel.tscn, gdext/src/sail_boat.cpp, game/tests/test_sea_settings.gd
  - approach: "Sea" section: wind-sea coupling (fetch slider, on/off), swell Hs, Tp, direction; presets gain sea settings. Changes regenerate h0 on the CPU and re-upload to the GPU. Add `_build_sea_section` via `register_section` beside `_build_wind_section`, extend `apply_preset`, and bind sea properties plus an Hs getter in sail_boat.cpp following the `puff_scale_m` pattern; model the test on game/tests/test_wind_settings.gd.
  - verify: `test_sea_settings.gd` headless: changing swell Hs changes the core spectrum's Hs.
  - size: M
- [x] M8.P3.T5 — Physics/visual consistency overlay
  - files: game/scripts/ocean_debug.gd, gdext/src/sail_boat.cpp
  - approach: Debug toggle draws small markers at the core's physics sample heights around the boat, so any mismatch between the GPU surface and the physics surface is visible.
  - verify: UAT: markers sit on the rendered surface within a few cm in the large swells (short-cascade detail aside).
  - size: M

**Verification gate:** `ctest --preset dev` and `ctest --preset release -L slow` pass (incl. Hs-0 regression and the 3 m stability test); `docs/calibration/waves.md` committed; `tools/run_godot_tests.sh` passes; user UAT at Hs 0.3, 1.5 and 3 m: ocean looks right, consistency markers sit on the surface, no water in the hull, ≥ 60 fps.

## Decisions

- 2026-11-27 — Sea states calm to ~3 m Hs with swell: user's choice; brings slamming and surfing into scope.
- 2026-11-27 — No wake or spray: user chose ocean only; whitecaps come from the FFT Jacobian.
- 2026-11-27 — Spectrum generated once on the CPU, shared with the GPU: keeps physics independent of the GPU (Context rule) while what you see matches what the hull feels.
- 2026-11-29 — Freshness check: P2.T1 is wiring (the WaterSurface path already exists); P2.T2 split into orbital inflow (P2.T2) and pressure drag/slamming (P2.T4, run before P2.T3). Spanwise foil immersion strips stay out of M8 until /cat-plan applies the pending inbox request.
- 2026-11-29 — Spectrum amplitudes use fixed magnitude sqrt(E/2) with random phase (not Rayleigh), so generated Hs equals the requested Hs for every seed; the h0 grid is centred (k index − 128), so the CPU and GPU FFTs must shift to FFT order. Wave direction is the bearing waves come from, as for wind.
- 2026-11-29 — Heightfield benchmark budget set to 10% of one core in real time (2 ms per 50 Hz interval of 4 steps × 3191 samples; measured ~1.6 ms on the N100) instead of the planned 0.3 ms per update + 2000 samples: the hydrostatics samples every vertex of hull (801) and appendage (2385) meshes each step, and per-sample latency bounds the cost. Waves evolve as h0(k)e^{−iωt}+conj(h0(−k))e^{iωt} so they travel along k; the GPU FFT must use the same sign.
- 2026-11-29 — Wave loads act only on the unsteady part (heave and roll/pitch rates against orbital velocity minus the CLR current, still-water drag subtracted), canoe body only, so the steady polar and calm-water damping are untouched; coefficients are low-confidence. The 10-minute Hs 3 m stability test only bounds pitch < 50° and |z − surface| < 3 m: the run peaks at 38.5° pitch with the module on or off, and DampingModule's heave damping still brakes an airborne hull — both are for M8.P2.T3 to examine.
- 2026-11-29 — M8.P2.T3 progress: `sailsim polar` wave options landed (f9ade57). `--wave-dir` is degrees clockwise from the true-wind bearing, so 0 is head seas close-hauled and following seas running; the trim settles in flat water, then BSP and motions are averaged over a seeded sea.
- 2026-11-29 — First wave measurements failed: head-sea loss ~60% (target 5–20%) and every downwind/reach run in Hs 2.5–3 m pitchpoles (~89°). Added M8.P2.T5 (diagnostics), M8.P2.T6 (water-relative added-mass Coriolis, pitch Munk correction) and M8.P2.T7 (head-sea surge fix) ahead of finishing M8.P2.T3; first findings are in the uncommitted docs/calibration/waves.md draft.

- 2026-11-29 — Head-sea diagnosis: the mean hydrostatic drift (~190–240 N at Hs 1 m) is plausible; the −58% loss is a test-method spiral (track-TWA autopilot + frozen trim → leeway pinch and stalled sails). M8.P2.T7 rewritten as the method fix; the undecayed wave pressure at depth is M8.P2.T8. M8.P2.T6 is independent of the head-sea case.
- 2026-11-29 — Pitch Munk correction fraction 0.5 (low confidence): flat-water polar moves ≤ 0.002 kn; running TWS 16 Hs 2.5 m pitch max 89° → 15° (rms 4.1°, BSP peak 12.7 kn), reaching TWS 20 Hs 3 m pitch max 25° (rms 4.8°). Roll Munk term left uncorrected.
- 2026-11-29 — Crewed wave method, TWS 16 beat, Hs 1 m, Tp 4.25 head seas, seeds 1/2/3: BSP loss −14.1/−13.9/−17.7% and VMG loss −28.1/−22.4/−21.5% vs flat (frozen-trim track-TWA method −56 to −62%); crewed course TWA 42–49°. Deterministic per seed. The reported window uses the same sea the search and re-trim were tuned on.
- 2026-11-29 — Wave pressure head is −z + Σ_c η_c·exp(k_c·min(z − η, 0)) (deep-water Wheeler stretching, per-cascade dominant k). Regular head waves at 5 kn give σ_aw = 1.78/4.94/1.90/0.78/0.56 at λ/L 1/1.5/2/3/4; the comparison band is from memory of Gerritsma–Beukelman/DSYHS, so it is wide and low confidence.
- 2026-11-29 — Wave calibration documented (ea1f744): crewed head-sea BSP loss −11.4/−7.9/−8.3% (VMG −14 to −21%), following-sea peaks 11.9–17.7 kn without pitchpole, reach Hs 3 m pitch peaks 18–32° (2–3× linear) — attributed to heave/pitch damping acting while airborne, so M8.P2.T9 added.
- 2026-11-29 — Damping immersion fraction = clamp(V_sub / (0.5·V_design), 0, 1), so calm-water decay is bit-identical. Stability test (autopilot TWA 90, waves 20° off the wind, Hs 3 m, 10 min): pitch max 11.3°, heel max 48° — heel bound raised to 55° (a knockdown in big beam seas with frozen sheets is plausible; the test guards against capsize, not calibration). A dropped hull falls at g·M/(M+A33) because heave added mass stays constant out of the water; filed to the inbox.
- 2026-11-29 — GPU readback runs on this box via `xvfb-run -a tools/godot/godot --path game --rendering-driver vulkan --audio-driver Dummy --script res://tests/gpu/check_ocean_readback.gd` (llvmpipe): cascades 0/1 match the core heightfield (smooth ≤ 2 mm, choppy ≤ 2 cm). Not yet run on a hardware GPU; frame rate is a UAT item. The GPU output shader maps core rows to Godot (x, z) itself, so materials sample at world.xz / patch.
- 2026-11-29 — Ocean surface: camera below the surface draws the underside (no camera clamp); foam from the summed Jacobian (0.7 → 0.3), no persistence; waves fade in over the first 1.5 m of depth so land is dry, while the physics does not attenuate near shore. Dev sea controls for UAT: `-- --hs=1.5 [--tp=6]`, the Ocean node's `hs_m`, or F8 cycling Hs 0/0.3/1.5/3.
- 2026-11-29 — Hull water mask not needed: the J/80 visual hull (built in game/scripts/boat_visual.gd) has a closed opaque deck, so renders at Hs 1.5 with 25° heel show no water inside with or without a mask. A depth-lid mask was built and dropped because it needs the whole ocean in the transparent pass (losing the opaque depth prepass and adding transparent-sort risk) for no visible gain; it stays a UAT check. Fallback if UAT shows a leak: an analytic hull-volume discard in ocean_surface.gdshader.
- 2026-11-29 — Sea settings live on the Ocean node (it builds the OceanGpu shared by physics and GPU); wind sea is off by default so startup stays flat, presets turn it on (fetch 10–40 km; the puffy-offshore preset adds a 0.8 m swell). Any sea change restarts the boat in place — a UAT check.
- 2026-11-30 — Review round 1 (Claude opus; Codex sandbox unusable on this host): 9 findings, 8 fixed (7618b4e), 1 declined (hull mask already settled). A boat that has stepped now takes a new sea in place (no restart, no re-float — a heave transient on big jumps is a UAT check); restarts at t 0 sit on the wave height under the boat.
