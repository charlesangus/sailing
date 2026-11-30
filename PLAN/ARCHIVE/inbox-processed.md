### 2026-11-28T00:10:00Z — change-request
- refs: M4
- Deferred from the M3 - Rigid Body and Hydrostatics review: added mass is a constant diagonal from upright strip estimates (`strip_added_mass` in core/src/mass_model.cpp), so it does not change with heel or immersion. When M4 - Hull Resistance and Foils adds hydrodynamic forces, decide whether added mass should depend on heel and draft, and keep it consistent with the integrator, which already includes added-mass Coriolis and Munk terms through its Kirchhoff formulation.

### 2026-11-27T17:30:00Z — change-request
- refs: M2
- New milestone, suggested name "Hull Form Stability Fix". The morphed J/80 hull (data/boats/j80/hull_physics.obj, from tools/hull/morph.py, DSYHS model 61) is about 13% too stiff at small heel: with the certificate's measured VCG (VCGM −0.076 m, below the flotation plane) its RM at 1° is 300 N·m against the certificate's 264.8 N·m. The waterplane area already matches the certificate (8.767 vs 8.771 m²), so the excess is waterplane transverse inertia — the morph's BWL/flare distribution. M3 - Rigid Body and Hydrostatics keeps the physical VCG at VCGM and accepts the ~13% excess stiffness (user decision). Goal: reshape the morph (e.g. a narrower waterline toward the ends at constant area, or a different parent) so the mesh reproduces RM at 1° within 5% at VCGM, then tighten the M3 RM regression back to ±5% and re-run the Python-VPP polar and any sail calibration done against the stiffer hull. Depends on M3.

### 2026-11-28T01:00:00Z — change-request
- refs: none
- New work for M4 - Hull Resistance and Foils' follow-up (or a later milestone): compute the ORC VPP 2023 documented hull lengths and coefficients in tools/hull — LSM1/LSM4/LSM6 (depth-attenuated sectional-area second moments, eqs. 4.11/4.12, l=2, t=0.25, a=10) and the dynamic L of Table 6.1, effective B/T (eqs. 4.13–4.15), and heeled wetted area/BTR/LVR tables — and write them as the optional `orc` fields in data/boats/j80/hull_hydro.json that the `orc` hull resistance model already reads when present. The Appendix B neural-network residuary half stays out unless its output scaling (`CALC_CFxP_FN_Fz_LPP22t105c`) can be resolved. Re-run the hull resistance tests and the Python-VPP comparison afterwards.

### 2026-11-28T19:00:00Z — change-request
- refs: none
- Follow-up from M6 - Flat-Water Sandbox UAT: stalled-sail force model. Over-sheeting now loses speed (narrower stall widths, 2026-11-28) but heel and weather helm fall instead of rising, because the flat-plate blend in core/src/sails.cpp shrinks the total force rather than rotating it sideways. A post-stall model that keeps the normal force would fix it; then re-run the polar.

### 2026-11-28T19:00:00Z — change-request
- refs: none
- Follow-up from M6 - Flat-Water Sandbox UAT: heave added mass `heave_scale` 1.0 (data/boats/j80/mass.json) gives a 1.70 s heave period against ~1.25 s expected; lower to ~0.4–0.5 (3D end correction) before or with M8 - FFT Ocean and Waves.

### 2026-11-28T20:00:00Z — change-request
- refs: none
- For M8 - FFT Ocean and Waves (user question, M7 time): keel and rudder are evaluated as one rigid 3D foil each (core/src/foil.cpp, core/src/appendages.cpp: body-frame inflow at the quarter-chord centre including rotation, spanwise flow removed, lift ⟂ inflow and span, raked rudder stock), but they are always treated as fully immersed — fixed planform area, no free surface. With waves, split each foil into spanwise strips, scale each strip by its immersion against the local wave surface (and use per-strip inflow incl. orbital velocity), and add near-surface effects: free-surface proximity lift loss and rudder ventilation at high AoA near the surface (broach onset). Same for the transom-hung rudder emerging at large heel/pitch.

### 2026-11-28T22:00:00Z — change-request
- refs: none
- Follow-up from M7.P2.T0 (heel-frame added mass, 963dfe6): the hull_forces Munk-moment correction still uses upright body-frame u·v and the upright sway added mass; switch it to heel-frame velocities and the heeled sway mass. Also data/boats/j80/README.md "Constant added mass" section is out of date.

### 2026-11-28T23:30:00Z — change-request
- refs: none
- For M8 - FFT Ocean and Waves (from M7.P2.T3): crash-gybe onset is set only by flat-sail aerodynamics (≈40° by the lee true in a dynamic turn). Earlier real-world onset comes from rolling to windward (death roll shifting the apparent wind aloft), boom gravity under heel, and wave-induced yaw; model these once waves drive roll and yaw, and re-check the gybe harness.

### 2026-11-29T00:30:00Z — change-request
- refs: M7
- Follow-up from M7 - Wind Field and Tacking review (PR #7, finding 2, deferred): the tack gate is not fully met. (a) The sim points ~3–4° higher than real (beat heading ~36.4° off the true wind at TWS 10), so tacks turn through ~73° and are short (5.4 s vs 6–10 s); pointing is a polar/sail-model question (the certificate's beat angle is 0.6–1° tighter than the sim on course TWA, so the heading gap is leeway-related — check leeway/side force at the beat). (b) TWS 10 sail-force timing gates (side force zero-crossing 0.92 s after head-to-wind vs 0.2–0.5 s, low thrust 4.3 s vs 1.9–2.6 s) are beyond a first-order lag; Masuyama 2008's AWA-scheduled stage model (docs/calibration/tack-targets.md) would be the next step. (c) TWS 6/16 bands are assumptions; one or two metrics sit just outside.

### 2026-11-29T14:30:00Z — change-request
- refs: none
- Follow-up from M8 - FFT Ocean and Waves (M8.P1.T2): ocean physics costs ~8% of one core in real time (budget asserted at 10%), dominated by 3187 per-vertex `WaterSurface::height` calls per 200 Hz step, 75% of them on the 2385-vertex appendage mesh (data/boats/j80/appendages.obj) that is almost always fully submerged. To get under ~5%: add a batched height query used by compute_hydrostatics so lookups overlap, and/or skip or decimate appendage vertices well below the surface (e.g. a per-mesh bounding test against the wave crest height).

### 2026-11-29T21:00:00Z — change-request
- refs: none
- Follow-ups from M8 - FFT Ocean and Waves wave calibration (docs/calibration/waves.md): (1) roll Munk correction analogous to the new pitch one (hull_forces.json entry; (A33−A22)·v·w is uncorrected); (2) `sailsim polar` crewed pass should score on a window or seed different from the one its course search and re-trim were tuned on (worth up to ~3 points of head-sea loss); (3) add a speed-through-water column in waves (BSP over ground includes ~2.3 kn wave transport when surfing); (4) per-component rather than per-cascade depth decay of wave pressure and orbital velocity if accuracy at short wavelengths matters.

### 2026-11-29T22:30:00Z — change-request
- refs: none
- Follow-up from M8 - FFT Ocean and Waves (M8.P2.T9): heave added mass is constant in core/src/rigid_body.cpp, so a hull clear of the water still carries A33 ≈ 6990 kg against 1809 kg body mass and falls at ~0.26 g. Make added mass scale with immersion (e.g. the damping module's immersion fraction), alongside the pending heave_scale reduction (1.0 → ~0.4–0.5) request; re-check heave period, the polar and the Hs 3 m stability test.

### 2026-11-30T00:30:00Z — change-request
- refs: none
- New milestone, suggested name "Strip-Based Added Mass" (user agreed 2026-11-30). Replace the constant 6×6 added-mass matrix's heave/pitch (and roll where practical) coupling with a strip-theory model: slice the hull into fore-and-aft sections; per section compute added mass from the instantaneous wetted beam and draft (von Kármán/Wagner sectional added mass, Salvesen–Tuck–Faltinsen strip theory) and apply the momentum form F = d/dt(m_a · w_rel), with w_rel the section's vertical velocity relative to the water (orbital velocity included). Expected wins: added mass falls to zero out of the water (a dropped hull currently falls at ~0.26 g because A33 ≈ 6990 kg stays on); the bow loses added mass as it lifts; slamming emerges physically so the capped slamming term in core/src/wave_loads.cpp becomes a check rather than a model; much of the Munk pitch moment comes out along the hull, so revisit the 0.5 pitch Munk correction. Also audit the heave added-mass magnitude (A33 ≈ 3.9 × body mass looks high; heave period 1.7 s vs ~1.25 s expected). This supersedes and should be applied together with the pending 2026-11-28T19:00 heave_scale request and the 2026-11-29T22:30 immersion-dependent added-mass request. Acceptance: heave and pitch natural periods match expectations; flat-water polar, tack and gybe calibrations re-checked (re-trim if moved); docs/calibration/waves.md head-sea, following-sea and Hs 3 m stability results re-measured; per-step cost stays small against the per-vertex wave sampling. Depends on M8 - FFT Ocean and Waves.
