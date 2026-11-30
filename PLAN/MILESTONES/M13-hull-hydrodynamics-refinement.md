# M13 - Hull Hydrodynamics Refinement

Fix the hull-side physics gaps found during M3–M8: the `orc` resistance model still runs on
stand-in hull lengths, and added mass is a constant matrix that stays on when the hull leaves
the water. Replace heave/pitch/roll added
mass with a strip-theory momentum model, finish the Munk corrections, then re-check every
calibration the hull feeds.

## Scope

**In:**
- ORC VPP 2023 hull lengths and coefficients (LSM1/4/6, effective B/T, heeled tables) written as the optional `orc` fields of `hull_hydro.json`.
- Strip-theory added mass (heave, pitch, roll and sway) in momentum form, replacing the constant terms, `heave_scale` and the immersion-dependent added-mass request.
- Heel-frame Munk yaw correction, a roll Munk correction, and a re-check of the 0.5 pitch Munk correction.
- Re-run of polar, Python-VPP, tack, gybe and wave calibrations, with re-trim if they moved.

**Out:**
- Reshaping the hull morph for small-heel stiffness: the ~13% excess RM at 1° at VCGM stays, as M3 - Rigid Body and Hydrostatics accepted, and the M3 RM regression keeps its 0–20% band.
- The ORC Appendix B neural-network residuary half, unless its output scaling (`CALC_CFxP_FN_Fz_LPP22t105c`) is resolved along the way.
- Foil immersion, ventilation and sail stall (M14 - Appendage and Sail Fidelity).
- Ocean sampling cost and polar scoring changes (M15 - Wave Physics Polish).
- A hand-modelled hull (out of the demo).

**Edge cases:**
- Hull fully clear of the water → strip added mass is zero and the hull falls at g.
- Section emerging or re-entering → the d/dt(m_a) term produces the slamming impulse; the separate slamming term in `core/src/wave_loads.cpp` is removed.

**Assumptions:**
- The practitioner estimate of ~1.25 s heave period (current 1.70 s) is a sanity check only; the gate uses periods derived from the strip added mass and waterplane stiffness.

## Decisions

- 2026-11-30 — Hull-form stiffness fix dropped: the user keeps the ~13% excess RM at 1° that M3 - Rigid Body and Hydrostatics accepted.
- 2026-11-30 — Strip added mass covers heave, pitch, roll and sway: the same slice gives vertical and lateral sectional mass, and the heeled sway mass feeds the Munk fix.
- 2026-11-30 — Slamming term removed outright: the strip model's d/dt(m_a) term is the one slamming model.
- 2026-11-30 — Heave/pitch periods gated within 10% of values derived from the strip model; the ~1.25 s practitioner figure is only a sanity check.
- 2026-11-30 — Calibration drift is re-trimmed through the sail parameters as M5 - Sails and Polar Calibration did, not accepted or parked.

## Phase 13.1: ORC hull data

- [ ] M13.P1.T1 — ORC VPP 2023 hull coefficients
  - files: tools/hull/orc_coefficients.py, data/boats/j80/hull_hydro.json, data/boats/j80/README.md
  - approach: Compute from `data/boats/j80/hull_physics.obj` the depth-attenuated sectional-area second moments LSM1/LSM4/LSM6 (ORC VPP 2023 eqs. 4.11/4.12, l=2, t=0.25, a=10), the dynamic L of Table 6.1, effective B/T (eqs. 4.13–4.15), and heeled wetted area/BTR/LVR tables over the heel range. Write them as `conditions.sailing.orc` (`lsm1`, `lsm4`, `lsm6`, `btr_effective`, `heeled{heel_deg[], wetted_area[], btr[], lvr[]}`) — the fields `read_overrides` in core/src/hull_resistance.cpp already reads. Document equations and confidence in the README.
  - verify: `ctest --preset dev -R hull_resistance` passes including "dossier ORC quantities replace the stand-ins"; upright wetted area in the table matches `wetted_area_canoe` within 1%.
  - size: L

## Phase 13.2: Strip-theory added mass

- [ ] M13.P2.T1 — Sectional added mass from instantaneous immersion
  - files: core/include/sail/strip_added_mass.hpp, core/src/strip_added_mass.cpp, core/tests/test_strip_added_mass.cpp, core/CMakeLists.txt
  - approach: Slice the physics hull into fore-and-aft sections (reuse the station slicing in core/src/mass_model.cpp's `immerse`/`strip_sums` where it fits). Per section, from the instantaneous wetted half-beam and draft against the local water surface (heeled), compute vertical and lateral (sway/roll) sectional added mass (von Kármán/Wagner for vertical, Lewis-form or equivalent for lateral) and the section's longitudinal position. Pure function, no force yet.
  - verify: doctest: a fully clear hull gives zero; a semicircular section matches ρπr²/2 analytically; summing upright sections reproduces the current strip estimate in mass.json's documented method within its stated tolerance.
  - size: L
- [ ] M13.P2.T2 — Momentum-form added-mass force module
  - files: core/src/strip_added_mass.cpp, core/src/rigid_body.cpp, core/src/boat_sim.cpp, data/boats/j80/mass.json, core/tests/test_rigid_body.cpp, core/tests/test_damping.cpp
  - approach: Apply per section F = −d/dt(m_a · w_rel), w_rel the section's velocity relative to the water (orbital velocity via `WaterCurrent::velocity`), giving heave and sway forces and pitch and roll moments. Remove the corresponding heave, sway, pitch and roll entries from the constant 6×6 added mass in rigid_body.cpp and drop `heave_scale`; keep the implicit treatment stable at 200 Hz (split m_a·ẇ into the mass matrix and the ṁ_a·w term into the force). Audit why A33 was ≈3.9× body mass and record it.
  - verify: doctest: a hull dropped from clear of the water falls at g until contact; rigid-body energy-conservation tests still pass; "J/80 dropped into flat water oscillates at the heave period" passes against the heave period derived from the strip added mass and waterplane stiffness (within 10%), with the derived value and the ~1.25 s sanity figure logged.
  - size: L
- [ ] M13.P2.T3 — Heel-frame and roll Munk corrections
  - files: core/src/hull_forces.cpp, core/src/rigid_body.cpp, data/boats/j80/hull_forces.json, data/boats/j80/README.md, core/tests/test_hull_forces.cpp
  - approach: Switch the yaw Munk correction in hull_forces.cpp to heel-frame u·v and the heeled sway added mass. Add a roll Munk correction for (A33−A22)·v·w analogous to the pitch one, with a `roll_munk_correction.fraction` entry. Re-check the 0.5 pitch Munk fraction now that strip added mass carries much of that moment along the hull, and set it from the comparison. Rewrite the README's out-of-date "Constant added mass" section.
  - verify: doctest: at zero heel the yaw correction equals today's; at 20° heel it uses the heeled mass; roll Munk energy is conserved like the pitch test at core/tests/test_rigid_body.cpp:542.
  - size: M
- [ ] M13.P2.T4 — Remove the slamming term, add a pitch-period test
  - files: core/src/wave_loads.cpp, data/boats/j80/wave_loads.json, core/tests/test_wave_loads.cpp, core/tests/test_damping.cpp
  - approach: The strip model's d/dt(m_a) term now carries the slam impulse, so delete the slamming loop and its `slamming` block in wave_loads.json, and its tests. Add a pitch natural-period test like the heave one, against the pitch period derived from the strip added mass and waterplane longitudinal stiffness.
  - verify: `ctest --preset dev` passes, including the new pitch-period test within 10% of the derived period; `grep -n slamming core/src/wave_loads.cpp` finds nothing.
  - size: M

## Phase 13.3: Recalibration

- [ ] M13.P3.T1 — Re-run the polar and Python-VPP
  - files: data/boats/j80/sim_polar.csv, data/boats/j80/pyvpp_polar_nospi.csv, data/sails/orc_main.csv, data/sails/orc_jib.csv, docs/calibration/j80-polar.md
  - approach: Re-run `tools/vpp/run_pyvpp.py` on the new hull, then `sailsim polar` and `tools/calib/compare_polar.py`. The ORC coefficients and the strip added mass both move it. If any point leaves 5%, re-trim through the sail calibration parameters as M5 - Sails and Polar Calibration did and record what moved and why.
  - verify: `ctest --preset release -L slow -R j80_polar` passes; `docs/calibration/j80-polar.md` regenerated.
  - size: M
- [ ] M13.P3.T2 — Re-check tack, gybe and wave calibrations
  - files: docs/calibration/tack-targets.md, docs/calibration/waves.md
  - approach: Re-run `sailsim tack`, `sailsim gybe` and the waves.md head-sea, following-sea and Hs 3 m stability measurements; update their sim-result sections. If a tack or gybe metric left its band, re-trim as in M13.P3.T1 and record it.
  - verify: `ctest --preset release -L slow` passes; both docs updated with dated results.
  - size: M

**Verification gate:** `ctest --preset dev` and `ctest --preset release -L slow` pass; heave and pitch periods within 10% of their derived values; a hull clear of the water falls at g; `bench_budget` tests still pass; polar within 5% at TWS 6/10/16.
