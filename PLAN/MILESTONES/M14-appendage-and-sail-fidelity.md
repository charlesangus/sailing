# M14 - Appendage and Sail Fidelity

Make the keel and rudder see the sea they are in, give crash gybes their real-world causes,
fix the stalled-sail force direction, and close the tack-gate gaps M7 left open: pointing
3–4° too high, sail-force timing through the tack, and the TWS 6/16 bands.

## Scope

**In:**
- Spanwise strip foils with per-strip immersion and inflow (orbital velocity), free-surface lift loss, rudder ventilation near the surface, rudder emergence at large heel/pitch.
- Crash-gybe onset from windward roll (apparent wind aloft), boom gravity under heel and wave-induced yaw; gybe harness re-checked.
- Post-stall sail model that keeps the normal force.
- Beat pointing/leeway diagnosis (the fix waits on the user's call), Masuyama 2008 AWA-scheduled sail-force stages replacing the first-order sail lag everywhere, TWS 6/16 tack results reported against their assumed bands.

**Out:**
- Hull added mass and Munk terms (M13 - Hull Hydrodynamics Refinement).
- Ocean cost and polar scoring (M15 - Wave Physics Polish).
- Spray, wake and flooding (out of the demo).
- Any broach assist, warning or ventilation-severity toggle: broaching is physics only, felt through the tiller load of M10 - Helm Feel and Instruments.
- Gating TWS 6/16 tack metrics: their bands are scaled assumptions.

**Edge cases:**
- Strip fully out of the water → zero force from it; a strip crossing the surface scales by its immersed fraction.
- Flat water → strip foils reproduce today's single-foil forces within 2%.
- Over-sheeted sail → heel and weather helm rise while drive falls.

**Assumptions:**
- Masuyama 2008's stage model, scaled per docs/calibration/tack-targets.md, transfers to the J/80.
- The TWS 6/16 tack bands are scaled from TWS 10 targets, not measured.

## Decisions

- 2026-11-30 — Pointing: diagnose first and park with `Needs: response`; no model term changes until the user picks the fix.
- 2026-11-30 — The AWA-scheduled stage model replaces the first-order sail-force lag in all conditions: one sail-dynamics model covers tacks, gybes and gust luffing with no mode switch.
- 2026-11-30 — No broach assist: broaching is the realism payoff and the tiller load already signals it.
- 2026-11-30 — Tack gate holds TWS 10 only; TWS 6/16 are reported against their assumed bands.

## Phase 14.1: Appendages in waves

- [ ] M14.P1.T1 — Spanwise strip foils
  - files: core/include/sail/foil.hpp, core/src/foil.cpp, core/src/appendages.cpp, core/tests/test_foil.cpp
  - approach: Split each foil into N spanwise strips (data-driven count). Per strip, inflow at its quarter-chord point from `current_->velocity` (orbital velocity included) minus body motion, and an immersed fraction against `WaterSurface::height`; area scales by that fraction, so the transom-hung rudder loses area as it emerges. Keel downwash on the rudder stays as today, from the keel's integrated lift.
  - verify: doctest: flat water upright reproduces the single-foil forces within 2%; a rudder half out of the water gives about half the lift; orbital inflow changes strip AoA as expected.
  - size: L
- [ ] M14.P1.T2 — Free-surface lift loss and rudder ventilation
  - files: core/src/foil.cpp, data/boats/j80/appendages.json, core/tests/test_foil.cpp
  - approach: Per strip, reduce lift with submergence depth/chord near the surface (documented free-surface proximity factor), and add ventilation: above an AoA threshold that falls with submergence, the strip's lift collapses with hysteresis until AoA drops. Parameters with sources in the appendage data.
  - verify: doctest: deep strip unaffected; shallow strip at high AoA ventilates and recovers only below the lower threshold.
  - size: M
- [ ] M14.P1.T3 — Crash-gybe onset causes
  - files: core/src/sails.cpp, core/src/sheets.cpp, core/src/harness/gybe.cpp, cli/cmd_gybe.cpp, core/tests/test_j80_gybe.cpp, docs/calibration/tack-targets.md
  - approach: Check that the sail apparent wind includes roll rate at each sail's height (windward roll shifting AWA aloft) and add it if not; add boom gravity torque about the gooseneck under heel; run the gybe harness in waves (`--hs`) so wave-induced yaw contributes. Measure crash-gybe onset angle by the lee in flat water and in waves.
  - verify: `ctest --preset release -L slow -R j80_gybe` passes; tack-targets.md gybe section records onset angles, earlier in waves than in flat water.
  - size: L

## Phase 14.2: Sails and tacking

- [ ] M14.P2.T1 — Post-stall force keeps the normal force
  - files: core/src/sails.cpp, data/sails/orc_main.csv, data/sails/orc_jib.csv, data/sails/README.md, core/tests/test_sails.cpp
  - approach: Rework the `attached_weight` blend so that past stall the force rotates toward the chord normal (normal force kept at `normal_force_coefficient`) rather than shrinking in total, keeping the narrower stall widths' drive loss.
  - verify: doctest: over-sheeting past stall lowers drive and raises side force and heeling moment compared with optimum trim; attached range unchanged.
  - size: M
- [ ] M14.P2.T2 — Diagnose beat pointing and leeway
  - files: cli/cmd_polar.cpp, docs/calibration/j80-polar.md
  - approach: Find why the beat heading sits ~36.4° off the true wind at TWS 10 (~3–4° higher than the real boat). Compare leeway, keel side force and sail side force at the beat with Python-VPP and the certificate, and test the course search's VMG optimum, at TWS 6/10/16. Write the diagnosis, the candidate fixes and their expected polar impact into a "Beat pointing" section of j80-polar.md. Change no model term: the PM then logs the choice under `# Open questions`, sets `Needs: response`, and a fix task is inserted once the user answers.
  - verify: j80-polar.md's "Beat pointing" section attributes the gap, with measured leeway and side-force numbers against the references at all three wind speeds; `ctest --preset dev` passes.
  - size: L
- [ ] M14.P2.T3 — AWA-scheduled sail force through a tack
  - files: core/src/sails.cpp, core/src/harness/tack.cpp, core/tests/test_j80_tack.cpp, docs/calibration/tack-targets.md
  - approach: Replace the first-order sail-force lag everywhere (not only in manoeuvres) with Masuyama 2008's AWA-scheduled stage model (luffing, backing, filling stages keyed on AWA and its rate), parameters in the sail data, so side force crosses zero 0.2–0.5 s after head-to-wind and low thrust lasts 1.9–2.6 s at TWS 10.
  - verify: `ctest --preset release -L slow -R j80_tack` passes with those two timing gates added; doctest: in steady sailing the stage model's force equals the static force; `ctest --preset release -L slow -R j80_polar` still passes.
  - size: L
- [ ] M14.P2.T4 — Re-run polar and tack targets
  - files: data/boats/j80/sim_polar.csv, docs/calibration/j80-polar.md, docs/calibration/tack-targets.md
  - approach: Re-run `sailsim polar`, `compare_polar.py` and `sailsim tack` at TWS 6/10/16; re-trim if the polar moved; record TWS 6/16 results against their assumed bands, stating the bands' basis, without gating on them.
  - verify: `ctest --preset release -L slow` passes; tack duration at TWS 10 within 6–10 s.
  - size: M

- [ ] M14.P2.T5 — Re-measure waves.md
  - files: docs/calibration/waves.md
  - approach: Re-run the head-sea, following-sea, motion and Hs 3 m stability measurements with M15 - Wave Physics Polish's out-of-sample scoring and STW column, on the M13 - Hull Hydrodynamics Refinement hull and this milestone's foils. Update the results, and strike from "Recommended C++ changes" what M13, M14 and M15 did.
  - verify: `ctest --preset release -L slow` passes; waves.md dated and updated.
  - size: M

**Verification gate:** `ctest --preset dev` and `ctest --preset release -L slow` pass; polar within 5%; tack timing gates at TWS 10 met; the "Beat pointing" diagnosis recorded and the user's chosen fix, if any, landed; flat-water strip foils match the single-foil forces; the Release `bench_budget` tests still pass; user UAT: rudder ventilates and the boat broaches plausibly when over-pressed in waves.
