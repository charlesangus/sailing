# M15 - Wave Physics Polish

Cut the ocean's physics cost from ~8% to under ~5% of a core, make the crewed wave polar score
out of sample, report speed through the water, and settle whether per-component depth decay
is worth having. It runs right after M8 - FFT Ocean and Waves, ahead of M13 - Hull Hydrodynamics
Refinement and M14 - Appendage and Sail Fidelity, so their new hull and foil strip samplers
build on the batched query.

## Scope

**In:**
- Batched height queries in `compute_hydrostatics`, culling of deeply submerged vertices, a tighter ocean budget test.
- Out-of-sample crewed wave-polar scoring and a speed-through-water column.
- A measured decision on per-component depth decay of wave pressure and orbital velocity.

**Out:**
- Hull and appendage force models (M13 - Hull Hydrodynamics Refinement, M14 - Appendage and Sail Fidelity).
- The final waves.md re-measure after the hull and foil changes (M14 - Appendage and Sail Fidelity).
- GPU-side ocean changes; the physics never reads GPU data.

**Edge cases:**
- Culling must never skip a vertex the crest can reach: the bound uses the field's maximum crest height plus margin.

## Decisions

- 2026-11-30 — Ocean budget tightened to 5% of a core (1 ms per 50 Hz interval), leaving headroom for the hull and foil strip samplers.
- 2026-11-30 — Runs before M13 - Hull Hydrodynamics Refinement and M14 - Appendage and Sail Fidelity, so their samplers use the batched query; the final waves.md re-measure moves to M14.

## Phase 15.1: Cost

- [ ] M15.P1.T1 — Batched water-height query
  - files: core/include/sail/hydrostatics.hpp, core/src/hydrostatics.cpp, core/include/sail/ocean/heightfield.hpp, core/src/ocean/heightfield.cpp, core/tests/test_heightfield.cpp
  - approach: Add a span-based `heights`/`heights_and_pressure` to `WaterSurface` with a default per-point loop, override it in `OceanHeightfield` to amortise lookups across points, and call it from `compute_hydrostatics` instead of the per-vertex lambda. M13 - Hull Hydrodynamics Refinement's strip sections and M14 - Appendage and Sail Fidelity's foil strips will sample through it.
  - verify: doctest: batched results equal per-point results bit-for-bit; `bench_budget` ocean test still passes (Release).
  - size: M
- [ ] M15.P1.T2 — Cull deeply submerged vertices
  - files: core/src/hydrostatics.cpp, core/src/ocean/heightfield.cpp, core/tests/test_heightfield.cpp
  - approach: Per mesh, skip surface sampling for vertices whose world z is below the field's maximum trough depth minus margin (they are known submerged); use a per-mesh bounding test against the maximum crest height to skip the appendage mesh entirely when it is wholly below. Tighten the ocean budget test from 2 ms to 1 ms per 50 Hz interval (~5% of a core).
  - verify: doctest: hydrostatic force and moment with culling equal the unculled values within 1e-9 relative at Hs 3 m; `ctest --preset release -R bench_budget` passes at the new budget.
  - size: M

## Phase 15.2: Wave polar

- [ ] M15.P2.T1 — Out-of-sample crewed scoring
  - files: cli/cmd_polar.cpp, core/tests/test_harness.cpp
  - approach: In `sail_crewed`, score the final wave result on a seed and window different from those the course search and re-trim used (new `--score-seed`, default derived from the run seed), so tuning can't fit the noise.
  - verify: running the crewed pass twice with different score seeds reports scores whose spread is stated in waves.md; a unit test checks the scoring seed differs from the search seed.
  - size: M
- [ ] M15.P2.T2 — Speed-through-water column
  - files: cli/cmd_polar.cpp, docs/calibration/waves.md
  - approach: Add `stw_avg_kn` (and `wave_stw_avg_kn` in the crewed pass): boat velocity minus the water's orbital velocity sampled at the hull's centre of lateral resistance, averaged like `bsp_avg_kn`.
  - verify: in flat water `stw_avg_kn` equals `bsp_avg_kn`; in following seas it is below `bsp_avg_kn` when surfing.
  - size: M

## Phase 15.3: Depth decay

- [ ] M15.P3.T1 — Measure per-cascade vs per-component depth decay
  - files: tools/ocean/depth_decay_check.py, core/src/ocean/heightfield.cpp, docs/calibration/waves.md
  - approach: For each cascade, compute the error of the single `decay_k` against a per-component reference (sum over spectrum components with their own exp(kz)) at keel-tip and rudder depths. If the error exceeds 10% for the force-carrying range, implement a per-cascade split into a few k-bands; otherwise record the measurement and keep per-cascade.
  - verify: waves.md records the error table and decision; if implemented, `ctest --preset dev -R wave` passes and the budget test still passes.
  - size: L
**Verification gate:** `ctest --preset dev` and `ctest --preset release -L slow` pass; ocean physics under 1 ms per 50 Hz interval (5% of a core) in the Release budget test; waves.md records the out-of-sample score spread, the STW column and the depth-decay decision.
