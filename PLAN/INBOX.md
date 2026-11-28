## Pending

### 2026-11-27T17:30:00Z — change-request
- refs: M2
- New milestone, suggested name "Hull Form Stability Fix". The morphed J/80 hull (data/boats/j80/hull_physics.obj, from tools/hull/morph.py, DSYHS model 61) is about 13% too stiff at small heel: with the certificate's measured VCG (VCGM −0.076 m, below the flotation plane) its RM at 1° is 300 N·m against the certificate's 264.8 N·m. The waterplane area already matches the certificate (8.767 vs 8.771 m²), so the excess is waterplane transverse inertia — the morph's BWL/flare distribution. M3 - Rigid Body and Hydrostatics keeps the physical VCG at VCGM and accepts the ~13% excess stiffness (user decision). Goal: reshape the morph (e.g. a narrower waterline toward the ends at constant area, or a different parent) so the mesh reproduces RM at 1° within 5% at VCGM, then tighten the M3 RM regression back to ±5% and re-run the Python-VPP polar and any sail calibration done against the stiffer hull. Depends on M3.

### 2026-11-28T01:00:00Z — change-request
- refs: none
- New work for M4 - Hull Resistance and Foils' follow-up (or a later milestone): compute the ORC VPP 2023 documented hull lengths and coefficients in tools/hull — LSM1/LSM4/LSM6 (depth-attenuated sectional-area second moments, eqs. 4.11/4.12, l=2, t=0.25, a=10) and the dynamic L of Table 6.1, effective B/T (eqs. 4.13–4.15), and heeled wetted area/BTR/LVR tables — and write them as the optional `orc` fields in data/boats/j80/hull_hydro.json that the `orc` hull resistance model already reads when present. The Appendix B neural-network residuary half stays out unless its output scaling (`CALC_CFxP_FN_Fz_LPP22t105c`) can be resolved. Re-run the hull resistance tests and the Python-VPP comparison afterwards.

### 2026-11-28T02:30:00Z — change-request
- refs: none
- Follow-up from M4 - Hull Resistance and Foils (M4.P1.T3 kept added mass constant): `strip_added_mass` gives a constant diagonal in the body frame, so the large heave added mass (~15× sway) tilts with the hull. At 30° heel the sideways effective mass is ~47% too high (3361 kg vs 2288 kg) and leeway adds a spurious ~1.6 kN·m pitch moment (~0.4° trim). This matters for transients (leeway build-up after a tack). Fix sketched in the `strip_added_mass` header comment: define added mass in the heel-free frame from a heel table built from the mesh at load, carry momentum across updates, and add the ½νᵀ(∂M/∂q)ν force. Worth doing before or with M7 - Wind Field and Tacking, whose tack-timing targets depend on these transients.

### 2026-11-28T04:00:00Z — change-request
- refs: none
- Follow-up from M4 - Hull Resistance and Foils: `sailsim turn --speed 7 --tiller 1` never reaches a steady circle (180 s run, 13 revolutions): diameter holds at ~11.7–12.0 m but speed, yaw rate and heel cycle persistently (heel swinging to ~33°), a roll–yaw limit cycle rather than slow settling. The harness is artificial at that point (constant thrust at the CG, no sails, 35° rudder), and the 5 kn acceptance turn is steady. Investigate the cause when sails exist — most usefully in M7 - Wind Field and Tacking, whose manoeuvres exercise high-speed, high-heel turns — and decide whether it is physical (broach-like) or a model artefact (e.g. rudder stall/ventilation absent, roll damping at speed, the quasi-steady foil model).

- [ ] 2026-11-28 (M6 UAT round 1, for /cat-plan) Stalled-sail force model: over-sheeting now loses speed (heel-yaw + 9/8 deg stall widths, fb8567a) but heel and weather helm fall instead of rising, because the flat-plate blend shrinks the total force rather than rotating it sideways. A post-stall model that keeps normal force would fix it.
- [ ] 2026-11-28 (M6 UAT round 1, for M7) Heel yaw term (C=0.12, sin heel) rounds the boat up head-to-wind in a cleated 10->14 kn step gust on the beat (39 deg heel, rudder pinned). Revisit with real gusts in M7; option: cap the heel dependence (sin 2phi/2 or tanh).
- [ ] 2026-11-28 (M6 UAT, deferred) Heave added mass heave_scale 1.0 gives a 1.70 s heave period vs ~1.25 s expected; lower to ~0.4-0.5 before waves.
