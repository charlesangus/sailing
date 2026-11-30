# J/80 in waves: head-sea speed loss, surfing and motions

Overall: **PASS, with known issues.**

- **Head seas.** Close-hauled at TWS 16 in Hs 1 m head seas (Tp 4.25 s), the crewed boat loses **7.9 to 11.4%** of its flat-water speed over three seeds. The documented range is 5 to 20% (low confidence). VMG loss is 14 to 21%. The heading pilot alone, with no search or re-trim, loses 14.8% on seed 1. The frozen-trim pass still loses 52 to 56%. That is an artefact of how it steers, explained under "Why the frozen pass spirals".
- **Following seas.** Running in Hs 2.5 m, Tp 6.5 s, mean speed is 11 to 16% above flat water. Peaks reach **12.0 to 17.7 kn**, 1.9 to 2.8 times the 6.3 kn hull speed, and pitch peaks stay at 12 to 19 deg with no pitchpole. The first draft of this note had 89 deg pitch on every running point.
- **Motions.** On the Hs 3 m, Tp 7 s beam reach at TWS 20, pitch rms is 4.0 to 4.7 deg, about 1.1 to 1.5 times a linear estimate. Pitch peaks are 18 to 32 deg, about twice the linear 10-minute peak. Heel rms is 13 to 18 deg. The remaining issues are listed under "Diagnosis".
- No dossier number was changed.

## Method

`sailsim polar`, the Release build at `build/bench/cli/sailsim`, first finds the best trim in flat water. In a sea it then sails the point twice. Both passes start from the flat-water settled state and use a JONSWAP wind sea with gamma 3.3 and cos-2s spreading (s = 10). `--wave-dir 0`, the default, puts the waves and the wind on the same side: head seas close-hauled, following seas running.

- **Frozen pass** (`bsp_avg_kn` ... `pitch_max_deg`): the flat-water trim is kept, and the autopilot holds the course TWA, measured to the track through the water.
- **Crewed pass** (`wave_*`): the autopilot steers the heading TWA, starting from the flat-water settled heading.
  - On `--beat` it tries heading offsets of -4, +4, +8 and +12 deg, and on `--run` offsets of -8, -4, +4 and +8 deg. Each try is sailed for 30 s, then averaged over 60 s, and the best mean VMG is kept.
  - Mainsheet, jib sheet and traveler are then re-trimmed by coordinate steps, up to 10 runs of the same length.
  - The result is sailed for a 30 s warm-up and `--avg-time` of averaging.
  - A `--twa` point keeps its heading and, with `--retrim-evals 0`, its flat-water trim.

Speeds are world-horizontal (`hypot(vx, vy)` of the world velocity). In waves they include the orbital velocity the boat is carried by, so a peak can be up to the surface orbital speed above the speed through the water. That orbital speed is about 1.2 m/s (2.3 kn) at Hs 2.5 m, Tp 6.5 s. The orbital velocity averages out of the means. Loss % = (wave mean - flat) / flat, for BSP and for VMG. Pitch rms and heel rms are taken about the window means. Pitch max is the largest absolute pitch, bow up or down.

```
sailsim polar --boat data/boats/j80 --tws 16 --beat --hs 1 --tp 4.25 --wave-seed {1,2,3}
sailsim polar --boat data/boats/j80 --tws 16 --beat --hs 1 --tp 4.25 --wave-seed 1 --no-course-search --retrim-evals 0
sailsim polar --boat data/boats/j80 --tws {16,20} --run --hs 2.5 --tp 6.5 --avg-time 300 --wave-seed {1,2}
sailsim polar --boat data/boats/j80 --tws 20 --twa 90 --hs 3 --tp 7 --avg-time 600 --retrim-evals 0 --wave-seed {1,2}
```

Every point ran on 1 thread. The crewed beat took 1500 s simulated and about 470 s wall, on top of about 490 s for the flat beat search. The crewed run took 1500 to 1590 s simulated and about 490 s wall.

**Choice of sea state.** The boat's own spectrum code (`core/include/sail/ocean/spectrum.hpp`, the CEM fetch-limited relations) gives Tp 4.84 s for Hs 1 m at 16 kn, so Tp 4.25 s is a slightly short, steep chop. Hs 1 m is close to the fully developed sea for 16 kn, which is Hs 1.68 m by the same relations. Hs 2.5 m at TWS 16 and Hs 3 m at TWS 20 are heavier than a 16 to 20 kn wind sea grows to, so they stand for a sea left over from stronger wind.

**Hull speed.** 1.34 * sqrt(LWL ft):

- At the measurement LWL of 6.71 m (22.0 ft), **6.29 kn**.
- At the sailing-condition LWL of 7.15 m (`hull_hydro.json` conditions.sailing), 6.49 kn.

The flat-water run optimum already sails 6.20 kn at TWS 16 and 6.94 kn at TWS 20.

## Sources and target ranges

| Id | Source | Used for | Confidence |
|---|---|---|---|
| W1 | Gerritsma J., Beukelman W., "Analysis of the resistance increase in waves of a fast cargo ship", International Shipbuilding Progress 19 (1972) | The relative-motion (radiated-energy) basis of added resistance and the coefficient sigma_aw = R_aw / (rho g zeta_a^2 B^2 / L). Added resistance grows with the motion of the hull relative to the water and falls toward zero once the waves are long against the hull (λ/L well above 2 to 3) | high for the method; no yacht numbers taken from it |
| W2 | The Delft Systematic Yacht Hull Series added-resistance-in-waves tests (Gerritsma, Keuning and co-workers, TU Delft, reported at the HISWA and Chesapeake symposia from the late 1980s) | Qualitative only: yacht hulls show the same added-resistance peak as ships near λ/L of about 1 to 1.5, near pitch resonance, a few to about 8 in sigma_aw, falling below about 1 by λ/L 3. The papers were not re-read for this note, so these numbers are recalled, not read from a table | low (citation from memory, not verified) |
| W3 | ORC VPP Documentation 2023 (already a dossier source) | Its upwind prediction includes a wave added-resistance term tied to wind speed. The form and size were not checked for this note | low |
| W4 | Fossen T.I., Handbook of Marine Craft Hydrodynamics and Motion Control (2011) (already a dossier source) | The relative-velocity form of the added-mass Coriolis and Munk terms in a current, M_A nu_r' + C_A(nu_r) nu_r, now used by the integrator | high |
| W5 | Newman J.N., Marine Hydrodynamics (1977) (already a dossier source) | The Munk moment of a slender body, -(A33 - A11) u w in pitch | high |
| W6 | The dossier itself: `sailsim tow` resistance at 19 deg heel and 4 deg leeway | The slope of the resistance curve near the beat speed: 296 N at 5.5 kn and 425 N at 6.0 kn, so R grows as V^4.2 | high (the sim's own) |

**Target, head-sea speed loss (close-hauled, TWS 16, Hs 1 m, Tp 4 to 5 s, an 8 m boat): 5 to 20%.** Confidence: low. No published speed-loss measurement was found for a J/80 or a similar 8 m boat. The basis is:

- (a) The added resistance in moderate head seas is taken to be of order 20 to 60% of the calm-water resistance at Fn 0.35 (W1, W2, order of magnitude only).
- (b) Because R grows as V^4.2 near 5.5 to 6 kn (W6), that added resistance costs about 4 to 12% of speed before any loss of drive. Pitching and the wave-driven heel also cost sail drive, which takes the upper end to about 20%.
- (c) The usual racing experience is that a well-sailed boat loses 0.5 to 1 kn of 6 kn upwind in a short steep chop, 8 to 17%. This is anecdotal.

The range is a speed-loss range for a boat sailed as a crew would sail it. VMG loss is reported but has no target.

**Running target:** surfing bursts above the 6.29 kn hull speed, mean speed at or above the flat-water value, and no pitchpole. Pitch should stay within about the linear 10-minute peak (see "Motion plausibility").

**Regular-wave added resistance:** sigma_aw inside the W2 band, a few to about 8 at its peak near λ/L 1 to 1.5 and below about 1 by λ/L 3. The test asserts a wider band because the W2 numbers are recalled (section 4).

## 1. Head-sea speed loss, close-hauled at TWS 16

The flat-water beat is TWA 38.25 deg (course), heading TWA 34.07 deg, BSP 5.725 kn, VMG 4.493 kn, heel 19.1 deg and leeway 4.2 deg. Trim: mainsheet 0.951, traveler -0.44, jib sheet 0.983. The sea is Hs 1 m, Tp 4.25 s, wave-dir 0, so the waves come about 34 deg off the bow.

### Crewed

| Seed | Heading TWA deg (offset) | Course TWA deg | BSP kn (mean / max) | BSP loss % | VMG kn | VMG loss % | Pitch rms / max deg | Heel rms deg | Main / trav / jib |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 34.07 (0) | 40.57 | 5.071 / 6.16 | **-11.4** | 3.850 | -14.3 | 3.27 / 10.70 | 4.42 | 0.976 / -0.44 / 0.983 |
| 2 | 42.07 (+8) | 48.04 | 5.274 / 6.29 | **-7.9** | 3.535 | -21.3 | 3.22 / 9.90 | 4.71 | 0.951 / -0.34 / 0.983 |
| 3 | 38.07 (+4) | 43.86 | 5.252 / 6.21 | **-8.3** | 3.784 | -15.8 | 3.23 / 10.63 | 5.32 | 0.976 / -0.44 / 0.983 |
| mean | | | 5.199 | **-9.2** | 3.723 | -17.1 | 3.24 / 10.41 | 4.82 | |

Result: **pass**. All three seeds are inside the 5 to 20% range. Before the water-relative rigid body, the pitch Munk correction and the depth-decayed wave pressure, the same runs lost 14.1, 13.9 and 17.7% of BSP and 28.1, 22.4 and 21.5% of VMG. Leeway in waves is about 6 deg against 4.2 deg in flat water (course minus heading TWA). That makes up part of the VMG loss on top of the speed loss.

### Frozen, and the pilot alone

| Seed | Pass | Heading TWA deg | BSP kn (mean / max) | BSP loss % | Pitch rms / max deg | Heel rms deg |
|---|---|---|---|---|---|---|
| 1 | frozen (course TWA 38.25 held) | (pilot-chosen) | 2.528 / 4.41 | -55.8 | 3.13 / 10.16 | 3.47 |
| 2 | frozen | | 2.754 / 4.64 | -51.9 | 3.61 / 11.52 | 4.04 |
| 3 | frozen | | 2.760 / 4.31 | -51.8 | 3.53 / 10.50 | 2.87 |
| 1 | heading TWA 34.07 held, no search, flat trim (course TWA 41.17) | 34.07 | 4.877 / 5.98 | -14.8 | 3.34 / 11.34 | 3.95 |

### Why the frozen pass spirals, and why the crewed pass is scored

The frozen pass holds the course TWA, the angle from the true wind to the track through the water. In waves the boat slows a little, and its leeway grows. The keel and rudder lift scales with speed squared, but the side force they must carry stays the same, so a slower boat needs a larger leeway angle. To keep the track angle, the autopilot then has to point the heading higher, which costs more drive and more speed and adds still more leeway. Close-hauled, the loop has no floor: the boat ends up pinched and slow, at 2.5 to 2.8 kn.

A crew steers by the heading and the telltales, not by the track. Seed 1 shows the difference with everything else held equal:

- The crewed pass kept the flat-water heading (offset 0) and changed only the mainsheet by one step, and lost 11.4%.
- The heading pilot alone, on the flat trim with no search, lost 14.8% (VMG 3.676 kn, -18.2%). Its course TWA settled at 41.17 deg because the extra leeway was simply accepted.

So about 40 of the 52 to 56 points of frozen loss come from the steering loop, not the sea. The frozen columns are kept because, with the flat trim fixed, they show the wave loads acting alone. Read close-hauled, they are not a speed loss.

**Caveat on the scored window.** The scored window uses the same sea the course search and re-trim were tuned on:

- Every crewed run starts from the same flat-water settled state, at the same time, in the same seeded sea.
- So each 60 s search or re-trim window covers the same waves as the first 60 s of the 120 s scored window.
- The choice of offset and trim is therefore fitted in part to the waves it is then scored on, which biases the crewed loss optimistic.

The untuned heading-pilot run puts a bound on the bias. On seed 1 it loses 14.8% with nothing fitted to the sea, against 11.4% after one fitted mainsheet step, so in-sample tuning is worth up to about 3 points there. Seeds 2 and 3 footed off by 8 and 4 deg, which raised BSP and lowered VMG against seed 1. That is consistent with the search chasing a 60 s window more than a true optimum. A clean measure would score on a different seed or a later window than the one tuned on, which is a C++ change (see below). The untuned 14.8% is also inside the range, so the pass does not depend on the bias.

## 2. Running in following seas, Hs 2.5 m, Tp 6.5 s, 300 s averages

The `--run` optimum is TWA 178.0 deg at TWS 16 and 177.1 deg at TWS 20. The crewed course search kept offset 0 on every point, since a downwind offset of +4 or +8 deg would put the boat by the lee.

| Seed | TWS kn | Flat BSP kn | Pass | BSP kn (mean / max) | Mean vs flat % | Max / hull speed | Pitch rms / max deg | Heel rms deg |
|---|---|---|---|---|---|---|---|---|
| 1 | 16 | 6.204 | frozen | 6.883 / 11.92 | +10.9 | 1.90 | 4.04 / 13.94 | 5.02 |
| 1 | 16 | 6.204 | crewed | 6.876 / 11.96 | +10.8 | 1.90 | 3.97 / 14.31 | 4.57 |
| 2 | 16 | 6.204 | frozen | 6.980 / 12.02 | +12.5 | 1.91 | 4.07 / 12.37 | 4.93 |
| 2 | 16 | 6.204 | crewed | 7.034 / 13.38 | +13.4 | 2.13 | 4.26 / 14.67 | 4.77 |
| 1 | 20 | 6.941 | frozen | 7.915 / 13.73 | +14.0 | 2.18 | 4.39 / 15.15 | 5.09 |
| 1 | 20 | 6.941 | crewed | 7.756 / 14.84 | +11.7 | 2.36 | 4.55 / 15.29 | 4.86 |
| 2 | 20 | 6.941 | frozen | 7.985 / 17.73 | +15.1 | 2.82 | 4.48 / 19.42 | 4.85 |
| 2 | 20 | 6.941 | crewed | 8.030 / 17.61 | +15.7 | 2.80 | 4.40 / 18.28 | 4.36 |

Result: **pass**.

- Every point surfs: peaks of 11.9 to 17.7 kn against the 6.29 kn hull speed. Even after taking off the 2.3 kn surface orbital speed, the peaks are 9.6 to 15.4 kn through the water.
- Mean speed is 11 to 16% above flat water.
- Pitch stays at 4.0 to 4.6 deg rms with peaks of 12 to 19 deg, so there is no pitchpole. The first draft had 89 deg peaks on every running point, and the water-relative Munk and Coriolis terms and the pitch Munk correction removed them.
- The re-trim kept the flat-water trim on three of the four points. On seed 1 at TWS 20 it sheeted the main and jib in by 0.10 and 0.05. Crewed and frozen means agree within 2.3%.

The 17.7 kn seed 2 TWS 20 peak is 90% of the 19.7 kn celerity of the peak wave. That is high for a non-planing 8 m boat under main and jib, and it is the least credible number here. The speed is world-horizontal, so it includes the orbital speed, and a short burst on the steepest crest of a 300 s window is plausible for this seed. It is still worth tracking once a through-water speed is logged (see below).

## 3. Motion plausibility

### Beam reach, TWS 20, TWA 90, Hs 3 m, Tp 7 s, 600 s averages

The flat-water point is BSP 7.579 kn, heading TWA 89.1 deg. The crewed pass here is the heading pilot on the flat trim (`--retrim-evals 0`; a `--twa` point has no course search).

| Seed | Pass | Course TWA deg | BSP kn (mean / max) | Mean vs flat % | Pitch rms / max deg | Heel rms deg |
|---|---|---|---|---|---|---|
| 1 | frozen | 90.0 | 5.853 / 10.91 | -22.8 | 4.32 / 24.27 | 14.38 |
| 1 | heading pilot | 99.2 | 5.970 / 13.21 | -21.2 | 4.73 / 31.94 | 17.66 |
| 2 | frozen | 90.0 | 6.102 / 13.12 | -19.5 | 3.96 / 17.89 | 13.25 |
| 2 | heading pilot | 96.5 | 6.124 / 13.49 | -19.2 | 4.33 / 22.46 | 18.44 |

On the heading pilot, the course TWA falls 7 to 10 deg to leeward of the heading. That is more than flat-water leeway: the beam sea drifts the boat bodily downwind.

### Linear reference

The reference is an uncoupled single-degree-of-freedom model for pitch and for roll, with no diffraction, no heave coupling and no Smith effect, so it overstates the response a little. Its parts:

- **Excitation.** Froude-Krylov over a uniform waterplane: a slope of k cos(mu) zeta for pitch, filtered by the hull length as 3 (sin κ - κ cos κ) / κ^3 with κ = k cos(mu) LWL / 2, and the same for roll in sin(mu) over BWL.
- **Response.** A single-degree-of-freedom response at the encounter frequency.
- **Pitch.** Natural period 1.48 s, from k55 = 2.30e5 N*m/rad and Iyy plus added inertia of about 12800 kg*m^2 (measurement LWL 6.71 m and BWL 1.88 m). zeta 0.15 to 0.3.
- **Roll.** Natural period 2.5 to 3.0 s, assumed from the roughly 17 kN*m/rad stiffness implied by the 300 N*m righting moment at 1 deg of `particulars.json` and an estimated roll inertia. zeta 0.1 to 0.3. The sails' aerodynamic roll damping is left out, so the roll figures are upper estimates, at low confidence.
- **Sea.** The same JONSWAP spectrum and spreading as the sim, waves up to k = 1.57 rad/m.
- **Peak.** 10-minute peak = rms * sqrt(2 ln(600 / Tz)), with Tz the mean encounter zero-crossing period.

The model was not taken from any source. It reproduces the first draft's model, corrected to use a length-filtered slope. This version gives 5.0 deg rms running, where the first draft's estimate gave 7 deg. Its spectral cutoff and heading were the same, and the cause of the difference was not traced, so the running reference carries roughly that spread.

| Sea | Heading | Linear pitch rms / 10-min peak deg | Sim pitch rms / max deg | Linear roll rms / 10-min peak deg | Sim heel rms deg |
|---|---|---|---|---|---|
| Hs 1, Tp 4.25 | beat, about 34 deg off the bow | 4.3 to 6.0 / 15 to 20 | 3.2 to 3.6 / 10 to 12 | 3.4 to 7.5 / 11 to 25 | 2.9 to 5.3 |
| Hs 2.5, Tp 6.5 | run, about 2 to 3 deg off the stern | 5.0 / 15 | 4.0 to 4.6 / 12 to 19 | 3.8 to 4.0 / 11 to 12 | 4.4 to 5.1 |
| Hs 3, Tp 7 | beam | 3.2 to 3.8 / 10 to 13 | 4.0 to 4.7 / 18 to 32 | 8.6 to 14.3 / 28 to 47 | 13 to 18 |
| Hs 3, Tp 8.9 (the stability test's sea) | 70 deg off the bow | 2.7 to 3.4 / 9 to 11 | not run | 5.3 to 9.0 / 17 to 30 | not run |

Reading:

- **Upwind.** Pitch sits a little under the linear estimate, as expected for a model with no diffraction or Smith effect. Heel rms is low because the crew and the sails damp roll, which the model leaves out.
- **Running.** Pitch rms is 0.8 to 0.9 of linear and the peaks are inside the linear 10-minute peak. Heel rms is about linear.
- **Beam reach.**
  - Pitch rms is 1.1 to 1.5 times linear, but the peaks are 1.4 to 3 times the linear peak, so the extreme pitch is nonlinear. The likely causes are the hull leaving the water on crests and slamming back, and the heave damping problem below.
  - Heel rms is inside the wide linear band, toward its top end.
  - The heading pilot, which lets the course wander 7 to 10 deg to leeward, raises both pitch peaks and heel rms over the frozen pass.

### Diagnosis

1. **The pitchpole is fixed.** Solving the added-mass Coriolis on the water-relative velocity removed the Munk pitch moment and the -A33 q w surge force that came only from riding the orbital motion (W4). The pitch Munk correction of 0.5 halves the flat-water (A33 - A11) u^2 negative pitch stiffness (W5). Running pitch peaks went from 89 deg to 12 to 19 deg.
2. **The head-sea collapse was mostly the frozen steering loop.** The crewed and heading-pilot passes show it. The remaining 8 to 11% crewed loss is in range. The crewed loss fell 3 to 10 points after the rigid-body and wave-pressure changes. This note did not split that gain between the two. The first draft's direction signature, a gain from astern and a loss even in a long swell, was not re-run.
3. **DampingModule heave damping acts while airborne.** It damps the CG's vertical velocity against the surface whatever the immersion, so a hull that leaves a crest is held back from falling into the trough. That is a plausible part of the 2 to 3 times linear pitch peaks on the reach. The damping should scale with the immersed fraction, from the hydrostatics result.
4. **The roll Munk moment is uncorrected.** The pitch Munk moment now has a 0.5 correction and yaw has its own, but roll still carries the full ideal-fluid (A33 - A22) v w term. In a beam sea v and w are both orbital-driven, so it is a candidate for the high heel rms on the reach. Confidence is low, since the linear roll band is itself wide.
5. **"z - local surface" is not a meaningful metric.**
   - The surface sampled at the CG includes components shorter than two waterlines (λ < 13.4 m), which the hull spans and averages, and which do not show in its motion. In Hs 3 m they carry 0.45 m of the significant height at Tp 7 s and 0.28 m at the stability test's 8.9 s (from the JONSWAP tail).
   - It also includes the heave lag.
   - A better measure is the immersion ratio (displaced volume over the sailing displacement) with the fraction of time under, say, 0.1, or the CG height over the waterplane-averaged surface.

### The slow stability test

`slow.wave_loads_slow: ten minutes reaching at Hs 3 m stay finite and bounded` (`core/tests/test_wave_loads.cpp`) sails 10 minutes with fixed sheets and no autopilot. Its sea is grown from a 12 m/s wind and overridden to Hs 3 m, giving Tp about 8.9 s by the CEM relations. The sea comes from 200 deg, 20 deg off a 10 kn wind from 180 deg. It bounds pitch below 50 deg and |z - surface| below 3 m. This note did not run that test case. Running it was outside this task's limits, so the test's own current numbers are not known here.

From the polar runs above:

- The steered Hs 3 m, Tp 7 s reach, which is steeper than the test's sea, now peaks at 18 to 32 deg pitch.
- The linear 10-minute peak for the test's own sea is 9 to 11 deg.

Recommended bounds, to be confirmed by running the test once before tightening:

- `max_pitch < 35 deg`, in place of 50. That leaves margin over the 32 deg worst steered peak in a steeper sea. A free-drifting boat may sit at a worse heading, so if the test prints more than about 30 deg, the bound should stay at 40.
- `max_offset`: replace |z - surface| with an immersion bound. Use the immersion ratio at the hydrostatics result between 0.1 and 3 at all times, with the fraction of steps under 0.1 below 5%. If the metric is kept, read the test's printed value before tightening it below 3 m. The value mostly measures the short waves under the CG, so it tests the sea more than the boat.
- `max_heel < 45 deg`, in place of 60. The reach heel rms of 13 to 18 deg with a Rayleigh 10-minute factor of about 3.3 gives 45 to 60 deg in the worst case. So 45 deg is achievable only if the test prints less than about 40. Otherwise keep 60 until the roll Munk term is corrected.
- Steering the test with the autopilot at a fixed heading would make its sea direction known and the bounds meaningful.

## 4. Regular-wave added resistance

`wave_hydro_slow: added resistance in regular head waves sits in the small-yacht range` (`core/tests/test_wave_hydrostatics.cpp`) tows the hull at 5 kn (Fn 0.317 on the 6.71 m LWL) in regular head waves of steepness H/λ = 1/50, at amplitude λ/100. It reports sigma_aw = R_aw / (rho g zeta_a^2 BWL^2 / LWL) (W1).

| λ/L | sigma_aw (sim) | Recalled DSYHS band (W2), low confidence | Asserted band |
|---|---|---|---|
| 1.0 | 1.78 | a few to about 8 (peak region) | 0.5 to 12 |
| 1.5 | 4.94 | a few to about 8 (peak region) | 0.5 to 12 |
| 2.0 | 1.90 | falling between the two (not recalled as a number) | 0 to 10 |
| 3.0 | 0.78 | below about 1 | -0.5 to 5 |
| 4.0 | 0.56 | below about 1 | -0.5 to 4 |

The sim's shape is right: a peak at λ/L 1.5 near pitch resonance, falling below 1 by λ/L 3. The values sit inside the recalled band. λ/L 1.0 is at the low end, as expected, since the Froude-Krylov model has no diffraction, and diffraction carries most of the short-wave added resistance. The band is recalled, not read from a DSYHS table, so the agreement is low confidence. The asserted band is wider for that reason.

## Recommended C++ changes (not made)

1. **Immersion-weighted heave and pitch damping.** In `DampingModule`, scale the heave (and pitch) damping by the immersed fraction from the hydrostatics result, so the hull is not damped while airborne. Why: the extreme pitch on the reach is 2 to 3 times the linear peak while the rms is near linear, which points at the crest exits.
2. **A roll Munk correction like the pitch one.** Leave out a dossier fraction of the (A33 - A22) v w roll moment on the water-relative velocity, with its paired Coriolis forces, in the integrator, from a new `hull_forces.json` entry with a source and a confidence. Why: heel rms on the beam reach is at the top of the linear band, and in beam seas the full ideal-fluid term is driven by the orbital sway and heave.
3. **Score the crewed pass out of sample.** In `cli/cmd_polar.cpp`, sail the final crewed window from a later start time, or a different `--wave-seed`, than the search and re-trim windows. Why: the scored window now overlaps the tuned window, which biases the crewed loss optimistic.
4. **A through-water speed column in waves.** Average and peak the speed relative to the local orbital current at the CG, alongside the world-horizontal speed. Why: the surfing peaks include up to 2.3 kn of orbital speed, and the 17.7 kn burst cannot be told from the carried speed without it.
5. **The stability test.** In `core/tests/test_wave_loads.cpp`, replace `max |z - surface|` with an immersion-ratio bound and steer with the autopilot, then tighten as recommended above.

## Data changes

None. Every number in `data/boats/j80/` is unchanged. The head-sea loss is inside its range, the running points surf without pitchpoling, and the remaining reach-motion excess points at damping while airborne and the roll Munk term in C++. Tuning `damping.json` would hide those, not fix them.
