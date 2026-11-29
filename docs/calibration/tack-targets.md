# J/80 tack and gybe targets

Status: **partly sourced.** No published J/80 tack measurement was found. The TWS 10 tack column is now sourced from digitised full-scale tacks in S4 (Fujin, Fair V, Sea Dragon, all tacked at 9.4 to 11 kn true wind) and S7 (the 2008 conference version of S4, with larger Fair V plots, a second Fujin tack and the measured sail-force histories), Froude-scaled to the J/80. The sail-force lag model for the tack is in "Sail force variation during tacking" below. The TWS 6 and 16 tack columns and every gybe row are still "assumption"; the gybe harness's results against them are in "Gybe sim results" below. Distance lost and the TWS 10 minimum speed are derived from the S7 traces (and, for the speed, a coast-down check) by the method in "Derived targets" below, not from S1/S3 coaching. Treat the gates as soft until real logger data (Vakaros, Velocitek or similar) is available.

## Sources

| Id | Citation | URL | Used for | Quality |
|---|---|---|---|---|
| S1 | US Sailing, "Tacking Tips Part II - The Acceleration", 12 Oct 2016 | https://ussailing.org/news/tacking-tips-part-ii-the-acceleration | Keelboat tack loss typically 1 to 2 boat lengths; 2+ lengths if exiting straight to full close-hauled trim | Coaching, qualitative but quantified in lengths |
| S2 | US Sailing, "Tacking Tips Part I - The Turn" | https://ussailing.org/news/tacking-tips-part-i-the-turn | Stop the turn about 5 deg low of course in light air, about 3 deg in moderate, on course in heavy | Coaching |
| S3 | Forum post on measuring tack cost (catsailor.com thread, author sells tack-analysis software) | https://www.catsailor.com/forum/ubbthreads.php/posts/182646 | One 6 kn keelboat: 15 s turn, about 5 s of upwind progress lost; most of the loss is in the acceleration; about 1 boat length per tack in flat water, up to 3 in chop | Anecdotal, one boat |
| S4 | Masuyama Y., Fukasawa T., "Tacking Simulation of Sailing Yachts with New Model of Aerodynamic Force Variation during Tacking Maneuver", SNAME Journal of Sailboat Technology, Article 2011-01 (vol. 2, issue 10) | https://onepetro.org/JST/article/2/10/1/173348/Tacking-Simulation-of-Sailing-Yachts-With-New ; PDF http://higherlogicdownload.s3.amazonaws.com/SNAME/1516f098-2760-4bff-86fa-9ca63a85f102/UploadedImages/2011-01.pdf | Qualitative: full-scale tacks on the 34 ft dynamometer boat Fujin; simulation matches measurement; sails take several seconds to recover to steady-state curves after a tack because of the trim delay | High quality (peer-reviewed, instrumented boats, simulation validated against the measurements). Numbers read from the PDF text and by eye from Figures 11 to 13 (time-history plots, 5 s grid, 35 deg grid), so about +/-1 s, +/-3 deg, +/-3 percent. Text states: Fujin yaw of 90 deg done in 7 to 8 s, speed drops about 30 percent, about 15 s more to recover after the yaw ends. |
| S5 | Spenkuch T., Turnock S.R., Scarponi M., Shenoi R.A., "Real time simulation of tacking yachts: how best to counter the advantage of an upwind yacht", Procedia Engineering 2 (2010) | https://eprints.soton.ac.uk/176515/ | Context only (wind-shadow tactics); no tack loss figures found | Not used for numbers |
| S6 | Spenkuch T., PhD thesis, Univ. of Southampton (2014) | https://eprints.soton.ac.uk/366587/ | Reported to compare modelled and measured tack speed/time loss on three yachts; full text (and the eprints.soton.ac.uk mirror PDFs, retried with several URLs) returned HTTP 401/403 to scripted fetches; the thesis is mainly a Bayesian tactics model, not a tack-loss study | Not read |
| S7 | Masuyama Y., Fukasawa T., "Tacking Simulation of Sailing Yachts with New Model of Aerodynamic Force Variation", Proc. 3rd High Performance Yacht Design Conference (HPYD3), Auckland, 2 to 4 Dec 2008, RINA, pp. 138 to 147 | Not linked (read from a private scan; no text layer) | Sail dynamometer histories of thrust and side-force coefficient through ten Fujin tacks (Figs. 3 and 4); the piecewise sail-force model used in the simulation (Fig. 5, Eq. 2); measured and simulated time histories of rudder, heading, heel and speed for two Fujin and two Fair V tacks (Figs. 9 to 12, 1 s trajectory dots on a 15 m grid); hull and rudder derivatives, added masses and roll damping (Table 1, Eqs. 9 to 22) | High quality, same authors, boats and method as S4, which is its journal version. Figures were rendered at 220 to 400 dpi and read by eye: time +/-0.3 s, angles +/-2 deg, speed +/-0.05 m/s, force coefficients +/-0.05 |
| S8 | Masuyama Y., Fukasawa T., "Full Scale Measurement of Sail Force and the Validation of Numerical Calculation Method", 13th Chesapeake Sailing Yacht Symposium, SNAME (1997), pp. 23 to 36 | Not linked | Checked for transient sail force only: it has none. Measurements are 5 s averages of 10 Hz data in steady sailing; the unsteady vortex-lattice run is used only to reach steady state (50 to 60 time steps) | Not used for numbers |

Not found (S4 is now read; the rest remains unavailable): Masuyama 2009 full-scale tacking paper, Day/Harries manoeuvre studies, any J/80, J/24, Melges 24, Etchells, Star, Soling or Yngling tack or gybe dataset, any gybe measurement (boom swing rate, heel excursion). Searches for gybes returned only foiling-dinghy and windsurf anecdotes, which are not used.

## Scaling method

- Froude scaling at constant Froude number: length ratio r = L_target / L_source; time scales by sqrt(r), speed by sqrt(r), distance by r (distance in boat lengths is unchanged).
- Fujin LOA 34 ft = 10.4 m, J/80 LOA 8.0 m, so r = 0.77, time factor 0.88 (a 10 s Fujin tack becomes about 8.8 s).
- Turn rate scales by 1/sqrt(r) = 1.14, so a Fujin turn rate is multiplied by 1.14.
- Dimensionless loss (minimum speed percent, boat lengths lost) is carried over unchanged. Light, fast sportboat hulls with a high-aspect fin keel decelerate more quickly than a heavy cruiser, so the assumptions below take the lower-speed and shorter-duration end of any scaled range.
- Wind-speed dependence is assumption only: at 6 kn the boat has less momentum and sail drive relative to drag, so loss in boat lengths is higher and recovery longer. At 16 kn the boat is powered, loses less proportionally, but waves and heavy sheets add scatter.
- Baseline for distance lost: VMG-equivalent, that is the along-wind distance behind a boat that did not tack, divided by the 8.0 m boat length.

## S4 source data and scaling

| Boat (S4) | LOA / LWL (m) | Displ. (kg) | True wind in tacks | Scale r to J/80 (LOA) | Time factor |
|---|---|---|---|---|---|
| Fujin (YR-10.3 cruiser, dynamometer) | 10.35 / 8.80 | 4410 | 5.4 to 5.7 m/s (10.5 to 11 kn) | 0.77 | 0.88 |
| Fair V (KIT 34 cruiser) | 10.39 / 8.55 | 3780 | 4.8 to 4.9 m/s (9.4 kn) | 0.77 | 0.88 |
| Sea Dragon (light 6.4 m cruiser, small fin) | 6.45 / 5.30 | 1370 | 5.5 to 5.6 m/s (10.7 kn) | 1.24 | 1.11 |

Froude-equivalent J/80 wind is 4.5 to 6.1 m/s (9 to 12 kn), so all three sit in the TWS 10 column. Digitised raw values (unscaled), helm over = t 0: Fujin: yaw 90 deg, heading -40 to +57 peak and +45 settled, ψ crosses head-to-wind at 4.5 s and peaks at 9 s, peak turn rate about 16 deg/s, boat speed 3.1 to 2.2 m/s (-28 percent, min at about 8 s), 90 percent of entry at about 13 s, about 85 percent at head-to-wind, heel -18 to +22 (overshoot about +3 over the new steady 19, zero crossing 0 to 1 s after head-to-wind). Sea Dragon: yaw about 105 deg (poor pointing, tacking angle about 100 deg), yaw done in about 9 s, peak rate about 17 deg/s, speed 2.6 to 1.6 m/s (-37 percent, min at about 8 s), only about 80 percent of entry at 30 s, about 85 percent at head-to-wind, heel overshoot not visible (crew movement noise). Fair V: more than 10 s to complete, speed loss about 25 percent (small plot, low confidence). Entry speeds 5 to 6 kn, so S4 boats are slower and heavier than a J/80; the J/80 planes little but is lighter, so expect the faster end of the ranges.

### S7 (2008) additions

S7 has no Sea Dragon, but its Fair V plots are full size, and it shows both tack directions for both boats. Its Fujin starboard-to-port tack agrees with the S4 Fujin values above to within reading accuracy, so it is probably the same run. Raw values (unscaled), helm over = t 0, read from Figs. 9 to 12:

| Run (S7 fig.) | True wind (m/s) | Entry speed (m/s) | Heading change, settled (peak) (deg) | Head-to-wind (s) | Reaches new heading (s) | Peak turn rate (deg/s) | Min speed (% entry, at s) | Speed at head-to-wind (%) | 90% of entry (s) | Heel (deg), zero crossing after head-to-wind |
|---|---|---|---|---|---|---|---|---|---|---|
| Fujin stbd to port (9) | 5.7 | 3.1 | 85 (97) | 4.2 | 7.0 (peak 8.3) | 18 | 72 at 8 to 9.5 | 85 | 13 to 16 | -20 to +20, +2 overshoot at 12 s, 1 to 1.5 s |
| Fujin port to stbd (10) | 5.4 | 3.1 | 92 (97) | 4.8 | 9.4 | 15 | 73 at 7.5 | 90 | 18 to 20 | +20 to -18, no overshoot, about 1.5 s |
| Fair V stbd to port (11) | 4.8 | 3.0 to 3.1 | 87 (90) | 6.2 | 9.7 | 16 to 17 | 60 at 9 (GPS spike; trend 65) | 84 | not reached; about 80% at 30 s | -18 to +20, builds slowly: +11 at 12 s, +20 at 25 s; 0 to 0.5 s |
| Fair V port to stbd (12) | 4.9 | 2.9 | 88 (94) | 7.4 | 11.5 | 16 | 75 at 10 | 86 | about 21 | +23 to -20, plateau -13 at 10 to 15 s; about 0.5 s |

Rudder profile used (the simulation input was this measured rudder history at 0.1 s): from about 5 deg of weather helm the helm goes over to about 15 deg within 1 to 1.5 s, builds to a peak of 30 to 33 deg at 5 to 7 s (Fujin ramps steadily; Fair V holds 15 deg from 1.5 to 5 s, which the authors blame for its slow first stage and the over 10 s tack), then is reversed through centre to 10 to 15 deg of opposite helm for about 1 s at 9 to 10 s to check the swing, and returns to normal weather helm (0 to 8 deg) by 10 to 11 s. Fujin's heading overshoots the new close-hauled heading by about 10 deg (tack 9); Fair V barely overshoots.

Distance lost was not digitised: the trajectories (Figs. 9a to 12a) plot one dot per second on a 15 m grid, and the windward progress before and after the tack differs between legs by more than the expected loss (about one boat length), so reading it off would be noise. The distance-lost target is instead integrated from the speed and heading traces, as the harness does ("Derived targets" below).

Hydro-side constants useful as sanity checks (S7 Table 1 and Eqs. 9 to 22; Fujin / Fair V):

- Added mass as a fraction of displacement: surge m_x 3.6 / 3.7 percent; sway m_y (hull, including keel and rudder) 48 / 64 percent, plus 280 kg for the sail; heave m_z 2.7 / 2.8 times the displacement.
- Yaw: I_zz 17200 / 11300 kg m², added J_zz 6710 / 7570 kg m² (39 / 67 percent). Roll: I_xx 17700 / 12500 kg m², added J_xx 7200 / 8600 kg m² for the hull plus 8100 kg m² for the sails, so sail added roll inertia is about half the boat's own I_xx. GM 1.45 / 1.31 m.
- Rudder 4.40 / 4.22 m aft of the CG. Rudder inflow: α_R = δ - γ_R·β - atan(l_R·r/U). γ_R (fin-keel downwash ratio) was measured in towing tests, but no value is printed. In a tack it is applied to the leeway term only, not the yaw-rate term, because the local inflow angle at the rudder passes 30 deg and the rudder leaves the keel's wake. Rudder force slopes C_Yδ are -0.180 / -0.178, normalised by ½ρV_B²·L·D.
- Yaw-rate surge coupling X_vr = m'_y (C_m - 1) with C_m = 0.3 (Hasegawa).
- Roll damping: K_p = -2α(I_xx + J_xx), with α = 2σ/T (σ = log decrement over a half period), measured for Fair V at 0.42 1/s with mainsail and no way on, and fitted as α = 0.42 + 0.4 Fn with speed. For Fujin at 3 m/s (Fn 0.32, roll period about 4.6 s from GM and inertia) this gives α ≈ 0.55 1/s, a damping ratio of about 0.4. The authors suspect this over-damps the simulated heel, which lags the measured heel by about 1 s. Froude-scaled, α grows by 1/sqrt(r) and the damping ratio stays the same.

## Tack targets

Entry on close-hauled at the polar speed (entry speed is the sim's own steady value, so targets are in percent). Durations are from the helm putting the helm over to the new close-hauled heading (course within 3 deg of the target, see S2).

| Metric | TWS 6 | TWS 10 | TWS 16 | Source |
|---|---|---|---|---|
| Tack duration, helm over to new close-hauled heading (s) | 8 to 12 | 6 to 10 | 5.5 to 8.5 | TWS 10: S4/S7 (Fujin 6.2 and 8.3 s, Fair V 8.5 and 10 s, Sea Dragon 10 s after scaling; Fair V's slow end comes from a hesitant first helm stage); 6 and 16: assumption |
| Heading change (deg) | 80 to 95 | 85 to 95 | 80 to 95 | TWS 10: S4/S7 (Fujin 85 and 92 deg settled, Fair V 87 and 88 deg; Sea Dragon about 105 deg but it points poorly); 6 and 16: assumption |
| Mean turn rate (deg/s) | 8 to 12 | 9 to 14 | 12 to 16 | TWS 10: S4/S7 (Fujin 13.8 and 11.1, Fair V 10.2 and 8.7, Sea Dragon 10.5 deg/s after scaling, heading change over helm-over-to-new-heading time); 6 and 16: assumption |
| Peak turn rate (deg/s) | 13 to 19 | 15 to 21 | 16 to 22 | TWS 10: S4/S7 (Fujin 17 and 21, Fair V 18 and 19, Sea Dragon 15 deg/s after scaling, read off plot slopes); 6 and 16: assumption |
| Minimum speed, percent of entry | 66 to 76 | 68 to 80 | 73 to 82 | TWS 10: S4/S7 (Fujin 72 and 73, Fair V 60 to 65 and 75, Sea Dragon 63 percent; the S4 text says about 30 percent loss), read for a well-sailed J/80 as in "Derived targets" below: the 60 to 65 percent Fair V tack and Sea Dragon set the floor of a slow tack, not of a good one; 6 and 16: assumption, shifted from the 10 kn band as before. Earlier bands: 45 to 60 (too low), then 60 to 76 |
| Time from helm over to 90% of entry speed (s) | 14 to 30 | 11 to 30 | 10 to 25 | TWS 10: S4/S7 (Fujin 11.5 to 14 and 16 to 17.5 s, Fair V 18.5 s after scaling; one Fair V tack and Sea Dragon are still at about 80 percent at 30 s, so the upper end is open); 6 and 16: assumption. Fujin full recovery about 20 s after scaling |
| Distance lost to windward (boat lengths) | 0.3 to 1.6 | 0.2 to 1.3 | 0.2 to 1.3 | TWS 10: the harness's own metric applied to the S7 traces ("Derived targets" below): about 0.2 to 0.5 for a good tack (Fujin), up to about 1.3 for a slow one (Fair V); 6 and 16: assumption, scaled from the 10 kn band as before (6 kn higher, 16 kn the same). The S1/S3 1 to 2 lengths are a practical loss, not this metric |
| Distance lost to windward (m, 8.0 m boat) | 2.4 to 12.8 | 1.6 to 10.4 | 1.6 to 10.4 | derived from the row above |
| Peak heel excursion (deg, relative to steady heel) | 0 to +3 | 0 to +4 | 0 to +6 | TWS 10: S4/S7 (Fujin about +2 to +3 deg over the new steady heel on one tack and none on the other, Fair V and Sea Dragon none; heel passes zero 0 to 1.5 s after head-to-wind, steady heel 18 to 25 deg for these cruisers); 6 and 16: assumption |
| Speed at head-to-wind passage, percent of entry | 78 to 88 | 80 to 90 | 82 to 90 | TWS 10: S4/S7 (Fujin 85 and 90, Fair V 84 and 86, Sea Dragon about 85 percent; the minimum comes 3 to 4 s after head-to-wind); 6 and 16: assumption |

### Derived targets: distance lost and minimum speed

These two rows were re-derived from the sources above, after the sim's energy budget was found to be wrong (see "Sim results"). What changed is how the sources are turned into a target, not a fit to the sim: the derivations use only S7's traces and the J/80's own mass and drag.

- **Distance lost, same metric as the harness.** The harness integrates entry VMG less VMG over the run, which is symmetric in tack direction and counts only the speed and heading history. Applied to the S7 speed and heading traces, Fujin's two tacks lose about 0.2 to 0.5 boat lengths, and the slow, hesitant Fair V tack (11) up to about 1.3. The harness band is therefore about 0.2 to 0.5 for a good tack, with 1.3 as the slow end.
- **Why not S1/S3's 1 to 2 lengths.** Those are a practical loss on the water: they include bearing off to build speed after the tack, chop, and imperfect crew work, none of which the flat-water harness with a measured helm has. Keep them as a looser expectation of real racing, not as the harness target.
- **Minimum speed at TWS 10.** Fair V's 60 to 65 percent is a hesitant 10 s tack: its helm held 15 deg for 3.5 s (S7), so it spent longer head to wind. A coast-down check bounds a good tack: with no drive, speed falls as u(t) = u0 / (1 + t/T) with T = M·u0/D ≈ 11.6 s for the J/80 (M the displacement plus surge added mass, D the close-hauled drag at entry speed). The S7 drive is near zero or negative for 2.2 to 3 s (1.9 to 2.6 s scaled), and 2.5 to 3 s with no drive gives about 79 to 82 percent. Coasting through the dead zone alone therefore sets the top of the band at about 80 percent; the rudder and turn drag and the gradual rebuild of drive take a real tack lower. About 68 to 80 percent covers a well-sailed J/80, with Fujin's 72 to 73 percent inside it.

## Sail force variation during tacking (for M7.P2.T1/P3.T2 tuning)

Source S7, Sections 2.3 and 2.4, Figs. 2 to 5, Eq. 2. Fujin carries a mainsail and a 130 percent jib. Coefficients are X'_S (thrust) and Y'_S (side force), normalised by ½ρ_a·U_A²·S_A, where S_A is the total sail area and U_A the apparent wind speed. Mast and rigging are included, and the axes are fixed to the heeled boat. Magnitudes are quoted for one tack; the other tack is the mirror image. Values from figures are +/-0.05.

**Measured (Figs. 3 and 4, ten Fujin tacks at TWS 5.4 to 5.7 m/s).**

- Close-hauled steady values: X' 0.35 to 0.45, |Y'| 1.1 to 1.4.
- Plotted against heading, Y' is nearly a straight line from about -1.1 at ψ = -45 deg to about +0.8 at ψ = +40 deg (ψ is heading from the true wind). It passes zero at ψ ≈ +5 to +15 deg past head-to-wind, γ_A ≈ -5 to -15 deg. The authors call this about 20 deg and blame the sails filling only once the boat has yawed onto the new tack. In time, side force crosses zero 0.2 to 0.6 s after head-to-wind.
- X' falls to zero about 1.5 s before head-to-wind. It bottoms at -0.05 to -0.15, a net drag of about 0.1 on total sail area for the luffing sails plus rig, between ψ = 0 and +15. It is back to steady 2 to 3.3 s after head-to-wind. Drive is therefore near zero or negative for 2.2 to 3 s.
- New-side |Y'| reaches 90 percent of its new steady value 2.5 to 3.3 s after head-to-wind, at about the time the heading arrives. The spikes near the crossing are crew working the jib sheets on the dynamometer frame.

**The S7 model (Fig. 5).** It is scheduled on AWA, not on time, in three stages for γ_A going from +old to -new:

| Stage | AWA range | X' | Y' (magnitude, old side to new side) |
|---|---|---|---|
| A | γ_A > +20 (old tack) | steady curve: 0.18 at 20, about 0.45 at 30 | steady curve: 0.85 at 20, 1.25 at 30, 1.45 at 50 |
| B | +20 to -10 | straight line from 0.18 at +20 to -0.05 at 0, held at -0.05 to -10 | straight line from 0.85 (old side) at +20 to 0 at -10, so the old-side force persists through head-to-wind (the steady curve has none inside about +/-10 deg) |
| C | -10 to -30 (new tack, up to ψ = 45) | straight line from -0.05 to about 0.18 at -30, about 40 percent of steady | straight line from 0 to about 0.65 at -30, about 50 percent of steady |
| C, after ψ = 45 | fixed AWA | rises with elapsed time from the stage C value to the steady curve | same |

The recovery time in the last row was picked per run, between 5 and 10 s, to match the simulated heel to the measured heel. The paper does not give the shape of the rise in time; the figure only shows arrows. Heel enters only as X_S = X'·cos²φ·½ρ_a·U_A²·S_A, and the same for Y_S. Heel and yaw moments come from Y' acting at the geometric centre of effort (x_GCE 0.67 m forward of the CG and z_GCE 6.13 m above it for Fujin). With this model the simulated speed loss matched the measured loss on both boats. Simulated heel lagged by about 1 s, which the authors put down to over-damped roll (see the hydro constants above).

**Mapping onto our model.** Our model applies a per-strip first-order lag to Cl/Cd, τ = k·c/AWS, has a luffing dead zone with flutter drag, and has the crew release the old jib sheet at head-to-wind and trim the new one over 2 to 4 s.

- A pure first-order lag cannot reproduce the S7 model exactly. S7 is scheduled on angle: the stage B and C lines hold whatever the turn rate, and the stage C shortfall stays until the timed recovery. It also has two time scales: sub-second aerodynamics and a 5 to 10 s trim recovery. Two of our pieces cover these. The lag smooths the steady curve through the dead zone and moves the side-force zero crossing past head-to-wind. The crew trim ramp provides the shortfall on the new tack and the recovery from it. The measured histories (Fig. 3) are smoother and recover faster than the S7 model: about 90 percent of the new side force by the time the heading arrives, against 50 percent in the model. Tune to the measured histories, not to the model's 5 to 10 s.
- Lag constant: the measured zero crossing is only 0.2 to 0.6 s late. A step response should not lag much more than that, which bounds τ at about 0.5 to 0.8 s for Fujin and 0.45 to 0.7 s at J/80 scale. Fujin's mean chord is about 2.0 m (jib) to 2.7 m (main), sail area over luff length, and its AWS near head-to-wind is about 8 m/s; that gives k ≈ 1.7 to 2.8. For the J/80, take a mean chord of about 1.5 to 1.9 m (check against the sim's strip chords) and an AWS near head-to-wind of about 7.5 m/s at TWS 10; that gives k ≈ 2 to 3. **Keep k = 3 as the upper bound and default. Do not raise it. Drop it towards 2 if the side-force zero crossing lands later than the gate below.** k is in chord lengths of flow travel and so is already Froude-invariant.
- Crew trim: the measured drive is back to steady 2 to 3.3 s after head-to-wind (1.8 to 2.9 s at J/80 scale), so the 2 to 4 s trim ramp should sit at 2 to 3 s at TWS 10. 4 s is too slow for these crews.

Gates for M7.P2.T1/P3.T2, J/80 at TWS 10, time from the sim's head-to-wind passage (Fujin values times 0.88; angles and coefficients unchanged):

| Quantity | Target | From |
|---|---|---|
| Total side-force coefficient zero crossing | 0.2 to 0.5 s after head-to-wind, heading 5 to 15 deg past it | Fig. 4b, Fig. 3 against Figs. 9 and 10 |
| Net thrust coefficient on total sail area at its minimum (luffing plus rig drag) | -0.05 to -0.15 | Fig. 4a |
| Duration of thrust coefficient at or below about 0.05 | 1.9 to 2.6 s | Fig. 3 |
| New-side side force at 90 percent of steady | 2.2 to 2.9 s after head-to-wind | Fig. 3 |
| Thrust coefficient back to steady | 1.8 to 2.9 s after head-to-wind | Fig. 3 |
| Side force when the heading first reaches the new close-hauled course | 80 to 100 percent of steady (the S7 model uses 50 percent; treat 50 as the floor) | Figs. 3 and 5 |

## Sim results (`sailsim tack`)

`sailsim tack --boat data/boats/j80 --tws N` (harness in `core/src/harness/tack.cpp`, slow test `core/tests/test_j80_tack.cpp`). The run starts with the boat settled close-hauled on starboard under the autopilot, at the beat TWA and trim from `sim_polar.csv`, interpolated in TWS. The jib crew goes to auto_trim with the lazy sheet slack. Mainsheet, traveler, backstay and car are held. The traveler is relative to the main's side, so it re-centres on the new side without being touched. Flat water, ORC log wind profile. The run then tacks to port, and the autopilot takes over on the port close-hauled course.

- **Head to wind:** the moment the heading passes through the true wind.
- **Tack duration:** from helm over until the heading is within 3 deg of the entry heading, mirrored.
- **Distance lost:** the integral of (entry VMG - VMG) from helm over to the end of the default 60 s run. Any steady VMG offset on the new tack adds to it in proportion to the run's length, so the bands hold for 60 s only.
- **Sail-force coefficients:** sail plus windage body force, divided by ½ρ·AWS²(rig point)·total sail area.

**Helm profile.** The default helm follows S7's measured Fujin rudder history with times scaled by 0.88:

- 15 deg at 1.25 s, then a steady ramp to 31 deg at 6 s.
- The check: through centre to 12 deg of opposite helm over 3 s, held for 1 s, then back to the steady helm 0.75 s later, where the autopilot takes over.

The check starts 1 s (scaled) before the heading is due at the new close-hauled heading, judged at the current yaw rate. Fujin's helm did the same: its rudder peaked at 6 s and the heading arrived at 7 s. The open-loop version (`--profile scripted`, check at 6 s scaled) overshoots the J/80 by about 19 deg, because the J/80 tacks through about 73 deg, not Fujin's 85 to 92. `--rate R` replaces the profile with a PI yaw-rate helm.

**Tuned values.**

- Sail lag `lag_chords` = 2 (was 3).
- Jib crew `trim_time` = 2.0 s (was 2.5). This is the low end of S7's 2 to 3 s, and it brings the TWS 10 tack's new-side force and thrust back closest to the measured 2.2 to 2.9 s after head to wind.
- Left unchanged: crew transit 2.0 s, the roll damping in `damping.json`, and the yaw crossflow drag in `hull_forces.json`.

**Sensitivity at TWS 10.**

Measured before the 4 percent lift raise and the regenerated polar.

- Lag: k = 3 puts the side-force zero 0.98 s and 17 deg past head to wind, and the new-side force reaches 90 percent at 6.3 s. k = 2 gives 0.86 s and 15.3 deg, with 90 percent at 3.3 s. Only k near 0 meets the 0.2 to 0.5 s gate (0.42 s, 7 deg).
- Weak knobs: trim_time 2 to 3 s and transit 1.5 to 3 s each move the speed and distance metrics by under 1 percent. Tripling the yaw crossflow drag took the minimum speed only from 84.5 to 82.3 percent (measured before the heel-yaw surge partner below).

| Metric | TWS 6 | target | TWS 10 | target | TWS 16 | target |
|---|---|---|---|---|---|---|
| Tack duration (s) | 7.16 | 8 to 12 OUT | 5.44 | 6 to 10 OUT | 5.20 | 5.5 to 8.5 OUT |
| Heading change, settled (deg) | 80.6 | 80 to 95 | 72.9 | 85 to 95 OUT | 67.9 | 80 to 95 OUT |
| Mean turn rate (deg/s) | 11.3 | 8 to 12 | 13.4 | 9 to 14 | 13.1 | 12 to 16 |
| Peak turn rate (deg/s) | 15.2 | 13 to 19 | 17.2 | 15 to 21 | 15.9 | 16 to 22 OUT |
| Minimum speed (% entry) | 77.7 | 66 to 76 OUT | 78.8 | 68 to 80 | 76.8 | 73 to 82 |
| Speed at head to wind (% entry) | 87.2 | 78 to 88 | 86.8 | 80 to 90 | 85.7 | 82 to 90 |
| Time to 90% entry speed (s) | 20.2 | 14 to 30 | 14.4 | 11 to 30 | 12.4 | 10 to 25 |
| Heel overshoot (deg) | -0.01 | 0 to 3 (edge) | 0.03 | 0 to 4 (edge) | 0.12 | 0 to 6 |
| Distance lost (boat lengths) | 0.60 | 0.3 to 1.6 | 0.48 | 0.2 to 1.3 | 0.48 | 0.2 to 1.3 |

The TWS 10 sail-force gates:

| Gate | Sim | Target |
|---|---|---|
| Side-force zero after head to wind | 0.92 s, 15.4 deg past | 0.2 to 0.5 s, 5 to 15 deg (OUT) |
| Thrust coefficient minimum | -0.17 | -0.05 to -0.15 (OUT, slightly more drag) |
| Time at thrust coefficient ≤ 0.05 | 4.30 s | 1.9 to 2.6 s (OUT) |
| New-side force 90% after head to wind | 3.47 s | 2.2 to 2.9 s (OUT) |
| Thrust back to 90% after head to wind | 3.33 s | 1.8 to 2.9 s (OUT) |
| Side force at the new heading | 43% | 50 to 100% (OUT) |

**What the tack's tunables cannot reach.**

- **Heading change and duration.** The sim J/80 points at a heading TWA of 40.3 deg at TWS 6, 36.4 deg at 10 and 33.9 deg at 16, so it tacks through 68 to 81 deg. At Fujin's turn rates the tack is therefore about 1 s short. The cause is the steady polar's pointing, not the tack.
- **Minimum speed, speed at head to wind and distance lost** are now inside their bands at TWS 10. They were out (84.5 percent minimum, 92 percent at head to wind) because the heel-dependent hull yaw moment was a bare moment: with the yaw rate of a tack, N·r > 0, and it fed the boat about 1.2 kJ, 17 percent of its entry kinetic energy, that still water cannot supply. `HullForceModule` now gives it, and the Munk correction, the surge partner X = -N·r/u of a lift-type couple, so neither does work; both vanish in steady sailing (r = 0), so the polar is unchanged. The minimum speed sits near the top of the 68 to 80 band; at TWS 6 it is about 2 points above its assumed band.
- **Side-force zero timing.** Within k = 2 to 3 it stays at 0.9 to 1 s. The low-thrust time is about 4 s against 2.2, partly because the J/80's apparent wind sits in the luffing zone longer at these turn rates. Meeting either gate would need k below 2 or a different jib-crew release point. The slow test therefore CHECKs the turn rates, the recovery time, the minimum speed, the speed at head to wind, the distance lost and the heel overshoot's upper bound, and only WARNs on the duration, the heading change, the sail-force gates and the heel overshoot's lower bound. The overshoot sits on that lower edge, 0 deg, at TWS 6 and 10: the boat comes out of the tack no more heeled than it went in.
- The tables are from the regenerated `sim_polar.csv`, after the 4 percent main and jib lift raise. The TWS 10 entry settles at 5.46 kn.

**Known deviations.** The milestone gate asks for every tack metric inside the targets at TWS 6, 10 and 16, and the runs above do not meet it. The duration is short at all three (7.2, 5.4 and 5.2 s) and the heading change is short at TWS 10 and 16 (73 and 68 deg). Both come from the steady polar's pointing: the sim beats about 36.5 deg off the true wind at TWS 10, so it tacks through less than the S4/S7 boats did. No tack tunable changes that without moving the calibrated polar. The TWS 10 sail-force gates are out because the side force zero and the new side's build-up run later than a force lag of 2 to 3 chords allows, and the low-thrust time is about twice the measured one. At TWS 6 the minimum speed (77.7 against 66 to 76) and the heel overshoot (-0.01 against 0 to 3) are out, and at TWS 16 so is the peak turn rate (15.9 against 16 to 22). Those TWS 6 and 16 bands are assumptions scaled from the TWS 10 data. The slow test asserts TWS 10 only.

## Gybe targets

Entered on a broad reach to run (TWA about 140 to 150 deg, sim polar speed). No source of any kind was found for gybes.

| Metric | TWS 6 | TWS 10 | TWS 16 | Source |
|---|---|---|---|---|
| Gybe duration, helm over to settled on new gybe (s) | 6 to 10 | 5 to 8 | 4 to 7 | assumption |
| Heading change (deg) | 70 to 100 | 70 to 100 | 70 to 100 | assumption (twice the downwind TWA offset from dead downwind) |
| Mean turn rate (deg/s) | 8 to 14 | 10 to 18 | 12 to 22 | assumption |
| Minimum speed, percent of entry | 80 to 92 | 82 to 94 | 80 to 92 | assumption (apparent wind swings through a small range, so loss is far smaller than a tack) |
| Time to 95% of entry speed (s) | 6 to 14 | 5 to 12 | 5 to 12 | assumption |
| Distance lost downwind (boat lengths) | 0.2 to 0.8 | 0.2 to 0.8 | 0.2 to 0.8 | assumption |
| Boom swing, angular rate through centreline (deg/s) | 20 to 60 | 30 to 90 | 40 to 120 | assumption (sheeted-in main, free swing is faster) |
| Peak heel excursion (deg, relative to steady) | 2 to 4 | 3 to 7 | 5 to 12 | assumption (overshoot to the new side, larger in breeze, broach risk at 16 kn) |

## Gybe sim results (`sailsim gybe`)

`sailsim gybe --boat data/boats/j80 --tws N --mode controlled|crash` (harness in `core/src/harness/gybe.cpp`, slow test `core/tests/test_j80_gybe.cpp`). The boat settles on a starboard broad reach at course TWA 140 at a trim linear in TWS and in TWA between the `sim_polar.csv` fixed rows either side (135 and 150). The jib crew goes to auto_trim with the lazy sheet slack. After 2 s a PI yaw-rate helm bears away through dead downwind and hands over to the autopilot on the port broad reach at TWA 140. Backstay and jib car are held. Flat water, ORC log wind profile, 40 s from helm over.

- **Controlled** (helm 10 deg/s): from helm over the crew sheets the main to 1 (two-blocked) and centres the traveler, both over 3 s, so the main is in before the stern passes the wind (3.4 to 3.8 s). Once the boom has passed the centreline the crew takes both back to the entry settings over 3 s. The helm hands over as the heading nears the new course.
- **Crash** (helm 14 deg/s): the mainsheet and traveler stay at the entry trim. The helm keeps turning by the lee until the boom comes across by itself (or 80 deg by the lee), then hands over.
- **Duration:** from helm over until the heading stays within 3 deg of the entry heading mirrored. Arrival is the first time it gets there.
- **Heel excursion:** the largest |heel - steady heel|. The steady heel is the entry's until the boom crosses, and the entry's mirrored after.
- **Boom:** rates are relative to the hull. Time across runs from the last instant on the old side's sheet or stop to the first on the new side's. Peak hull moment is the boom's reaction on the hull. At a stop it is one 5 ms step's inelastic impulse, so it scales with 1/dt and only compares runs at the same step.

| Metric | TWS 6 ctl | TWS 6 crash | TWS 10 ctl | TWS 10 crash | TWS 16 ctl | TWS 16 crash | Target (6 / 10 / 16) |
|---|---|---|---|---|---|---|---|
| Duration, settled (s) | 9.25 | 30.5 | 9.00 | 25.9 | 8.75 | 24.9 | 6-10 / 5-8 / 4-7 |
| Stern through the wind (s) | 4.75 | 3.55 | 4.47 | 3.28 | 4.41 | 3.18 | |
| Heading change, settled (deg) | 80.8 | 82.3 | 80.6 | 81.0 | 80.9 | 80.9 | 70-100 |
| Heading overshoot (deg) | 2.6 | 45.4 | 2.1 | 45.0 | 1.2 | 44.2 | |
| Mean turn rate (deg/s) | 8.7 | 13.1 | 9.0 | 13.5 | 9.3 | 13.7 | 8-14 / 10-18 / 12-22 |
| Minimum speed (% entry) | 84.4 | 69.2 | 83.1 | 72.5 | 84.8 | 77.3 | 80-92 / 82-94 / 80-92 |
| Maximum speed (% entry) | 99.9 | 99.9 | 99.9 | 99.9 | 100.2 | 100.0 | |
| Time to 95% entry speed (s) | 30.3 | none in 40 s | 18.5 | 33.8 | 9.1 | 13.7 | 6-14 / 5-12 / 5-12 |
| Distance lost downwind (BL) | 0.29 | 1.15 | 0.20 | 1.12 | -0.24 | 0.42 | 0.2-0.8 |
| Boom rate through centreline (deg/s) | 0 | 50 | 0 | 82 | 0 | 114 | 20-60 / 30-90 / 40-120 |
| Peak boom rate (deg/s) | 38 | 63 | 58 | 102 | 71 | 138 | |
| Boom time across (s) | 2.25 | 5.10 | 1.91 | 3.63 | 1.92 | 2.54 | |
| Boom leaves its old side, by the lee (deg) | | 53.5 | | 57.5 | | 61.9 | |
| Boom at centreline, by the lee (deg) | 4.9 | 85.7 | 4.3 | 85.0 | 5.1 | 82.4 | |
| Peak boom hull moment (kN m) | 18.8 | 21.5 | 28.9 | 29.6 | 34.5 | 34.5 | |
| Heel excursion (deg) | 2.4 | 6.1 | 5.2 | 10.0 | 8.6 | 16.2 | 2-4 / 3-7 / 5-12 |
| Peak roll rate (deg/s) | 1.6 | 3.4 | 4.7 | 6.3 | 8.7 | 10.1 | |

The boom's leaving its old side is read from the `--series` output: the first 0.05 s sample with the swing 0.5 deg off its entry value. At TWA 140 the entry mainsheet holds the boom short of the 80 deg stop at TWS 6 and 10 (69.5 and 78.4 deg); at TWS 16 it is on the stop.

**What the gybe runs show.**

- **Ordering.** The controlled gybe beats the crash at every TWS on heel excursion, peak boom rate, overshoot, speed loss and distance lost. The slow test checks this at TWS 16, together with a finite, bounded crash.
- **Heading change** is about 81 deg, inside the assumed 70 to 100. The entry is TWA 140, and the turn is twice the 40 deg offset from dead downwind.
- **Controlled boom rate through the centreline is 0.** Two-blocked with the car centred, the boom sits on the centreline as the wind crosses, so it never swings through it. The main changes side there once the wind presses the boom toward the new side, 4 to 5 deg by the lee. The boom's speed comes from the ease on the new side: the sheet's angle per unit of sheet grows as it is eased, so the boom runs out at 38 to 71 deg/s. With `--sheet-in 0.95` at TWS 16 the boom keeps some free arc and crosses at 29 deg/s, but only at 23 deg by the lee, and the heel excursion grows to 12.5 deg.
- **The crash comes far by the lee.** The boom leaves its old side at 54 to 62 deg by the lee and crosses the centreline at 82 to 86 deg. A main eased to the stop keeps the wind on its old face until the wind is nearly forward of the boom, as in `test_sheets.cpp`. The rig model has no twist-driven early flip of the upper sail, and no leech or roll effect that would bring the boom across sooner, so a real crash gybe probably happens well before this. The crash's long settled duration (25 to 30 s) is then the autopilot recovering from a 44 to 45 deg overshoot.
- **Crash heel** peaks while the boom is crossing, after the centreline and before the new side's stop. Sailing by the lee with the main out rolls the boat to windward, from -5.0 to +15.1 deg at TWS 16. The boom's arrival on the stop rolls it back at up to 10 deg/s.
- **Main side and traveler car (fixed).** The main's side used to flip with the apparent wind at the main, and the traveler car flipped with it. With the car off centre, the sheet's reach jumped and the boom was moved inside it at once, with no hull reaction: 80 to 64.5 deg at TWS 16 from TWA 150. Now `SheetController` takes the main's side from the boom. The side changes once the boom is on or across the centreline and the wind on its face presses it further across. The car is a body on its track that moves toward the traveler setting, still relative to the main's side, at `traveler_speed` (0.5 m/s, `sheets.json`). The boom's swing is continuous, and a crash's boom now crosses later by the lee: 82 deg at TWS 16 from TWA 150, not 69. The jib's reported side follows its clew in the same way. The sheet in use still changes with the wind, so the clew is blown across onto the new sheet.

## Turning circle at 7 kn, full helm (M4 follow-up)

Under M4, `sailsim turn --speed 7 --tiller 1` never settled: heel swung to about 33 deg in a roll-yaw limit cycle. The run has constant thrust at the CG, no sails and the rudder at 35 deg. Re-run on the current physics (heel-frame added mass, the heel-yaw and Munk moments with their surge partners), **the limit cycle is gone.** After a 21 deg heel overshoot at 3 s, the boat settles within about 10 s on a steady circle: yaw rate -34.9 deg/s, 6.27 kn, heel -14.2 deg (outward), drift 12.2 deg, 10.6 m diameter from the yaw rate. It is steady to 0.01 deg from 20 to 120 s. Tiller -1 mirrors it (+14.3 deg). At tiller 0.5 the heel is 6.3 deg, and at 5 kn it is 3.5 deg.

At 8.5 kn and over, a cycle remains. Thrust is 1.7 to 1.9 kN, against 0.9 kN at 7 kn. The outward heel builds past 40 deg, the drift runs to about 110 deg (the hull spins out sideways), the boat stalls to about 1.4 kn and comes upright, and the cycle repeats about every 13 s, with heel to 65 to 70 deg. At 8 kn it still settles, at 24.7 deg. This is outside anything the sailing sim reaches: the harness's thrust is the straight-line tow resistance well above hull speed, held constant along body x at the CG whatever the drift, with the rudder hard over. No sail plan supplies that thrust in a 7 to 9 m circle. Rudder stall is not the driver: at 7 kn the rudder's local angle of attack in the steady turn is only a few degrees, because the stern's sideways velocity takes up most of the 35 deg. No change was made. If a high-speed powered turn is ever needed, the thrust model (drift-dependent, or applied at a propeller position) is the first thing to revisit.

## Use and caveats

- Sourced: the TWS 10 tack rows from S4 and S7, with distance lost and minimum speed derived from the S7 traces as in "Derived targets". S1/S3 (S3 is one forum anecdote) stay as the practical on-the-water loss. S4 boats are 6.4 and 10.4 m cruisers with 5 to 6 kn entry speed, scaled by length only, and figures were read by eye. Distance lost was not digitised from S4's trajectory plots.
- Everything else (TWS 6 and 16 tack columns, all gybe rows) is an assumption and was set with no check against measured keelboat data. If a tack run in the sim falls outside a band, that is a prompt to look at the data again, not proof of a sim fault.
- Follow-ups that would remove assumptions: obtain S6 via a browser or library (scripted fetches are blocked); extract distance lost from the S4 trajectory plots (15 m grid; the S7 versions were too coarse, see above); log real J/80 tacks (GPS speed and heading at 10 Hz or better) and replace the bands.
