# J/80 weather helm

Status: **low confidence.** The target is a practitioner figure for a J/80, not a measurement, and no instrumented J/80 rudder or tiller-load record was found. Treat the band as a plausibility check on the centre-of-effort (CE) and centre-of-lateral-resistance (CLR) lead in `data/boats/j80/calibration.json`, not as a fit target.

## Target

| Condition | Steady weather helm |
|---|---|
| Close reach, TWS 16 kn, about 20 deg heel | 3 to 6 deg of rudder |

Source: practitioner figure for a J/80 (assumption, not a measurement).

## Method

The check uses the polar harness with auto-trim, which sets the trim for best speed at each course and holds the boat at steady state:

```
sailsim polar --boat data/boats/j80 --tws 16 --twa 45,50,60,70 --out <csv>
```

Columns read from the output:

- `rudder_deg`: positive with the tiller to port. The polar points are on starboard tack, so weather helm reads negative.
- `tiller_load_N`: force at the hand through the tiller length, the mean over the settled window. It is signed like the rudder hinge moment: positive when the hand holds the tiller against a pull toward port, so weather helm on starboard tack reads positive.
- `heel_deg` is negative to port, so a starboard-tack heel reads negative.

The helm angle is compared as a magnitude against the 3 to 6 deg band.

## Results

Produced with the code and data at commit `ceee314`.

| TWS kn | TWA | BSP kn | heel deg | rudder deg | tiller load N |
|---|---|---|---|---|---|
| 16 | 45 | 6.08 | -22.2 | -4.34 | 46.8 |
| 16 | 50 | 6.21 | -19.6 | -3.71 | 42.9 |
| 16 | 60 | 6.47 | -20.3 | -5.24 | 57.3 |
| 16 | 70 | 6.73 | -20.0 | -6.22 | 68.1 |

## Verdict

The close reach (TWA 50 to 60 at about 20 deg heel) sits inside the band, at 3.7 and 5.2 deg of weather helm, so the CE/CLR lead in `data/boats/j80/calibration.json` was not changed.

TWA 45 (4.3 deg, 22 deg heel) is also inside the band. TWA 70 is just past it at 6.2 deg. That is consistent with helm growing as the boat bears away and heels with eased sheets, so it is not treated as a defect.

The tiller compliance (1.2 m tiller, 2000 N/m, in `data/boats/j80/controls.json`) adds a short lag and leaves the steady blade angle unchanged, so the rudder figures above are the blade angle needed for balance either way. The hand, though, holds the tiller M / (k L^2) further to weather than the blade, where M = tiller load × L is the hinge moment: about 1.0 to 1.6 deg at the loads above.

## Re-running the check

1. Run the `sailsim polar` command above with `--out` pointing at a scratch CSV.
2. Read `rudder_deg`, `heel_deg` and `tiller_load_N` for the TWA 50 and 60 rows.
3. Confirm `rudder_deg` is between -3 and -6 at about 20 deg of heel. If it is not, adjust the CE/CLR lead in `data/boats/j80/calibration.json` and repeat, and re-check the speed polar in `j80-polar.md` afterwards, since the lead also moves the speed.
4. Replace the results table with the new numbers.

Real helm data (a rudder-angle or tiller-load logger on a J/80 at TWS 14 to 18 kn) would replace the practitioner target and raise this from low confidence.
