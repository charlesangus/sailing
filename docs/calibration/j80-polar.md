# J/80 polar calibration

Overall: **PASS**

## Targets

- Every TWA is the course's, between the true wind and the track through the water (heading plus leeway), as both references tabulate it; the sim's heading TWA is listed for reference. VMG is the sim's `vmg_kn`, its velocity along the true wind.
- Beat and fixed TWA up to 75 deg: ORC certificate (`orc_polar.csv`, 2019 J/80 certificate).
- Fixed TWA above 75 deg and the run optimum: Python-VPP main + jib (`pyvpp_polar_nospi.csv`). The certificate has no non-spinnaker velocity table and its 90 deg speed appears to carry a spinnaker.
- Targets are interpolated linearly in TWA, then in TWS.

## Criteria

- BSP within 5% of target at every point, including the beat and run optima.
- Beat VMG within 5% of the certificate beat VMG.
- Beat angle: not gated (reported only).
- Run angle and run VMG errors are reported only.
- An unsettled sim point, a NaN BSP, a point with no target, or a missing beat or run row is a fail.
- A BSP or beat-angle miss inside an accepted residual is reported as accepted and does not fail.

## Accepted residuals

| TWS kn | Point | Metric | Bound | Used | Reason |
|---|---|---|---|---|---|
| 16 | 75 deg | bsp | -6 to +0% | yes | owner accepted: -5.2% against the ORC certificate (-5.4% before the weather-helm polar); the certificate polar assumes ORC's default 411 kg crew while the sim sails the 350 kg class maximum (a 411 kg probe recovers about 2 points); bound 0.6 points beyond the residual so a drift fails, signed so a fast point is not accepted |

## Known differences

- The beat angle is reported, not gated. The sim's beat angles are about 1 deg wider than the certificate's: both report TWA to the course over water (heading plus leeway), the Python-VPP and ORC convention.
- Upwind VMG is about 4 to 4.5% below the certificate at 6 to 10 kn, from pointing rather than boat speed.
- The certificate assumes ORC's default 411 kg crew; the sim sails the 350 kg class maximum, which costs about 2 to 3% at 16 to 20 kn upwind and reaching.
- The 90 deg and downwind target is Python-VPP main + jib rather than the certificate, whose 90 deg speed appears to carry a spinnaker.

![polar](j80-polar.png)

## Summary

| TWS kn | beat TWA err deg | beat BSP err % | beat VMG err % | run TWA err deg | run BSP err % | run VMG err % | result |
|---|---|---|---|---|---|---|---|
| 6 | +0.6 | -3.0 | -4.0 | -4.2 | +3.4 | +2.6 | pass |
| 10 | +0.9 | -3.1 | -4.4 | -2.3 | +3.1 | +2.8 | pass |
| 16 | +1.1 | -2.8 | -4.3 | -1.5 | +1.8 | +1.7 | pass (accepted) |

## TWS 6 kn

| Point | TWA deg | Target | Target kn | Sim kn | Error % | Pass | Heading TWA deg | Heel deg | Leeway deg | Rudder deg | Main / trav / backstay / jib sheet / jib car |
|---|---|---|---|---|---|---|---|---|---|---|---|
| beat | 43.1 | ORC certificate | 4.37 | 4.24 | -3.0 | pass | 40.3 | -6.7 | 2.8 | -0.1 | 0.97 / -0.88 / 0.00 / 0.98 / 0.98 |
| fixed | 52.0 | ORC certificate | 4.93 | 4.80 | -2.6 | pass | 49.6 | -7.3 | 2.4 | -0.4 | 0.96 / -0.84 / 0.00 / 0.99 / 0.99 |
| fixed | 60.0 | ORC certificate | 5.22 | 5.05 | -3.3 | pass | 57.9 | -7.2 | 2.1 | -0.7 | 0.92 / -0.98 / 0.00 / 0.95 / 0.62 |
| fixed | 75.0 | ORC certificate | 5.44 | 5.20 | -4.3 | pass | 73.4 | -6.4 | 1.6 | -0.8 | 0.94 / 0.00 / 0.00 / 0.91 / 0.50 |
| fixed | 90.0 | Python-VPP | 5.29 | 5.11 | -3.3 | pass | 88.7 | -5.3 | 1.3 | -0.6 | 0.85 / -0.02 / 0.00 / 0.79 / 0.24 |
| fixed | 110.0 | Python-VPP | 4.75 | 4.64 | -2.3 | pass | 109.3 | -3.7 | 0.7 | -0.6 | 0.62 / -0.12 / 0.00 / 0.62 / 0.53 |
| fixed | 120.0 | Python-VPP | 4.10 | 4.26 | +3.9 | pass | 119.4 | -2.5 | 0.6 | -0.3 | 0.44 / -0.27 / 0.00 / 0.62 / 0.48 |
| fixed | 135.0 | Python-VPP | 3.46 | 3.61 | +4.4 | pass | 134.6 | -1.1 | 0.4 | 0.0 | 0.15 / -0.08 / 0.00 / 0.66 / 0.33 |
| fixed | 150.0 | Python-VPP | 3.06 | 3.00 | -1.8 | pass | 149.6 | -0.6 | 0.4 | 0.2 | 0.10 / 0.00 / 0.00 / 0.10 / 0.50 |
| fixed | 165.0 | Python-VPP | 2.83 | 2.91 | +2.8 | pass | 164.8 | -0.3 | 0.2 | 0.1 | 0.05 / 0.00 / 0.00 / 0.05 / 0.50 |
| fixed | 180.0 | Python-VPP | 2.75 | 2.83 | +2.9 | pass | -179.9 | 0.1 | -0.1 | -0.0 | 0.00 / 0.00 / 0.00 / 0.00 / 0.50 |
| run | 171.8 | Python-VPP | 2.76 | 2.86 | +3.4 | pass | 171.6 | -0.3 | 0.2 | 0.0 | 0.12 / 0.00 / 0.00 / 0.12 / 0.50 |

Beat angle: sim 43.1, target 42.5 deg (error +0.6 deg). Beat VMG: sim 3.09, target 3.22 kn (error -4.0 %).
Run angle: sim 171.8, target 176.0 deg. Run VMG: sim 2.83, target 2.75 kn (error +2.6 %).

## TWS 10 kn

| Point | TWA deg | Target | Target kn | Sim kn | Error % | Pass | Heading TWA deg | Heel deg | Leeway deg | Rudder deg | Main / trav / backstay / jib sheet / jib car |
|---|---|---|---|---|---|---|---|---|---|---|---|
| beat | 39.8 | ORC certificate | 5.65 | 5.47 | -3.1 | pass | 36.5 | -13.7 | 3.3 | -2.8 | 0.97 / -0.89 / 0.00 / 0.99 / 0.99 |
| fixed | 52.0 | ORC certificate | 6.23 | 6.09 | -2.3 | pass | 49.3 | -14.8 | 2.7 | -3.6 | 0.94 / -0.83 / 0.00 / 0.99 / 0.53 |
| fixed | 60.0 | ORC certificate | 6.38 | 6.20 | -2.8 | pass | 57.7 | -13.8 | 2.3 | -3.6 | 0.89 / -0.82 / 0.00 / 0.94 / 0.53 |
| fixed | 75.0 | ORC certificate | 6.52 | 6.29 | -3.5 | pass | 73.2 | -11.6 | 1.9 | -3.0 | 0.85 / -0.23 / 0.00 / 0.80 / 0.43 |
| fixed | 90.0 | Python-VPP | 6.27 | 6.28 | +0.1 | pass | 88.6 | -8.9 | 1.4 | -2.2 | 0.76 / 0.14 / 0.00 / 0.62 / 0.46 |
| fixed | 110.0 | Python-VPP | 6.01 | 6.06 | +0.8 | pass | 109.2 | -5.5 | 0.8 | -1.3 | 0.50 / 0.02 / 0.00 / 0.62 / 0.47 |
| fixed | 120.0 | Python-VPP | 5.79 | 5.82 | +0.6 | pass | 119.5 | -4.2 | 0.5 | -1.0 | 0.33 / -0.11 / 0.00 / 0.62 / 0.47 |
| fixed | 135.0 | Python-VPP | 5.31 | 5.33 | +0.4 | pass | 134.7 | -3.0 | 0.3 | -0.7 | 0.06 / -0.09 / 0.00 / 0.60 / 0.49 |
| fixed | 150.0 | Python-VPP | 4.84 | 4.77 | -1.4 | pass | 149.7 | -1.7 | 0.3 | -0.1 | 0.01 / 0.98 / 0.00 / 0.71 / 0.01 |
| fixed | 165.0 | Python-VPP | 4.54 | 4.63 | +2.0 | pass | 164.8 | -1.0 | 0.2 | -0.1 | 0.05 / 0.28 / 0.00 / 0.19 / 0.01 |
| fixed | 180.0 | Python-VPP | 4.42 | 4.52 | +2.3 | pass | 180.0 | 0.0 | 0.0 | 0.0 | 0.00 / 0.28 / 0.00 / 0.14 / 0.01 |
| run | 173.7 | Python-VPP | 4.43 | 4.57 | +3.1 | pass | 173.6 | -0.6 | 0.1 | -0.1 | 0.01 / 0.98 / 0.00 / 0.70 / 0.01 |

Beat angle: sim 39.8, target 38.9 deg (error +0.9 deg). Beat VMG: sim 4.21, target 4.40 kn (error -4.4 %).
Run angle: sim 173.7, target 176.0 deg. Run VMG: sim 4.54, target 4.42 kn (error +2.8 %).

## TWS 16 kn

| Point | TWA deg | Target | Target kn | Sim kn | Error % | Pass | Heading TWA deg | Heel deg | Leeway deg | Rudder deg | Main / trav / backstay / jib sheet / jib car |
|---|---|---|---|---|---|---|---|---|---|---|---|
| beat | 38.3 | ORC certificate | 5.88 | 5.71 | -2.8 | pass | 34.2 | -17.6 | 4.2 | -2.9 | 0.97 / 0.10 / 0.56 / 0.88 / 0.93 |
| fixed | 52.0 | ORC certificate | 6.49 | 6.26 | -3.6 | pass | 49.0 | -19.2 | 3.1 | -4.8 | 0.88 / 0.12 / 0.36 / 0.94 / 0.56 |
| fixed | 60.0 | ORC certificate | 6.75 | 6.44 | -4.6 | pass | 57.4 | -18.7 | 2.7 | -5.3 | 0.82 / 0.17 / 0.22 / 0.85 / 0.56 |
| fixed | 75.0 | ORC certificate | 7.24 | 6.86 | -5.2 | accepted | 73.3 | -17.0 | 1.9 | -6.1 | 0.73 / -0.00 / 0.46 / 0.58 / 0.84 |
| fixed | 90.0 | Python-VPP | 7.13 | 7.29 | +2.3 | pass | 88.9 | -15.8 | 1.3 | -6.7 | 0.62 / -0.12 / 0.13 / 0.58 / 0.62 |
| fixed | 110.0 | Python-VPP | 7.02 | 7.14 | +1.8 | pass | 109.1 | -9.3 | 0.8 | -3.5 | 0.33 / -0.17 / 0.00 / 0.62 / 0.50 |
| fixed | 120.0 | Python-VPP | 6.76 | 6.92 | +2.3 | pass | 119.2 | -7.1 | 0.7 | -2.4 | 0.19 / -0.06 / 0.00 / 0.62 / 0.47 |
| fixed | 135.0 | Python-VPP | 6.46 | 6.37 | -1.4 | pass | 134.3 | -5.8 | 0.7 | -1.4 | 0.24 / -0.22 / 0.00 / 0.70 / 0.01 |
| fixed | 150.0 | Python-VPP | 6.28 | 6.34 | +1.0 | pass | 149.8 | -5.0 | 0.2 | -1.5 | 0.08 / 0.86 / 0.00 / 0.70 / 0.01 |
| fixed | 165.0 | Python-VPP | 6.17 | 6.28 | +1.8 | pass | 164.9 | -3.0 | 0.1 | -0.9 | 0.08 / 0.71 / 0.00 / 0.05 / 0.01 |
| fixed | 180.0 | Python-VPP | 6.12 | 6.22 | +1.6 | pass | 180.0 | 0.0 | -0.0 | 0.0 | 0.11 / 0.96 / 0.00 / 0.47 / 0.01 |
| run | 177.5 | Python-VPP | 6.12 | 6.23 | +1.8 | pass | 177.5 | -1.4 | 0.0 | -0.5 | 0.01 / 0.11 / 0.00 / 0.12 / 0.01 |

Beat angle: sim 38.3, target 37.2 deg (error +1.1 deg). Beat VMG: sim 4.48, target 4.68 kn (error -4.3 %).
Run angle: sim 177.5, target 179.0 deg. Run VMG: sim 6.22, target 6.12 kn (error +1.7 %).

Accepted (fixed 75.0 deg, bsp): owner accepted: -5.2% against the ORC certificate (-5.4% before the weather-helm polar); the certificate polar assumes ORC's default 411 kg crew while the sim sails the 350 kg class maximum (a 411 kg probe recovers about 2 points); bound 0.6 points beyond the residual so a drift fails, signed so a fast point is not accepted.

