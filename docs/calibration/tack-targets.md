# J/80 tack and gybe targets

Status: **partly sourced.** No published J/80 tack measurement was found. The TWS 10 tack column is now sourced from digitised full-scale tacks in S4 (Fujin, Fair V, Sea Dragon, all tacked at 9.4 to 11 kn true wind), Froude-scaled to the J/80. The TWS 6 and 16 tack columns and every gybe row are still "assumption". Distance lost rests on S1/S3 coaching and anecdote. Treat the gates as soft until real logger data (Vakaros, Velocitek or similar) is available.

## Sources

| Id | Citation | URL | Used for | Quality |
|---|---|---|---|---|
| S1 | US Sailing, "Tacking Tips Part II - The Acceleration", 12 Oct 2016 | https://ussailing.org/news/tacking-tips-part-ii-the-acceleration | Keelboat tack loss typically 1 to 2 boat lengths; 2+ lengths if exiting straight to full close-hauled trim | Coaching, qualitative but quantified in lengths |
| S2 | US Sailing, "Tacking Tips Part I - The Turn" | https://ussailing.org/news/tacking-tips-part-i-the-turn | Stop the turn about 5 deg low of course in light air, about 3 deg in moderate, on course in heavy | Coaching |
| S3 | Forum post on measuring tack cost (catsailor.com thread, author sells tack-analysis software) | https://www.catsailor.com/forum/ubbthreads.php/posts/182646 | One 6 kn keelboat: 15 s turn, about 5 s of upwind progress lost; most of the loss is in the acceleration; about 1 boat length per tack in flat water, up to 3 in chop | Anecdotal, one boat |
| S4 | Masuyama Y., Fukasawa T., "Tacking Simulation of Sailing Yachts with New Model of Aerodynamic Force Variation during Tacking Maneuver", SNAME Journal of Sailboat Technology, Article 2011-01 (vol. 2, issue 10) | https://onepetro.org/JST/article/2/10/1/173348/Tacking-Simulation-of-Sailing-Yachts-With-New ; PDF http://higherlogicdownload.s3.amazonaws.com/SNAME/1516f098-2760-4bff-86fa-9ca63a85f102/UploadedImages/2011-01.pdf | Qualitative: full-scale tacks on the 34 ft dynamometer boat Fujin; simulation matches measurement; sails take several seconds to recover to steady-state curves after a tack because of the trim delay | High quality (peer-reviewed, instrumented boats, simulation validated against the measurements). Numbers read from the PDF text and by eye from Figures 11 to 13 (time-history plots, 5 s grid, 35 deg grid), so about +/-1 s, +/-3 deg, +/-3 percent. Text states: Fujin yaw of 90 deg done in 7 to 8 s, speed drops about 30 percent, about 15 s more to recover after the yaw ends. |
| S5 | Spenkuch T., Turnock S.R., Scarponi M., Shenoi R.A., "Real time simulation of tacking yachts: how best to counter the advantage of an upwind yacht", Procedia Engineering 2 (2010) | https://eprints.soton.ac.uk/176515/ | Context only (wind-shadow tactics); no tack loss figures found | Not used for numbers |
| S6 | Spenkuch T., PhD thesis, Univ. of Southampton (2014) | https://eprints.soton.ac.uk/366587/ | Reported to compare modelled and measured tack speed/time loss on three yachts; full text (and the eprints.soton.ac.uk mirror PDFs, retried with several URLs) returned HTTP 401/403 to scripted fetches; the thesis is mainly a Bayesian tactics model, not a tack-loss study | Not read |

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

## Tack targets

Entry on close-hauled at the polar speed (entry speed is the sim's own steady value, so targets are in percent). Durations are from the helm putting the helm over to the new close-hauled heading (course within 3 deg of the target, see S2).

| Metric | TWS 6 | TWS 10 | TWS 16 | Source |
|---|---|---|---|---|
| Tack duration, helm over to new close-hauled heading (s) | 8 to 12 | 6.5 to 10 | 5.5 to 8.5 | TWS 10: S4 (Fujin 7 s, Fair V over 9 s, Sea Dragon 10 s after scaling); 6 and 16: assumption |
| Heading change (deg) | 80 to 95 | 85 to 95 | 80 to 95 | TWS 10: S4 (Fujin about 90 deg; Sea Dragon about 105 deg but it points poorly); 6 and 16: assumption |
| Mean turn rate (deg/s) | 8 to 12 | 10 to 13 | 12 to 16 | TWS 10: S4 (Fujin 13, Sea Dragon 10.5 deg/s after scaling); 6 and 16: assumption |
| Peak turn rate (deg/s) | 13 to 19 | 15 to 19 | 16 to 22 | TWS 10: S4 (Fujin 18, Sea Dragon 15 deg/s after scaling, read off plot slopes); 6 and 16: assumption |
| Minimum speed, percent of entry | 58 to 72 | 63 to 76 | 65 to 78 | TWS 10: S4 (Fujin 72, Sea Dragon 63, Fair V about 75 percent; the S4 text says about 30 percent loss); 6 and 16: assumption, shifted from the 10 kn band. The old 45 to 60 band was too low |
| Time from helm over to 90% of entry speed (s) | 14 to 30 | 11 to 30 | 10 to 25 | TWS 10: S4 (Fujin 11.5 s after scaling; Sea Dragon still at about 80 percent at 30 s, so the upper end is open and weakly sourced); 6 and 16: assumption. Fujin full recovery about 20 s after scaling |
| Distance lost to windward (boat lengths) | 1.5 to 2.5 | 1.0 to 2.0 | 1.0 to 2.0 | 10 kn and 16 kn: S1 (1 to 2 lengths for keelboats; S3 about 1 in flat water); 6 kn upper end: assumption |
| Distance lost to windward (m, 8.0 m boat) | 12 to 20 | 8 to 16 | 8 to 16 | derived from the row above |
| Peak heel excursion (deg, relative to steady heel) | 0 to +3 | 0 to +4 | 0 to +6 | TWS 10: S4 (Fujin about +3 deg over the new steady heel, Sea Dragon none; heel passes zero 0 to 1 s after head-to-wind, steady heel 18 to 25 deg for these cruisers); 6 and 16: assumption |
| Speed at head-to-wind passage, percent of entry | 78 to 88 | 80 to 88 | 82 to 90 | TWS 10: S4 (about 85 percent for Fujin and Sea Dragon; the minimum comes about 4 s after head-to-wind); 6 and 16: assumption |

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

## Use and caveats

- Sourced: the TWS 10 tack rows from S4, plus distance lost from S1/S3 (S3 is one forum anecdote). S4 boats are 6.4 and 10.4 m cruisers with 5 to 6 kn entry speed, scaled by length only, and figures were read by eye. Distance lost was not digitised from S4's trajectory plots.
- Everything else (TWS 6 and 16 tack columns, all gybe rows) is an assumption and was set with no check against measured keelboat data. If a tack run in the sim falls outside a band, that is a prompt to look at the data again, not proof of a sim fault.
- Follow-ups that would remove assumptions: obtain S6 via a browser or library (scripted fetches are blocked); extract distance lost from the S4 trajectory plots (15 m grid); log real J/80 tacks (GPS speed and heading at 10 Hz or better) and replace the bands.
