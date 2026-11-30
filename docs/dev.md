# Developer guide

## Stack

C++20 physics core (`core/`, static library `sailcore`) with no Godot dependency, wrapped by a godot-cpp GDExtension (`gdext/`). A CLI (`cli/`, binary `sailsim`) serves headless harnesses. Python tooling lives in `tools/` and runs in the repo's `.venv`. Core tests are doctest, run through ctest. Linux only.

## Prerequisites

- Linux x86_64
- g++ 13 or newer (C++20)
- python3 with the `venv` module
- git, curl

No system CMake or Godot is needed. `tools/bootstrap.sh` installs pinned CMake and Ninja into `.venv` and downloads the pinned Godot editor and export templates into `tools/godot/`, verifying their SHA-512 checksums (versions are in `tools/godot.lock`). Network access is required for bootstrap and for the first configure, which fetches Eigen (MPL 2.0), doctest (MIT), nlohmann/json (MIT) and stb (stb_image, MIT or public domain, at the licensee's choice).

## Bootstrap, build and test

```sh
git clone --recursive <repo-url> sailing
cd sailing
# or, in an existing clone: git submodule update --init --recursive

tools/bootstrap.sh
export PATH="$PWD/.venv/bin:$PATH"   # or call .venv/bin/cmake and .venv/bin/ctest directly

cmake --preset dev
cmake --build --preset dev
ctest --preset dev
tools/run_godot_tests.sh
```

`tools/run_godot_tests.sh` expects the `dev` build to exist: it runs `build/dev/cli/sailsim` and the GDExtension library, then runs each `game/tests/*.gd` headless under the bootstrapped Godot.

When the bootstrapped Godot exists at configure time, the build ends by running `tools/import_game.sh`, which seeds `game/.godot/extension_list.cfg` and imports the project headless so the `SailBoat` class and the `class_name` globals are registered; a fresh clone then runs `tools/godot/godot --path game res://scenes/main.tscn` straight after the build. Re-run `tools/import_game.sh` by hand after adding a `class_name` script, or after bootstrapping Godot into a tree that was configured without it. `tools/run_godot_tests.sh` runs it too.

The first build compiles godot-cpp from source, which takes about 15 minutes on 4 cores. Later builds are incremental, and CI relies on a ccache cache to avoid that cost on most runs.

The `release` preset (`cmake --preset release`, `cmake --build --preset release`) builds an optimised core, CLI and GDExtension with tests off. The Godot test script uses the `dev` build.

The `bench` preset (`cmake --preset bench`, `cmake --build --preset bench`, `ctest --preset bench`) builds the core, CLI and tests in Release without godot-cpp, in about a minute. Use it for `build/bench/cli/sailsim bench --boat data/boats/j80` and for the step-cost budget test. Other builds mark that test with doctest's skip decorator: ctest does not list it, and a direct run of `sailcore_tests` counts it as skipped.

The milestone gate is `ctest --preset bench -L slow`. It runs the polar regression (`core/tests/test_j80_polar.cpp`): TWS 10 kn at TWA 45, 90 and 135 deg, sailed with the stored trims in `data/boats/j80/polar_regression.json` and no trim search, each point required to settle and to land within 5% of the reference polar (ORC certificate up to 75 deg, Python-VPP above, linear in TWA). It is Release-only like the budget test, so `ctest --preset dev` neither lists nor runs it; plain `ctest --preset bench` runs it with everything else, which costs a few seconds, and `-L slow` runs it alone. Its TWA is the course's, heading plus leeway, like every polar TWA. Refresh the stored trims from `sim_polar.csv` when the calibrated polar is regenerated; the current ones are from the polar with heel-dependent hull yaw (weather helm).

Build output goes to `build/<preset>/`.

## Layout

- `core/` - physics core (`sailcore`), headers in `core/include/sail/`, doctest tests in `core/tests/`
- `cli/` - `sailsim` command-line harness
- `gdext/` - godot-cpp GDExtension (`sailgd`) exposing the core to Godot
- `game/` - Godot project, with headless tests in `game/tests/`
- `tools/` - bootstrap, Godot pin (`godot.lock`) and test runner scripts
- `data/` - boat data; arrives later as `data/boats/j80/`
- `docs/` - documentation
- `extern/` - git submodules (`godot-cpp`)

## Conventions

### Physics rules

- SI units throughout the core.
- Fixed physics step of 200 Hz inside the core. The core owns its accumulator; Godot's physics engine is not used for the boat.
- Visual systems (cloth, rigging, ocean rendering, telltales) are one-way: they read sim state and never feed back into it.
- The physics never reads GPU data. The ocean shares its spectrum with the GPU, never the reverse.
- Determinism: given a seed and inputs, a run is reproducible on the same build.

### Frames

- Core world frame: right-handed, x east, y north, z up, water plane z = 0.
- Hull frame: dossier data and meshes use the hull frame: x forward, y to port, z up, origin at the hull's DWL midship on the centreline.
- Rigid-body state: the state's position is the CG's world position. Body-frame vectors (velocities, wrenches) are expressed in axes parallel to the hull frame, about the CG. The hydrostatics module maps mesh vertices with `HydrostaticParams::reference_point`, the CG in hull-frame coordinates.
- The GDExtension converts to Godot's Y-up, -Z-forward frame at the boundary, and nowhere else. Scripts that need a core point, a compass direction or the hull axes in Godot terms use the static `SailBoat` helpers `core_to_godot_point(x, y, z)`, `godot_to_core_point(v)`, `compass_dir(bearing_deg)`, `core_to_godot_basis()` and `hull_to_local_basis()`, all built from `gdext/src/frames.hpp`.
- `SailBoat.get_state()` is cached: it is rebuilt only after a step, reset, wind or control change and returned read-only, so any number of readers per frame cost one build.

### Boat data

Everything boat-specific lives in `data/boats/j80/` (JSON/CSV/OBJ, with a source and confidence for every number) and is loaded at runtime. Nothing J/80-specific is hard-coded in the core; the sail layer is data-driven and supports any number of sails.

### Bay terrain

`data/scenes/bay/heightmap.png` (16-bit greyscale, 1024 x 1024 at 4 m/px) and its `meta.json` are generated by `tools/scene/make_bay.py`; `meta.json` documents the pixel-to-world mapping, the height encoding, the bilinear sampling the core uses for bathymetry, and the boat's start. The game reads them from `res://data/scenes/` through the configure-time link and builds the mesh in `game/scripts/terrain_builder.gd` (`game/scenes/bay_terrain.tscn`).

```
.venv/bin/pip install -r tools/scene/requirements.txt
.venv/bin/python -I tools/scene/make_bay.py --seed 7   # writes data/scenes/bay/
.venv/bin/python -I tools/scene/make_bay.py --check    # byte-compares a fresh generation, runs the sanity checks
```

The same seed gives a byte-identical PNG; its sha256 is recorded in `meta.json`. Bump `GENERATOR_VERSION` in the script whenever a change alters the output.

## Game input

Actions are declared in `game/project.godot` and read by `game/scripts/boat_input.gd`, which sets the controls of the `SailBoat` at its `boat_path` each frame. Every action is bound on both devices except helm centre and fast trim, which the pad does not need. Held controls move at a fixed rate, scaled by the trigger or stick strength on a pad. Holding Shift (`trim_fast`) moves the tiller ramp and the sheet, backstay and jib car controls at their fast rates.

| Action | Keyboard | Gamepad | Effect |
| --- | --- | --- | --- |
| steer left / right | A, D or Left, Right | left stick X | tiller; right turns the boat to starboard. A tap nudges 0.03 (about 1 degree), a hold ramps 0.6 per s (2 per s with Shift), released keys leave it where it is; the stick goes through an expo curve and centres when let go |
| helm centre | V | none; the stick centres itself | sets the tiller to zero |
| fast trim | Shift (held) | none | fast rate for the tiller ramp, sheets, backstay and jib car |
| mainsheet in / out | W / S | right trigger / right bumper | 0.12 of travel per s, 0.25 with Shift |
| jib sheet in / out | E / Q | left trigger / left bumper | leeward jib sheet, 0.12 of travel per s, 0.25 with Shift |
| port jib sheet trim / release | 2 / 1 | hold B, then left trigger / left bumper | trim 0.12 per s (0.25 with Shift); release throws the sheet off to 0 at once. For tacking with the crew's jib handling off; works in either mode |
| starboard jib sheet trim / release | 9 / 0 | hold B, then right trigger / right bumper | as the port sheet; while B is held the triggers and bumpers leave the mainsheet and leeward jib sheet alone |
| traveler windward / leeward | R / F | d-pad up / down | 0.5 per s over -1..1 |
| backstay on / off | T / G | right stick up / down, chase mode only | 0.12 per s, 0.25 with Shift (an in/out pair, not a toggle) |
| jib car forward / aft | Z / X | d-pad left / right | 0.25 per s |
| reef toggle | B | A | shakes out or reefs |
| camera switch | C | Y | `camera_switch_requested` signal; the camera rig cycles chase, orbit, helm |
| orbit or look left / right | J / L, right mouse drag | right stick X (orbit and helm modes) | orbit 2 rad per s; helm look 2 rad per s, 100 degrees each side |
| orbit or look up / down | I / K, right mouse drag | right stick Y (orbit and helm modes) | orbit 1 rad per s, 5 to 85 degrees; helm look 1 rad per s, 40 down to 30 up |
| zoom in / out | `=` / `-`, mouse wheel | right / left stick click (R3 / L3) | exponential, 6 to 80 m; orbit mode only |
| drop mark | Space | X | `mark_drop_requested` signal |
| settings panel | Esc | Start | `settings_toggled` signal; the panel sets `BoatInput.controls_enabled` false while open so the d-pad and keys act on the UI only |
| debug HUD (starts hidden) | H | Back (Select) | `toggle_hud` action, handled by `hud.gd` |
| instruments | N | none | `toggle_instruments` action, handled by `instruments.gd` |
| helm level horizon | O | none | `helm_level_horizon` action, handled by `camera_rig.gd`; a comfort toggle that keeps the helm camera's horizon level |

Debug HUD: `game/scripts/hud.gd` shows BSP, TWS/TWD/TWA (and course TWA), AWS/AWA, heel, leeway, rudder, every control position, sail luff/stall/backed flags, crew, seabed contacts when aground, the camera mode and `SailBoat.get_step_time_us()` (wall time per fixed step, mean over the last simulated second). The text refreshes at 10 Hz. The dial shows the true wind (blue) and apparent wind (yellow) relative to the bow.

Trim panel: `game/scripts/trim_panel.gd` sits bottom-right and is always shown. It draws mainsheet, traveler (centred, signed), backstay, the active (leeward) jib sheet, jib car and reef as bars, and the jib crew mode (auto or manual, trimming). It reads `get_controls()` and `get_state()`.

Instruments: `game/scripts/instruments.gd` sits bottom-left and starts shown; N hides it. It shows BSP, the polar target and % of it, VMG, TWA/TWS, AWA/AWS and heel, each damped with a first-order lag (speeds 1 s, angles 0.8 s, heel 0.5 s); angles damp along the shorter arc, so AWA crossing 0 in a tack never swings through 180. BSP is `bsp_signed_kn`, negative in sternway, and VMG and % polar follow its sign. The target is `target_bsp_kn`, bilinear in `sim_polar.csv` (`sail::PolarTable`) at the TWS and the course TWA, which is how the polar's `twa_deg` was held; a boat with no polar file, or a malformed one (logged as an error), sails on with `has_polar` false and shows "—" for target and %. Values damped while the panel is hidden are dropped, so it shows current values at once when shown again. A windex on the masthead points to where the apparent wind comes from.

Tiller load and rumble: `controls.json`'s tiller arm is a spring-damper between the hand and the tiller (`sail::Tiller`), so the rudder's hinge moment bends the tiller off the commanded position by M / (k L^2), and `get_state()` has `tiller_command_deg` (where the hand holds it), `rudder_angle_deg` (where the tiller and blade are) and `tiller_load_n` (the hand's load, signed like the hinge moment). The boat visual draws the tiller at the rudder angle and a translucent hand marker at the commanded angle. Pads rumble with the load: nothing below 15 N, rising linearly to full at 120 N either way, in 0.1 s pulses; with no pad connected it does nothing.

Settings panel: `game/scripts/settings_panel.gd` is a stack of collapsible sections; `register_section(title, control)` adds one. Wind is the first: a preset picker (Custom plus the entries of `data/wind/presets.json`: name, tws_kn, direction_deg, gust_sigma_kn, shift_sigma_deg, puff_scale_m) and sliders for TWS 0 to 30 kn, direction 0 to 359, gust strength 0 to 6 kn and wind shift 0 to 20 degrees; moving a slider selects Custom. Crew follows with the auto jib switch (see Jib crew below). `SailBoat` wraps its log-profile wind in the core `GustWind`; `gust_strength_kn`, `shift_deg` and `puff_scale_m` set it, and `get_gust_grid(centre, size_m, n)` returns the speed ratio grid (core row order, row 0 south). The sim is not paused while the panel is open, so wind changes show immediately and `BoatInput` keeps polling the action that closes the panel. Vertical focus neighbours form a ring; sliders change with left/right (keys or d-pad).

Puffs on the water: `game/scripts/puff_texture.gd` bakes that grid at 10 Hz into a 128 by 128 float texture (1024 m around the boat, image row 0 north) and sets `puff_tex` and `puff_rect` (min world x, z, extent in Godot's frame) on the water material; `ocean_surface.gdshader` darkens and roughens the surface where the ratio is above 1 and lightens and smooths it in lulls.

Ocean surface: the `Water` node (`game/scripts/water.gd`) draws a camera-centred clipmap (`ocean_mesh.gd`: a 0.5 m grid then 8 rings, each doubling cell and extent, out to 8 km) with `ocean_surface.gdshader`, which snaps each level to its own world lattice and morphs each level's outer quarter onto the next one's so the levels share boundary vertices. It is displaced by the `Ocean` node's cascade textures, sampled at the undisplaced world x, z; each cascade fades out with distance (and, for normals and foam, with pixel footprint), the waves fade in over the first 1.5 m of baked water depth so land has none, and the far surface blends into the horizon colour. Foam shows where the summed Jacobian drops below 0.7, with no persistence between frames. Without a sea, or without a RenderingDevice, the surface is the flat calm-water look. A camera dipped below a crest sees the underside, shaded from below; the camera is not clamped. For a sea state until a settings UI exists: run with `-- --hs=1.5` (optionally `--tp=6`), set `hs_m` on the `Ocean` node, or press F8 in game to cycle Hs 0, 0.3, 1.5 and 3 m; each gives a JONSWAP sea from the wind direction, with the core's wind-sea peak period for that Hs and wind unless given. A sailing boat keeps its state through a sea change; a boat restarted on a sea starts raised by the wave height under it.

Helm: the tiller holds its position by default, like a real one. A steer key press steps it by 0.03 (about 1 degree of the 35 degree lock), whatever the frame rate, and holding the key then ramps it at 0.6 per s (about 21 degrees of rudder per s), or 2 per s with Shift. Released keys leave it where it is, so a small steady angle holds; V (helm centre) zeroes it. The stick sets the tiller directly (deadzone 0.15, rescaled) through the curve `0.4 x + 0.6 x |x|`, so small corrections are fine, and releasing it centres the tiller. While the settings panel is open the stick and keys are ignored and the tiller centres at 4 per s so the boat does not circle under it.

Trim cues: `get_state()` has `main_optimum_aoa_deg` and `jib_optimum_aoa_deg`, the angle of attack of the sail's coefficient table at the current apparent wind. The HUD and sail colours use the trim error, |AoA| minus that optimum: LUFF below -8 degrees, STALL above +8, ok between (`Hud.TRIM_LUFF_ERROR_DEG`, `Hud.TRIM_STALL_ERROR_DEG`). Each sail has a meter with the optimum at the centre, luff to the left, and the BSP line shows a trend arrow from the last 2 s. The core's own `luffing` and `stalled` flags no longer drive the cues.

Jib sheet: it acts on the sheet of the side the jib is on. `awa_deg >= 0` (wind over the starboard side) is starboard tack with the jib to port, so the port sheet is driven; otherwise the starboard sheet.

Jib crew: `SailBoat.crew_auto_jib` (on by default; the settings panel's Crew section, "Crew tacks the jib") picks the core `JibCrewMode` of `BoatSim::set_jib_crew_mode`. In auto the crew calls a tack or gybe when the AWA at the rig (mast-normal plane) changes sign by more than 2 degrees, past head to wind or past dead downwind; it then eases the old sheet to 0 over 0.5 s and brings the new one to the old sheet's last setting at a constant rate taking 2 s (`JibCrewParams`), while the player's jib keys keep working the leeward sheet. In manual the player releases and trims each sheet. In both modes the jib backs: once the wind crosses, it stays on its old side, pressed against the old sheet, until that sheet lets the clew reach the centreline (on the J/80, eased below about 0.91), and `get_state()` reports `jib_backed`. The crew mass moves across in either mode. `BoatSim`'s own default is off, the jib crossing with the wind whatever the windward sheet says, which the polars and calibration runs that set both sheets alike rely on. `get_state()` also has `crew_auto_jib` and `jib_crew_trimming`.

Cameras: `game/scripts/camera_rig.gd` holds three modes. Chase sits 16 m behind and 5 m above the boat on a heading followed by a critically damped spring (0.3 s time constant, with the heading's rate fed forward so a steady turn does not lag), and rolls by 30% of the boat's heel. Orbit circles the boat at 22 m and 20 degrees to start, with the limits above, and the camera stays above the water. Helm is a camera on the hull frame, 0.5 m to the windward side of the tiller and 1.65 m above the flotation plane (1 m over the deck), looking 8 degrees down; right mouse drag, the right stick or J / L / I / K look around (100 degrees to each side). It rides the boat's heel, pitch and heave, with the horizon free to tilt, but its attitude follows with a 0.15 s head-stabilising lag (relative to the heading, so a turn is not smeared). Past 15 degrees of heel the view glances to leeward by a quarter of the excess, up to 8 degrees. O (`helm_level_horizon`) is a comfort toggle that takes out the roll, keeping the horizon level; the camera still rides heave and pitch.

The right stick is the backstay on a pad in chase mode only: the rig clears `BoatInput.pad_backstay_enabled` in orbit and helm modes, where the stick orbits or looks around instead. A pad player trims the backstay from the chase camera; the backstay keys work in every mode. The pad backstay is the separate actions `backstay_pad_on` and `backstay_pad_off`.

A pad unplugged while an input is held has its held actions released, so the keyboard keeps working and nothing sticks. Every action with a pad binding in the input map is covered, so new actions need no list kept by hand.
