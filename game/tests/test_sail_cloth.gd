extends SceneTree

const DT := 1.0 / 60.0
const FRAMES := 300
const BUDGET_US := 2000.0
const CLEW_TOLERANCE_M := 0.02
const REEF_FRAMES_MAX := 1500
const TACK_FRAMES_MAX := 900
const SETTLE_FRAMES := 120
# Bounds on the cloth's extent: a sail that blew up would leave these far behind.
const MAX_EXTENT_M := 20.0
# Deeper than this inside the mast collider counts as tunnelling: the solver may leave a particle
# a little inside between its collision passes.
const MAST_PENETRATION_M := 0.02
const MAIN_SUBSTEP_HZ := 240.0
const JIB_SUBSTEP_HZ := 480.0


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	quit(1)


func _step(boat: SailBoat, cloths: Array, frames: int) -> void:
	for i in frames:
		boat.step_seconds(DT)
		SailCloth.advance_group(cloths, DT)


func _shape_error(boat: SailBoat, cloth: SailCloth) -> String:
	if not cloth.is_active():
		return "%s cloth inactive: %s" % [cloth.sail, cloth.get_last_error()]
	var box: AABB = cloth.get_aabb()
	for v in [box.position, box.size]:
		if not (is_finite(v.x) and is_finite(v.y) and is_finite(v.z)):
			return "%s cloth bounds not finite: %s" % [cloth.sail, box]
	if box.size.length() > MAX_EXTENT_M:
		return "%s cloth spread to %s" % [cloth.sail, box]
	var states: PackedInt32Array = cloth.get_telltale_states()
	var want_count := 8 if cloth.sail == "main" else 6
	if states.size() != want_count:
		return "%s has %d telltales, want %d" % [cloth.sail, states.size(), want_count]
	for state in states:
		if state < 0 or state > 3:
			return "%s telltale state %d out of range" % [cloth.sail, state]
	var pose: Dictionary = boat.get_sail_pose(cloth.sail)
	var want: Vector3 = boat.to_global(pose["clew_local"])
	var got := cloth.get_clew_global()
	if got.distance_to(want) > CLEW_TOLERANCE_M:
		return "%s clew at %s, the sheet puts it at %s" % [cloth.sail, got, want]
	return ""


func _initialize() -> void:
	if not ClassDB.class_exists("SailCloth"):
		_fail("class SailCloth is not registered")
		return
	var packed: PackedScene = load("res://scenes/boat.tscn")
	var boat: SailBoat = packed.instantiate()
	root.add_child(boat)
	await process_frame
	if not boat.is_active():
		_fail("boat inactive: " + boat.get_last_error())
		return
	var main: SailCloth = boat.get_node("Visual/MainCloth")
	var jib: SailCloth = boat.get_node("Visual/JibCloth")
	var cloths := [main, jib]
	for cloth in cloths:
		if not (cloth.material_override is ShaderMaterial):
			_fail("%s cloth has no sail ShaderMaterial" % cloth.sail)
			return
	# The test drives the boat and the cloth itself so every frame is exactly one cloth step, the
	# cost of a frame at 60 fps.
	boat.set_process(false)
	for cloth in cloths:
		cloth.set_process(false)

	boat.wind_speed_kn = 12.0
	boat.mainsheet = 0.7
	boat.jib_sheet_port = 0.7
	boat.jib_sheet_starboard = 0.7
	_step(boat, cloths, FRAMES)
	for cloth in cloths:
		var error := _shape_error(boat, cloth)
		if not error.is_empty():
			_fail(error)
			return
		var strips: Array = boat.get_sail_strips(cloth.sail)
		var loads: Array = cloth.get_strip_loads()
		if strips.size() != 3 or loads.size() != strips.size():
			_fail("%s: %d strips, %d loads" % [cloth.sail, strips.size(), loads.size()])
			return
		var loaded := false
		for l in loads:
			loaded = loaded or absf(l["pressure_pa"]) > 1.0
		if not loaded:
			_fail("%s cloth carries no pressure: %s" % [cloth.sail, loads])
			return
	for pair in [[main, MAIN_SUBSTEP_HZ], [jib, JIB_SUBSTEP_HZ]]:
		var cloth: SailCloth = pair[0]
		var rate: float = cloth.get_effective_substep_hz()
		if not is_equal_approx(rate, pair[1]):
			_fail("%s cloth substeps at %.1f Hz, want %.0f" % [cloth.sail, rate, pair[1]])
			return
	# The sails step in parallel, so the frame pays the wall time of the group, not the sum.
	var cost: float = main.group_cost_us
	if not is_equal_approx(cost, jib.group_cost_us):
		_fail("main and jib were not advanced as one group")
		return
	print("cloth: main %d particles at %.0f Hz %.0f us CPU, jib %d particles at %.0f Hz %.0f us CPU, %.0f us wall per frame" % [
		main.get_particle_count(), main.get_effective_substep_hz(), main.frame_cost_us,
		jib.get_particle_count(), jib.get_effective_substep_hz(), jib.frame_cost_us, cost])
	# The budget is for the release build; a Debug extension, with asserts and -O1, would only
	# measure the build type.
	if not SailCloth.is_release_build():
		print("cloth budget of %.0f us not checked: the extension is not a release build" % BUDGET_US)
	elif cost >= BUDGET_US:
		_fail("cloth costs %.0f us of wall time per frame, budget %.0f" % [cost, BUDGET_US])
		return

	boat.wind_speed_kn = 20.0
	boat.mainsheet = 0.0
	boat.jib_sheet_port = 0.0
	boat.jib_sheet_starboard = 0.0
	_step(boat, cloths, FRAMES)
	for cloth in cloths:
		var error := _shape_error(boat, cloth)
		if not error.is_empty():
			_fail("flogging in 20 kn: " + error)
			return

	boat.mainsheet = 0.7
	boat.jib_sheet_port = 0.7
	boat.jib_sheet_starboard = 0.7
	boat.tiller = 1.0
	var jib_side := signf(float(boat.get_state()["jib_angle_deg"]))
	var crossed_at := -1
	var clearance := INF
	var frame := 0
	while frame < TACK_FRAMES_MAX and (crossed_at < 0 or frame < crossed_at + SETTLE_FRAMES):
		_step(boat, cloths, 1)
		if crossed_at < 0 and signf(float(boat.get_state()["jib_angle_deg"])) == -jib_side:
			crossed_at = frame
		clearance = minf(clearance, jib.get_min_mast_clearance())
		frame += 1
	boat.tiller = 0.0
	if crossed_at < 0:
		_fail("hard over: the jib did not cross in %d frames" % TACK_FRAMES_MAX)
		return
	if clearance < -MAST_PENETRATION_M:
		_fail("hard over: a jib particle went %.3f m inside the mast" % -clearance)
		return
	print("hard over: jib crossed after %d frames, least mast clearance %.3f m" % [crossed_at, clearance])
	for cloth in cloths:
		var error := _shape_error(boat, cloth)
		if not error.is_empty():
			_fail("hard over: " + error)
			return

	boat.reef = 1.0
	var frames := 0
	while not main.is_reefed_mesh() and frames < REEF_FRAMES_MAX:
		_step(boat, cloths, 1)
		frames += 1
	if not main.is_reefed_mesh():
		_fail("main cloth not on the reefed mesh %d frames after reefing" % frames)
		return
	_step(boat, cloths, 10)
	var error := _shape_error(boat, main)
	if not error.is_empty():
		_fail("reefed: " + error)
		return
	print("reefed mesh after %d frames" % frames)

	boat.queue_free()
	await process_frame
	print("PASS")
	quit(0)
