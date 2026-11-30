extends SceneTree

const EPSILON := 1e-4

var _failed := false


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	_failed = true


func _check(ok: bool, message: String) -> void:
	if not ok:
		_fail(message)


func _frames(count: int) -> void:
	for i in count:
		await process_frame


func _key(code: Key, pressed: bool) -> void:
	var e := InputEventKey.new()
	e.physical_keycode = code
	e.keycode = code
	e.pressed = pressed
	Input.parse_input_event(e)
	Input.flush_buffered_events()


func _initialize() -> void:
	_check_damping()
	_check_derived_values()
	await _check_scene()
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _check_damping() -> void:
	var tau := Instruments.ANGLE_TAU_S
	# Frame-rate independence: one 0.1 s step equals ten 0.01 s steps.
	var coarse := Instruments.damp(0.0, 10.0, 0.1, tau)
	var fine := 0.0
	for i in 10:
		fine = Instruments.damp(fine, 10.0, 0.01, tau)
	_check(absf(coarse - fine) < EPSILON, "damping depends on the frame rate: %f vs %f" % [coarse, fine])
	_check(is_equal_approx(Instruments.damp(3.0, 3.0, 0.1, tau), 3.0), "a settled value should not move")
	_check(is_equal_approx(Instruments.damp(0.0, 10.0, 0.0, tau), 0.0), "a zero step should not move")

	# Long enough (7 tau) that only ~0.1% of a step remains, and the analytic residual is checked too.
	var dt := 0.016
	var steps := ceili(7.0 * tau / dt)
	var residual := exp(-steps * dt / tau)

	# A tack from +10 to -10 degrees passes through 0, never through 180.
	var angle := 10.0
	for i in steps:
		angle = Instruments.damp_angle(angle, -10.0, dt, tau)
		_check(absf(angle) <= 10.0 + EPSILON, "tack swung out to %f deg" % angle)
	_check(absf(angle - (-10.0 + 20.0 * residual)) < EPSILON, "tack off the analytic value: %f" % angle)
	_check(absf(angle + 10.0) < 0.1, "tack did not settle: %f" % angle)

	# 350 to 10 degrees crosses 0, not 180.
	var crossing := 350.0
	var smallest := 360.0
	var largest := -360.0
	for i in steps:
		crossing = Instruments.damp_angle(crossing, 10.0, dt, tau)
		smallest = minf(smallest, crossing)
		largest = maxf(largest, crossing)
		_check(absf(crossing) <= 20.0 + EPSILON, "350 to 10 swung near 180: %f" % crossing)
	_check(smallest > -20.0 - EPSILON and largest <= 10.0 + EPSILON, "350 to 10 left [-20, 10]: %f..%f" % [smallest, largest])
	_check(absf(crossing - (10.0 - 20.0 * residual)) < EPSILON, "350 to 10 off the analytic value: %f" % crossing)
	_check(absf(crossing - 10.0) < 0.1, "350 to 10 did not settle: %f" % crossing)

	# Across the 180 seam the short way also holds.
	var seam := 170.0
	for i in steps:
		seam = Instruments.damp_angle(seam, -170.0, dt, tau)
		_check(absf(seam) >= 170.0 - EPSILON, "170 to -170 swung near 0: %f" % seam)
	var seam_expected := wrapf(190.0 - 20.0 * residual, -180.0, 180.0)
	_check(absf(angle_difference(deg_to_rad(seam), deg_to_rad(seam_expected))) < deg_to_rad(EPSILON), "170 to -170 off the analytic value: %f" % seam)
	_check(absf(rad_to_deg(angle_difference(deg_to_rad(seam), deg_to_rad(-170.0)))) < 0.1, "170 to -170 did not settle: %f" % seam)


func _check_derived_values() -> void:
	_check(is_equal_approx(Instruments.vmg_kn(6.0, 45.0), 6.0 * cos(deg_to_rad(45.0))), "VMG upwind")
	_check(Instruments.vmg_kn(6.0, 135.0) < 0.0, "VMG downwind should be negative")
	_check(is_equal_approx(Instruments.percent_of_polar(4.5, 5.0), 90.0), "percent of polar")
	_check(Instruments.percent_of_polar(-1.0, 5.0) < 0.0, "sternway percent of polar should be negative")
	_check(is_nan(Instruments.percent_of_polar(4.0, NAN)), "no target means no percent")
	_check(is_nan(Instruments.percent_of_polar(4.0, 0.0)), "a zero target means no percent")
	_check(Instruments.format_value(NAN, "%5.2f") == Instruments.NO_VALUE, "NAN should format as the placeholder")


func _check_scene() -> void:
	var main = (load("res://scenes/main.tscn") as PackedScene).instantiate()
	root.add_child(main)
	await _frames(4)
	var boat: Node3D = main.get_node("Boat")
	var panel: Instruments = main.get_node("Instruments")
	var state: Dictionary = boat.get_state()
	_check(state.get("has_polar", false), "the J80 should have a polar")
	_check(state.has("target_bsp_kn") and float(state["target_bsp_kn"]) > 1.0, "the polar target is missing or tiny")
	_check(state.has("bsp_signed_kn") and float(state["bsp_signed_kn"]) > 0.0, "the boat should start moving forward")

	panel.update_from_state(state, 0.016)
	var text := panel.readout.text
	for field in ["BSP", "VMG", "TWA", "TWS", "AWA", "AWS", "heel", "target", "polar"]:
		_check(text.contains(field), "the panel is missing '%s': %s" % [field, text])
	_check(not text.contains(Instruments.NO_VALUE), "a sailing boat should have every field: %s" % text)

	# Sternway: every BSP-derived field goes negative together.
	var astern := state.duplicate()
	astern["bsp_signed_kn"] = -1.0
	var fresh: Instruments = (load("res://scenes/instruments.tscn") as PackedScene).instantiate()
	root.add_child(fresh)
	await process_frame
	fresh.update_from_state(astern, 0.016)
	var shown := fresh.displayed()
	_check(float(shown["bsp"]) < 0.0, "sternway BSP should be negative")
	_check(fresh.readout.text.contains("-1.00 kn"), "sternway BSP not shown negative: %s" % fresh.readout.text)
	_check(Instruments.percent_of_polar(float(shown["bsp"]), float(shown["target"])) < 0.0, "sternway percent should be negative")
	fresh.queue_free()

	_check(panel.visible, "the instruments should start visible")
	var hud: Node = main.get_node("Hud")
	var hud_was_visible: bool = hud.visible
	await _frames(2)
	_key(KEY_N, true)
	await _frames(2)
	_key(KEY_N, false)
	await _frames(2)
	_check(not panel.visible, "key N should hide the instruments")
	_check(panel.displayed().is_empty(), "hiding the instruments should drop the damped values")
	_key(KEY_N, true)
	await _frames(2)
	_key(KEY_N, false)
	await _frames(2)
	_check(panel.visible, "key N should show the instruments")
	_check(hud.visible == hud_was_visible, "the instruments toggle must not touch the debug HUD")
