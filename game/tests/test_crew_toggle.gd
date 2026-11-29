extends SceneTree

const STEP := 0.1

var _failed := false


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	_failed = true


func _check(ok: bool, message: String) -> void:
	if not ok:
		_fail(message)


func _key(code: Key, pressed: bool) -> void:
	var e := InputEventKey.new()
	e.physical_keycode = code
	e.keycode = code
	e.pressed = pressed
	Input.parse_input_event(e)
	Input.flush_buffered_events()


func _pad_button(index: JoyButton, pressed: bool) -> void:
	var e := InputEventJoypadButton.new()
	e.button_index = index
	e.pressed = pressed
	Input.parse_input_event(e)
	Input.flush_buffered_events()


func _pad_axis(axis: JoyAxis, value: float) -> void:
	var e := InputEventJoypadMotion.new()
	e.axis = axis
	e.axis_value = value
	Input.parse_input_event(e)
	Input.flush_buffered_events()


func _initialize() -> void:
	var main = (load("res://scenes/main.tscn") as PackedScene).instantiate()
	root.add_child(main)
	await process_frame
	await process_frame
	await _run(main)
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _sheets(boat: Node, port: float, starboard: float) -> void:
	boat.set_controls_from_dictionary({"jib_sheet_port": port, "jib_sheet_starboard": starboard})


# Calls the input node by hand in the frame of the press, so just-pressed releases are seen, then
# lets two frames pass so the press is no longer just-pressed for the next hold.
func _hold(input: Node, press: Callable, release: Callable, seconds: float) -> void:
	press.call()
	for i in int(round(seconds / STEP)):
		input._process(STEP)
	release.call()
	await process_frame
	await process_frame


func _run(main: Node) -> void:
	var boat: Node3D = main.get_node("Boat")
	var input: Node = main.get_node("Boat/BoatInput")
	var panel: SettingsPanel = main.get_node("SettingsPanel")
	_check(boat.is_active(), "boat did not load: " + boat.get_last_error())
	boat.set_process(false)
	input.set_process(false)

	_check(panel.section_titles().has("Crew"), "the settings panel has no Crew section")
	_check(boat.crew_auto_jib, "the crew should handle the jib by default")
	panel.set_open(true)
	_check(panel.crew_auto_jib_toggle.button_pressed, "the Crew switch should show auto on opening")
	panel.crew_auto_jib_toggle.button_pressed = false
	_check(not boat.crew_auto_jib, "switching Crew off did not put the SailBoat in manual")
	boat.step_seconds(0.1)
	_check(not boat.get_state().get("crew_auto_jib", true), "get_state should report manual")
	panel.crew_auto_jib_toggle.button_pressed = true
	_check(boat.crew_auto_jib, "switching Crew on did not put the SailBoat back in auto")
	panel.crew_auto_jib_toggle.button_pressed = false
	panel.set_open(false)
	boat.crew_auto_jib = true
	panel.set_open(true)
	_check(panel.crew_auto_jib_toggle.button_pressed, "the Crew switch should follow the SailBoat")
	panel.crew_auto_jib_toggle.button_pressed = false
	panel.set_open(false)
	_check(not boat.crew_auto_jib and input.controls_enabled, "closing the panel should leave manual and the controls on")

	# Keyboard: 1 / 2 release / trim the port sheet, 0 / 9 the starboard.
	_sheets(boat, 0.5, 0.5)
	await _hold(input, func(): _key(KEY_2, true), func(): _key(KEY_2, false), 1.0)
	_check(boat.jib_sheet_port > 0.55 and is_equal_approx(boat.jib_sheet_starboard, 0.5), "key 2 should trim the port sheet alone: %f %f" % [boat.jib_sheet_port, boat.jib_sheet_starboard])
	await _hold(input, func(): _key(KEY_9, true), func(): _key(KEY_9, false), 1.0)
	_check(boat.jib_sheet_starboard > 0.55, "key 9 should trim the starboard sheet: %f" % boat.jib_sheet_starboard)
	var starboard: float = boat.jib_sheet_starboard
	await _hold(input, func(): _key(KEY_1, true), func(): _key(KEY_1, false), STEP)
	_check(is_zero_approx(boat.jib_sheet_port) and is_equal_approx(boat.jib_sheet_starboard, starboard), "key 1 should release the port sheet alone: %f %f" % [boat.jib_sheet_port, boat.jib_sheet_starboard])
	await _hold(input, func(): _key(KEY_0, true), func(): _key(KEY_0, false), STEP)
	_check(is_zero_approx(boat.jib_sheet_starboard), "key 0 should release the starboard sheet: %f" % boat.jib_sheet_starboard)

	# Pad: with B held the left trigger / bumper work the port sheet, the right pair the starboard,
	# and the mainsheet is left alone.
	_sheets(boat, 0.5, 0.5)
	boat.mainsheet = 0.5
	_pad_button(JOY_BUTTON_B, true)
	await _hold(input, func(): _pad_axis(JOY_AXIS_TRIGGER_LEFT, 1.0), func(): _pad_axis(JOY_AXIS_TRIGGER_LEFT, 0.0), 1.0)
	await _hold(input, func(): _pad_axis(JOY_AXIS_TRIGGER_RIGHT, 1.0), func(): _pad_axis(JOY_AXIS_TRIGGER_RIGHT, 0.0), 0.5)
	_check(boat.jib_sheet_port > 0.55 and boat.jib_sheet_starboard > 0.52, "B + triggers should trim each sheet: %f %f" % [boat.jib_sheet_port, boat.jib_sheet_starboard])
	_check(is_equal_approx(boat.mainsheet, 0.5), "B + right trigger moved the mainsheet: %f" % boat.mainsheet)
	await _hold(input, func(): _pad_button(JOY_BUTTON_LEFT_SHOULDER, true), func(): _pad_button(JOY_BUTTON_LEFT_SHOULDER, false), STEP)
	_check(is_zero_approx(boat.jib_sheet_port) and boat.jib_sheet_starboard > 0.52, "B + LB should release the port sheet alone")
	await _hold(input, func(): _pad_button(JOY_BUTTON_RIGHT_SHOULDER, true), func(): _pad_button(JOY_BUTTON_RIGHT_SHOULDER, false), STEP)
	_check(is_zero_approx(boat.jib_sheet_starboard), "B + RB should release the starboard sheet")
	_check(is_equal_approx(boat.mainsheet, 0.5), "B + RB moved the mainsheet: %f" % boat.mainsheet)
	_pad_button(JOY_BUTTON_B, false)

	# The sheets the player sets are what the sim sails with.
	_sheets(boat, 0.9, 0.0)
	boat.step_seconds(0.2)
	_check(is_equal_approx(boat.jib_sheet_port, 0.9), "manual mode should leave the sheets as set: %f" % boat.jib_sheet_port)
