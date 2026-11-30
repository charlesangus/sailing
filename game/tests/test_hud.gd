extends SceneTree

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


func _frames(count: int) -> void:
	for i in count:
		await process_frame


func _tap(press: Callable, release: Callable) -> void:
	press.call()
	await _frames(2)
	release.call()
	await _frames(2)


func _initialize() -> void:
	var main = (load("res://scenes/main.tscn") as PackedScene).instantiate()
	root.add_child(main)
	await _frames(4)
	await _run(main)
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _check_trim_cues() -> void:
	var state := {"main_aoa_deg": 25.0, "main_optimum_aoa_deg": 25.0}
	_check(is_zero_approx(Hud.trim_error_deg(state, "main")), "an optimal sail should have no trim error")
	_check(is_nan(Hud.trim_error_deg(state, "jib")), "a missing sail should have no trim error")
	state["main_aoa_deg"] = -30.0
	_check(is_equal_approx(Hud.trim_error_deg(state, "main"), 5.0), "the trim error should use |AoA|")
	_check(Hud.trim_cue(0.0) == Hud.Cue.OK and Hud.trim_cue(5.0) == Hud.Cue.OK, "within the band is ok")
	_check(Hud.trim_cue(Hud.TRIM_LUFF_ERROR_DEG - 0.1) == Hud.Cue.LUFF, "below the band is luff")
	_check(Hud.trim_cue(Hud.TRIM_STALL_ERROR_DEG + 0.1) == Hud.Cue.STALL, "above the band is stall")
	_check(Hud.trend_arrow(0.5) == "↑" and Hud.trend_arrow(-0.5) == "↓" and Hud.trend_arrow(0.0) == "–", "trend arrows are wrong")
	var visual := BoatVisual.new()
	visual._main_material = StandardMaterial3D.new()
	_check(visual._sail_colour({"main_aoa_deg": 25.0, "main_optimum_aoa_deg": 25.0}, "main") == BoatVisual.SAIL_COLOUR, "an optimal sail should be plain")
	_check(visual._sail_colour({"main_aoa_deg": 40.0, "main_optimum_aoa_deg": 25.0}, "main") == BoatVisual.STALL_COLOUR, "a stalled sail should be tinted")
	_check(visual._sail_colour({"main_aoa_deg": 10.0, "main_optimum_aoa_deg": 25.0}, "main") == BoatVisual.LUFF_COLOUR, "a luffing sail should be tinted")
	visual.free()


func _run(main: Node) -> void:
	_check_trim_cues()
	var boat: Node3D = main.get_node("Boat")
	var hud: Hud = main.get_node("Hud")
	var panel: SettingsPanel = main.get_node("SettingsPanel")
	_check(not hud.visible, "the HUD should start hidden")
	hud.visible = true

	# Readout follows the sim.
	hud.refresh()
	var text_before := hud.readout.text
	_check("BSP" in text_before and "camera chase" in text_before, "readout is missing fields: %s" % text_before)
	var bsp_before: float = boat.get_state()["bsp_kn"]
	boat.step_seconds(20.0)
	var bsp_after: float = boat.get_state()["bsp_kn"]
	_check(bsp_before > 5.0, "the boat should start at speed: %f kn" % bsp_before)
	# A centred helm does not hold the start's beam reach: weather helm rounds the boat up, and the
	# rudder's load eases the tiller a little to leeward, which rounds it up further. By 20 s it is
	# near TWA 60 at about 5 kn, so the floor only checks that it is still sailing.
	_check(bsp_after > 2.5, "the boat did not keep sailing: %f -> %f" % [bsp_before, bsp_after])
	var hud_state: Dictionary = boat.get_state()
	_check(Hud.trim_cue(Hud.trim_error_deg(hud_state, "main")) != Hud.Cue.STALL, "the main should not read stalled at the start: %f" % Hud.trim_error_deg(hud_state, "main"))
	_check(hud.main_meter != null and hud.jib_meter != null and not is_nan(hud.main_meter.error_deg), "the trim meters should show an error")
	await create_timer(0.3).timeout
	_check(hud.readout.text != text_before, "the readout did not update on its own")
	hud.refresh()
	var bsp_line := "BSP %5.2f kn" % float(boat.get_state()["bsp_kn"])
	_check(hud.readout.text.contains(bsp_line), "the readout does not show '%s': %s" % [bsp_line, hud.readout.text])
	_check(boat.get_step_time_us() > 0.0, "the step time is not positive")
	_check(hud.readout.text.contains("step"), "no step time line")

	# Toggle with the key and the pad button.
	_check(hud.visible, "the HUD should start visible")
	await _tap(func(): _key(KEY_H, true), func(): _key(KEY_H, false))
	_check(not hud.visible, "key H should hide the HUD")
	await _tap(func(): _key(KEY_H, true), func(): _key(KEY_H, false))
	_check(hud.visible, "key H should show the HUD")
	await _tap(func(): _pad_button(JOY_BUTTON_BACK, true), func(): _pad_button(JOY_BUTTON_BACK, false))
	_check(not hud.visible, "pad Back should hide the HUD")
	await _tap(func(): _pad_button(JOY_BUTTON_BACK, true), func(): _pad_button(JOY_BUTTON_BACK, false))
	_check(hud.visible, "pad Back should show the HUD")

	# Settings panel through both devices.
	_check(not panel.is_open(), "the panel should start closed")
	await _tap(func(): _key(KEY_ESCAPE, true), func(): _key(KEY_ESCAPE, false))
	_check(panel.is_open(), "Escape should open the panel")
	var focus := panel.get_viewport().gui_get_focus_owner()
	_check(focus != null and panel.is_ancestor_of(focus), "the panel should take UI focus")
	await _tap(func(): _key(KEY_ESCAPE, true), func(): _key(KEY_ESCAPE, false))
	_check(not panel.is_open(), "Escape should close the panel")
	await _tap(func(): _pad_button(JOY_BUTTON_START, true), func(): _pad_button(JOY_BUTTON_START, false))
	_check(panel.is_open(), "pad Start should open the panel")
	await _tap(func(): _pad_button(JOY_BUTTON_START, true), func(): _pad_button(JOY_BUTTON_START, false))
	_check(not panel.is_open(), "pad Start should close the panel")

	# Sliders drive the sim.
	panel.set_open(true)
	panel.tws_slider.value = 17.5
	_check(is_equal_approx(boat.wind_speed_kn, 17.5), "the TWS slider did not set the wind: %f" % boat.wind_speed_kn)
	panel.direction_slider.value = 123.0
	_check(is_equal_approx(boat.wind_direction_deg, 123.0), "the direction slider did not set the wind: %f" % boat.wind_direction_deg)
	_check(panel.tws_slider.max_value == 30.0 and panel.direction_slider.max_value == 359.0, "slider ranges are wrong")

	# Pad navigation: the d-pad adjusts the focused slider and moves between controls.
	panel.tws_slider.grab_focus()
	var tws_before: float = boat.wind_speed_kn
	var traveler_before: float = boat.traveler
	await _tap(func(): _pad_button(JOY_BUTTON_DPAD_RIGHT, true), func(): _pad_button(JOY_BUTTON_DPAD_RIGHT, false))
	_check(boat.wind_speed_kn > tws_before, "the d-pad should raise the TWS slider")
	await _tap(func(): _pad_button(JOY_BUTTON_DPAD_UP, true), func(): _pad_button(JOY_BUTTON_DPAD_UP, false))
	_check(is_equal_approx(boat.traveler, traveler_before), "the d-pad should not move the traveler while the panel is open")
	_check(panel.get_viewport().gui_get_focus_owner() != panel.tws_slider, "d-pad up should move focus off the first slider")
	panel.set_open(false)

	# Sections.
	var before := panel.section_titles().size()
	var body := Label.new()
	body.text = "extra"
	var header := panel.register_section("Extra", body)
	_check(panel.section_titles().size() == before + 1 and "Extra" in panel.section_titles(), "register_section did not add a section")
	_check(body.is_inside_tree(), "the section body is not in the tree")
	header.button_pressed = false
	_check(not body.visible, "collapsing a section should hide its body")
	panel.register_section("Extra", Label.new())
	_check(panel.section_titles().size() == before + 1, "registering a title twice should replace it")
