extends SceneTree

const EPSILON := 1e-4

var _failed := false


func _check(ok: bool, message: String) -> void:
	if not ok:
		printerr("FAIL: " + message)
		_failed = true


func _frames(count: int) -> void:
	for i in count:
		await process_frame


func _state(overrides: Dictionary) -> Dictionary:
	var state := {
		"active": true, "awa_deg": 40.0, "crew_auto_jib": true, "jib_crew_trimming": false,
		"mainsheet": 0.0, "traveler": 0.0, "backstay": 0.0, "jib_sheet_port": 0.0,
		"jib_sheet_starboard": 0.0, "jib_car": 0.0, "reef": 0.0,
	}
	state.merge(overrides, true)
	return state


func _initialize() -> void:
	await _run()
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _run() -> void:
	var main = (load("res://scenes/main.tscn") as PackedScene).instantiate()
	root.add_child(main)
	await _frames(4)
	var boat: Node3D = main.get_node("Boat")
	var panel: TrimPanel = main.get_node("TrimPanel")
	var hud: Hud = main.get_node("Hud")
	_check(panel.visible and not hud.visible, "the panel should replace the HUD by default")

	panel.update_from_state(_state({"mainsheet": 0.3, "backstay": 0.6, "jib_car": 0.45, "reef": 1.0}))
	_check(absf(panel.bars["mainsheet"].value - 0.3) < EPSILON, "mainsheet bar")
	_check(absf(panel.bars["backstay"].value - 0.6) < EPSILON, "backstay bar")
	_check(absf(panel.bars["jib_car"].value - 0.45) < EPSILON, "jib car bar")
	_check(absf(panel.bars["reef"].value - 1.0) < EPSILON, "reef bar")

	panel.update_from_state(_state({"traveler": -0.5}))
	_check(panel.bars["traveler"].signed_range and absf(panel.bars["traveler"].value + 0.5) < EPSILON, "a negative traveler should read negative")
	panel.update_from_state(_state({"traveler": 0.75}))
	_check(absf(panel.bars["traveler"].value - 0.75) < EPSILON, "a positive traveler should read positive")

	var sheets := {"jib_sheet_port": 0.2, "jib_sheet_starboard": 0.8}
	panel.update_from_state(_state(sheets.merged({"awa_deg": 40.0})))
	_check(absf(panel.bars["jib_sheet"].value - 0.2) < EPSILON, "wind over starboard should show the port sheet")
	panel.update_from_state(_state(sheets.merged({"awa_deg": -40.0})))
	_check(absf(panel.bars["jib_sheet"].value - 0.8) < EPSILON, "wind over port should show the starboard sheet")

	panel.update_from_state(_state({"crew_auto_jib": false}))
	_check(panel.mode_label.text.contains("manual"), "manual crew mode: " + panel.mode_label.text)
	panel.update_from_state(_state({"crew_auto_jib": true, "jib_crew_trimming": true}))
	_check(panel.mode_label.text.contains("auto") and panel.mode_label.text.contains("trimming"), "auto trimming mode: " + panel.mode_label.text)

	boat.mainsheet = 0.62
	boat.traveler = -0.4
	boat.backstay = 0.35
	boat.jib_car = 0.7
	await _frames(3)
	_check(absf(panel.bars["mainsheet"].value - 0.62) < 0.01, "mainsheet bar did not follow the boat: %f" % panel.bars["mainsheet"].value)
	_check(absf(panel.bars["traveler"].value + 0.4) < 0.01, "traveler bar did not follow the boat: %f" % panel.bars["traveler"].value)
	_check(absf(panel.bars["backstay"].value - 0.35) < 0.01, "backstay bar did not follow the boat")
	_check(absf(panel.bars["jib_car"].value - 0.7) < 0.01, "jib car bar did not follow the boat")
	main.queue_free()
