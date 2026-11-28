extends SceneTree

var _failed := false


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	_failed = true


func _check(ok: bool, message: String) -> void:
	if not ok:
		_fail(message)


func _initialize() -> void:
	var main = (load("res://scenes/main.tscn") as PackedScene).instantiate()
	root.add_child(main)
	await process_frame
	await process_frame
	_run(main)
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _run(main: Node) -> void:
	var boat: Node3D = main.get_node("Boat")
	var panel: SettingsPanel = main.get_node("SettingsPanel")
	panel.set_open(true)

	_check(panel.presets.size() >= 4, "expected at least 4 presets, got %d" % panel.presets.size())
	_check(panel.preset_picker.item_count == panel.presets.size() + 1, "the picker should list Custom and every preset")

	for i in panel.presets.size():
		var preset: Dictionary = panel.presets[i]
		panel.preset_picker.select(i + 1)
		panel.preset_picker.item_selected.emit(i + 1)
		var name: String = preset["name"]
		_check(is_equal_approx(boat.wind_speed_kn, preset["tws_kn"]), "%s: TWS %f" % [name, boat.wind_speed_kn])
		_check(is_equal_approx(boat.wind_direction_deg, preset["direction_deg"]), "%s: direction %f" % [name, boat.wind_direction_deg])
		_check(is_equal_approx(boat.gust_strength_kn, preset["gust_sigma_kn"]), "%s: gust %f" % [name, boat.gust_strength_kn])
		_check(is_equal_approx(boat.shift_deg, preset["shift_sigma_deg"]), "%s: shift %f" % [name, boat.shift_deg])
		_check(is_equal_approx(panel.tws_slider.value, preset["tws_kn"]), "%s: the TWS slider did not follow" % name)
		_check(is_equal_approx(panel.gust_slider.value, preset["gust_sigma_kn"]), "%s: the gust slider did not follow" % name)
		_check(is_equal_approx(panel.shift_slider.value, preset["shift_sigma_deg"]), "%s: the shift slider did not follow" % name)

	var puffy := panel.presets.size() - 1
	_check(panel.presets[puffy]["name"] == "Puffy offshore" and is_equal_approx(panel.presets[puffy]["tws_kn"], 12.0), "the last preset should be the 12 kn puffy offshore")

	panel.tws_slider.value = 14.0
	_check(is_equal_approx(boat.wind_speed_kn, 14.0), "the TWS slider did not set the wind")
	_check(panel.preset_picker.selected == 0, "moving a slider should select Custom")
	panel.direction_slider.value = 200.0
	_check(is_equal_approx(boat.wind_direction_deg, 200.0), "the direction slider did not set the wind")
	panel.gust_slider.value = 2.5
	_check(is_equal_approx(boat.gust_strength_kn, 2.5), "the gust slider did not set the strength")
	panel.shift_slider.value = 7.0
	_check(is_equal_approx(boat.shift_deg, 7.0), "the shift slider did not set the shift")

	# The gust field really follows the setting: no gusts is a flat grid, strong gusts is not.
	boat.gust_strength_kn = 0.0
	var flat: PackedFloat32Array = boat.get_gust_grid(boat.global_position, 500.0, 8)
	var flat_spread := _spread(flat)
	boat.gust_strength_kn = 4.0
	var gusty: PackedFloat32Array = boat.get_gust_grid(boat.global_position, 500.0, 8)
	_check(flat.size() == 64 and flat_spread < 1e-6, "no gust strength should give a flat grid: %f" % flat_spread)
	_check(_spread(gusty) > 0.05, "gust strength 4 kn should vary the grid: %f" % _spread(gusty))

	panel.set_open(false)


func _spread(values: PackedFloat32Array) -> float:
	var lo := INF
	var hi := -INF
	for v in values:
		lo = minf(lo, v)
		hi = maxf(hi, v)
	return hi - lo
