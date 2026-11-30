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
	var ocean: Ocean = main.get_node("Ocean")
	var panel: SettingsPanel = main.get_node("SettingsPanel")
	panel.set_open(true)
	_check("Sea" in panel.section_titles(), "the panel should have a Sea section")

	panel.wind_sea_toggle.button_pressed = false
	panel.swell_hs_slider.value = 0.0
	_check(is_zero_approx(ocean.spectrum_height()), "no wind sea and no swell should be flat: %f" % ocean.spectrum_height())
	panel.flush_sea()
	_check(boat.ocean == null, "a flat sea should leave the boat without an OceanGpu")

	panel.swell_hs_slider.value = 1.0
	var swell_only: float = ocean.spectrum_height()
	_check(absf(swell_only - 1.0) < 1e-6, "swell alone should give its own Hs: %f" % swell_only)
	panel.swell_hs_slider.value = 2.0
	_check(absf(ocean.spectrum_height() - 2.0) < 1e-6, "raising the swell Hs should raise the spectrum Hs: %f" % ocean.spectrum_height())
	panel.flush_sea()
	_check(boat.ocean != null and absf(boat.ocean.get_significant_height() - 2.0) < 0.05, "the boat's sea should carry the swell")

	panel.swell_hs_slider.value = 0.0
	boat.wind_speed_kn = 12.0
	panel.wind_sea_toggle.button_pressed = true
	var short_fetch: float = 0.0
	panel.fetch_slider.value = 5.0
	short_fetch = ocean.spectrum_height()
	panel.fetch_slider.value = 50.0
	_check(short_fetch > 0.0 and ocean.spectrum_height() > short_fetch, "a longer fetch should grow the wind sea: %f vs %f" % [short_fetch, ocean.spectrum_height()])
	var calm: float = ocean.spectrum_height()
	boat.wind_speed_kn = 20.0
	_check(ocean.spectrum_height() > calm, "a stronger wind should grow the wind sea")
	panel.swell_hs_slider.value = 1.0
	var combined: float = ocean.spectrum_height()
	var wind_only: float = OceanGpu.sea_significant_height(20.0, true, 50000.0, boat.wind_direction_deg, 0.0, 12.0, 270.0, 0.0, 0.0)
	_check(absf(combined - sqrt(wind_only * wind_only + 1.0)) < 1e-6, "wind sea and swell should add in quadrature")

	for i in panel.presets.size():
		var preset: Dictionary = panel.presets[i]
		panel.preset_picker.select(i + 1)
		panel.preset_picker.item_selected.emit(i + 1)
		var name: String = preset["name"]
		_check(ocean.wind_sea_enabled == preset["wind_sea"], "%s: wind sea flag" % name)
		_check(is_equal_approx(ocean.fetch_km, preset["fetch_km"]), "%s: fetch %f" % [name, ocean.fetch_km])
		_check(is_equal_approx(ocean.swell_hs_m, preset["swell_hs_m"]), "%s: swell Hs %f" % [name, ocean.swell_hs_m])
		_check(is_equal_approx(panel.fetch_slider.value, preset["fetch_km"]), "%s: the fetch slider did not follow" % name)
		_check(is_equal_approx(panel.swell_hs_slider.value, preset["swell_hs_m"]), "%s: the swell slider did not follow" % name)
		_check(panel.wind_sea_toggle.button_pressed == preset["wind_sea"], "%s: the toggle did not follow" % name)
		_check(boat.ocean != null, "%s: the preset should give a sea" % name)

	panel.set_open(false)
