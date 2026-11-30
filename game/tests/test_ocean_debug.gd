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
	var debug: OceanDebug = main.get_node("OceanDebug")
	_check(not debug.is_enabled(), "the overlay should start off")

	var points := debug.grid_points()
	_check(points.size() == OceanDebug.GRID * OceanDebug.GRID, "grid size %d" % points.size())
	var flat: PackedFloat32Array = boat.get_physics_water_heights(points)
	_check(flat.size() == points.size(), "one height per point")
	for h in flat:
		_check(h == 0.0, "flat water should read 0, got %f" % h)

	ocean.apply_sea_state(1.5, 0.0)
	_check(boat.ocean != null, "the sea should reach the boat")
	boat.step_seconds(2.0)
	var a: PackedFloat32Array = boat.get_physics_water_heights(points)
	var b: PackedFloat32Array = boat.get_physics_water_heights(points)
	_check(a.size() == points.size(), "one height per point on a sea")
	var spread := 0.0
	for h in a:
		_check(is_finite(h), "non-finite height")
		spread = maxf(spread, absf(h))
	_check(spread > 0.01, "a sea should read non-zero heights, max %f" % spread)
	_check(a == b, "the same sim time should give the same heights")

	debug.set_enabled(true)
	_check(debug.is_enabled(), "enabling should show the overlay")
	_check(debug.refresh(), "refresh should reach the boat")
	debug.set_enabled(false)
	_check(not debug.is_enabled(), "disabling should hide the overlay")
