extends SceneTree

const TOLERANCE := 0.02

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
	var puffs: PuffTexture = main.get_node("PuffTexture")
	boat.gust_strength_kn = 3.0
	boat.shift_deg = 5.0
	boat.step_seconds(5.0)
	puffs.refresh()

	var n := puffs.resolution
	_check(puffs.texture != null and puffs.texture.get_width() == n and puffs.texture.get_height() == n, "the texture is missing or the wrong size")
	var rect := puffs.rect
	var centre := Vector3(rect.x + rect.z * 0.5, 0.0, rect.y + rect.w * 0.5)
	var grid: PackedFloat32Array = boat.get_gust_grid(centre, puffs.size_m, n)
	_check(grid.size() == n * n, "the grid has %d cells" % grid.size())

	var lo := INF
	var hi := -INF
	for v in grid:
		lo = minf(lo, v)
		hi = maxf(hi, v)
	_check(hi - lo > 0.1, "the gust field should vary over the texture: %f" % (hi - lo))

	# Cell (col, row) of the core grid: x east, row 0 south. The texture is read at the Godot
	# point of that cell's centre, and the grid is asked again for that point on its own, so an
	# axis flip in the texture cannot cancel against one in the grid.
	var cell := puffs.size_m / n
	var cells := [Vector2i(64, 64), Vector2i(10, 100), Vector2i(100, 10), Vector2i(20, 30), Vector2i(110, 90)]
	for c: Vector2i in cells:
		var core_x := (rect.x + rect.z * 0.5) + (c.x + 0.5) * cell - puffs.size_m * 0.5
		var core_y := -(rect.y + rect.w * 0.5) + (c.y + 0.5) * cell - puffs.size_m * 0.5
		var point: Vector3 = SailBoat.core_to_godot_point(core_x, core_y, 0.0)
		var from_texture := puffs.ratio_at(point)
		var from_grid: float = grid[c.y * n + c.x]
		_check(absf(from_texture - from_grid) < 1e-4, "cell %s: texture %f, grid %f" % [c, from_texture, from_grid])
		var local: PackedFloat32Array = boat.get_gust_grid(point, 1.0, 1)
		_check(local.size() == 1 and absf(from_texture - local[0]) < TOLERANCE, "cell %s at %s: texture %f, point sample %f" % [c, point, from_texture, local[0] if local.size() == 1 else NAN])

	# Water material receives the texture.
	var material := (main.get_node("Environment/Water") as MeshInstance3D).material_override as ShaderMaterial
	_check(material.get_shader_parameter("puff_tex") == puffs.texture, "the water does not hold the puff texture")
	_check(material.get_shader_parameter("puff_rect") == rect, "the water does not hold the puff rect")
