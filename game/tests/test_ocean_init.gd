extends SceneTree

## The shared sea state and the GPU ocean's setup. Headless runs have no RenderingDevice, so the
## pipeline part is skipped there; tests/gpu/check_ocean_readback.gd checks the GPU output itself.

const SHADERS := ["res://shaders/ocean/evolve.glsl", "res://shaders/ocean/fft.glsl", "res://shaders/ocean/output.glsl"]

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
	var sea := _check_sea()
	_check_shaders()
	if sea != null:
		_check_boat(main.get_node("Boat"), sea)
		await _check_pipeline(main.get_node("Boat"), sea)
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _check_sea() -> OceanGpu:
	var sea := OceanGpu.new()
	_check(not sea.is_configured(), "a new OceanGpu is configured")
	if not sea.configure(1.2, 6.0, 225.0, 7):
		_fail("the sea did not configure")
		return null
	_check(sea.is_configured(), "the sea is not configured")
	var n: int = sea.get_resolution()
	_check(n == Ocean.RESOLUTION and sea.get_cascade_count() == Ocean.CASCADES, "the core grid does not match the GPU's")
	var patches := [512.0, 128.0, 32.0]
	for c in Ocean.CASCADES:
		_check(sea.get_h0(c).size() == 2 * n * n, "cascade %d holds %d floats" % [c, sea.get_h0(c).size()])
		_check(is_equal_approx(sea.get_patch_m(c), patches[c]), "cascade %d patch %f m" % [c, sea.get_patch_m(c)])
	_check(absf(sea.get_significant_height() - 1.2) < 0.01, "Hs %f m" % sea.get_significant_height())
	_check(sea.get_choppiness() == 1.0 and sea.get_gravity() > 9.7, "choppiness or gravity off")
	var lo := INF
	var hi := -INF
	for i in 16:
		var h: float = sea.reference_height(0, Vector3(i * 9.0, 0.0, -i * 5.0), 3.0, true)
		lo = minf(lo, h)
		hi = maxf(hi, h)
	_check(hi - lo > 0.1 and hi - lo < 4.0, "the reference heights span %f m" % (hi - lo))
	return sea


func _check_shaders() -> void:
	for path: String in SHADERS:
		var file := load(path) as RDShaderFile
		if file == null:
			_fail("cannot load " + path)
			continue
		var error := file.get_spirv().compile_error_compute
		_check(error.is_empty() and file.get_spirv().bytecode_compute.size() > 0, "%s: %s" % [path, error])


func _check_boat(boat: Node3D, sea: OceanGpu) -> void:
	var spot: Vector3 = boat.position
	boat.reset_boat(spot, 0.0, 3.0)
	var flat_y: float = boat.position.y
	boat.step_seconds(0.5)
	var before: float = boat.get_sim_time()
	boat.ocean = sea
	_check(boat.get_ocean() == sea, "the boat does not hold the sea")
	_check(boat.is_active(), "the boat is inactive on the sea: %s" % boat.get_last_error())
	_check(boat.get_sim_time() == before, "a sea change restarted a sailing boat")
	_check(boat.get_state().get("bsp_mps", 0.0) > 1.5, "a sea change stopped a sailing boat")
	boat.step_seconds(1.0)
	_check(absf(boat.get_sim_time() - before - 1.0) < 0.01, "sim time %f s after 1 s" % boat.get_sim_time())
	var state: Dictionary = boat.get_state()
	_check(state.get("active", false) and is_finite(state.get("heel_deg", NAN)), "the boat did not sail on the sea")

	boat.reset_boat(spot, 0.0, 0.0)
	var under: float = boat.get_physics_water_heights(PackedVector3Array([spot]))[0]
	_check(absf(under) > 1e-3, "the test spot should sit off the mean level, at %f m" % under)
	_check(absf(boat.position.y - flat_y - under) < 1e-3, "a restart on the sea should raise the hull by the wave height %f m, got %f m" % [under, boat.position.y - flat_y])


func _check_pipeline(boat: Node3D, sea: OceanGpu) -> void:
	var ocean := Ocean.new()
	ocean.boat_path = boat.get_path()
	root.add_child(ocean)
	await process_frame
	if not ocean.is_supported():
		print("SKIP: no RenderingDevice (%s), GPU pipeline not created" % ocean.last_error())
		ocean.queue_free()
		return
	await process_frame
	_check(ocean.time_s > 0.0, "the ocean did not evolve to the boat's time")
	_check(ocean.patch_sizes.size() == Ocean.CASCADES, "the ocean did not take the boat's sea")
	_check(ocean.displacement_texture.texture_rd_rid.is_valid(), "no displacement texture")
	_check(ocean.slope_texture.texture_rd_rid.is_valid() and ocean.jacobian_texture.texture_rd_rid.is_valid(), "no slope or Jacobian texture")
	var data := ocean.read_displacement(0)
	_check(data.size() == 4 * Ocean.RESOLUTION * Ocean.RESOLUTION, "read back %d floats" % data.size())
	var peak := 0.0
	for v in data:
		peak = maxf(peak, absf(v))
	_check(peak > 0.05 and peak < 10.0, "displacement peak %f m" % peak)
	ocean.queue_free()
