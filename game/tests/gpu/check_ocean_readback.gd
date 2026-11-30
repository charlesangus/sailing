extends SceneTree

## Reads the GPU cascades back and checks them against the core's CPU heightfield. Needs a
## RenderingDevice, so it cannot run headless; on a box without a display, run it under Xvfb:
##   xvfb-run -a tools/godot/godot --path game --rendering-driver vulkan --audio-driver Dummy \
##       --script res://tests/gpu/check_ocean_readback.gd
## from the repo root. Prints PASS and exits 0 on success.

const TOLERANCE_M := 0.02
## At the undisplaced grid point both sides read the same field, so only float rounding separates them.
const SMOOTH_TOLERANCE_M := 0.002
const HS_M := 1.5
const TP_S := 6.0
const FROM_DEG := 225.0
const SEED := 11
## s, on a 50 Hz update instant of the heightfield, so the CPU reads an exact field, not a blend.
const T_S := 37.42
## Texels on the 64^2 physics grid (every fourth of 256), so the CPU reads grid values unblended.
const TEXELS: Array[Vector2i] = [Vector2i(0, 0), Vector2i(40, 212), Vector2i(128, 64), Vector2i(236, 152)]

var _failed := false


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	_failed = true


func _initialize() -> void:
	var ocean := Ocean.new()
	root.add_child(ocean)
	await process_frame
	if not ocean.is_supported():
		printerr("FAIL: the ocean has no GPU pipeline (%s); this check needs a RenderingDevice" % ocean.last_error())
		quit(1)
		return
	var sea := OceanGpu.new()
	if not sea.configure(HS_M, TP_S, FROM_DEG, SEED):
		printerr("FAIL: the sea did not configure")
		quit(1)
		return
	ocean.set_sea(sea)
	ocean.update(T_S)
	for cascade in 2:
		_check_cascade(ocean, sea, cascade)
	ocean.queue_free()
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)


func _check_cascade(ocean: Ocean, sea: OceanGpu, cascade: int) -> void:
	var n := Ocean.RESOLUTION
	var cell: float = sea.get_patch_m(cascade) / n
	var data := ocean.read_displacement(cascade)
	if data.size() != 4 * n * n:
		_fail("cascade %d: read back %d floats" % [cascade, data.size()])
		return
	var largest_shift := 0.0
	for texel in TEXELS:
		var at := 4 * (texel.y * n + texel.x)
		var displacement := Vector3(data[at], data[at + 1], data[at + 2])
		var height := displacement.y
		var point := Vector3(texel.x * cell, 0.0, texel.y * cell)
		var smooth: float = sea.reference_height(cascade, point, T_S, false)
		var shifted := point + Vector3(displacement.x, 0.0, displacement.z)
		var choppy: float = sea.reference_height(cascade, shifted, T_S, true)
		largest_shift = maxf(largest_shift, Vector2(displacement.x, displacement.z).length())
		print("cascade %d texel %s: GPU h %.4f d (%.4f, %.4f), CPU smooth %.4f, CPU choppy at the displaced point %.4f" % [
			cascade, texel, height, displacement.x, displacement.z, smooth, choppy])
		if absf(height - smooth) > SMOOTH_TOLERANCE_M:
			_fail("cascade %d texel %s: GPU height %.4f, CPU %.4f" % [cascade, texel, height, smooth])
		if absf(height - choppy) > TOLERANCE_M:
			_fail("cascade %d texel %s: GPU height %.4f, CPU %.4f at the GPU-displaced point" % [
				cascade, texel, height, choppy])
	if largest_shift < 1e-3:
		_fail("cascade %d: no horizontal displacement at any checked texel" % cascade)
