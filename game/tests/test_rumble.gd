extends SceneTree

var _failed := false
var _calls: Array = []


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	_failed = true


func _check(ok: bool, message: String) -> void:
	if not ok:
		_fail(message)


func _record(device: int, weak: float, strong: float, duration: float) -> void:
	_calls.append({"device": device, "weak": weak, "strong": strong, "duration": duration})


func _strong_for(input: BoatInput, load_n: float, pads: Array) -> float:
	_calls.clear()
	input.update_rumble(load_n, pads)
	if _calls.is_empty():
		return 0.0
	return float(_calls[0]["strong"])


func _initialize() -> void:
	var input := BoatInput.new()
	input.vibrate_sink = _record

	_check(_strong_for(input, 0.0, [0]) == 0.0, "no load should not rumble")
	_check(_calls.is_empty(), "no load should not call the sink")
	_check(_strong_for(input, BoatInput.RUMBLE_DEADBAND_N * 0.9, [0]) == 0.0, "load inside the deadband should not rumble")

	var previous := 0.0
	for load_n in [30.0, 60.0, 90.0, 110.0]:
		var strong := _strong_for(input, load_n, [0])
		_check(strong > previous, "rumble %f at %f N should exceed %f" % [strong, load_n, previous])
		previous = strong
	_check(previous <= 1.0, "rumble should not exceed 1, got %f" % previous)
	_check(_strong_for(input, BoatInput.RUMBLE_FULL_LOAD_N * 3.0, [0]) == 1.0, "a heavy load should rumble flat out")
	_check(is_equal_approx(_strong_for(input, -60.0, [0]), _strong_for(input, 60.0, [0])), "rumble should not depend on the side of the load")

	_calls.clear()
	input.update_rumble(100.0, [])
	_check(_calls.is_empty(), "no gamepad should make rumble a no-op")

	_calls.clear()
	input.update_rumble(100.0, [2, 3])
	_check(_calls.size() == 2 and _calls[1]["device"] == 3, "every connected pad should be driven")

	input.free()
	if _failed:
		quit(1)
		return
	print("PASS")
	quit(0)
