class_name BoatInput
extends Node
## Turns the input actions of project.godot into SailBoat controls. Bindings are in docs/dev.md.

signal camera_switch_requested
signal mark_drop_requested
signal settings_toggled

const SHEET_RATE := 0.12
const SHEET_FAST_RATE := 0.25
const TRAVELER_RATE := 0.5
const HELM_RAMP_RATE := 0.6
const HELM_FAST_RAMP_RATE := 2.0
const HELM_CENTRE_RATE := 4.0
## About 1 degree of rudder at the 35 degree lock.
const HELM_TAP_STEP := 0.03
## Share of the squared stick curve in the blend with the linear one.
const STICK_EXPO := 0.6
## Hand load, N, below which the pad stays still, and the load at which it rumbles flat out.
const RUMBLE_DEADBAND_N := 15.0
const RUMBLE_FULL_LOAD_N := 120.0
## Re-issued every frame, so a pad that outlives the game or a lost frame falls quiet on its own.
const RUMBLE_DURATION_S := 0.1

@export var boat_path: NodePath
## Cleared by the camera rig while the right stick orbits the camera, so it does not also trim the
## backstay. The backstay keys always work.
var pad_backstay_enabled := true
## Cleared while a UI panel is open so the d-pad and keys act on the UI alone. The settings action
## keeps working so the panel can be closed.
var controls_enabled := true

## Called as (device, weak_magnitude, strong_magnitude, duration). Replaceable so rumble can be
## observed without a pad.
var vibrate_sink: Callable = func(device: int, weak: float, strong: float, duration: float) -> void:
	Input.start_joy_vibration(device, weak, strong, duration)

var _boat: Node
var _key_steer_direction := 0.0
var _stick_active := false


func _ready() -> void:
	_boat = get_node_or_null(boat_path)
	Input.joy_connection_changed.connect(_on_joy_connection_changed)


func _process(delta: float) -> void:
	if _boat == null:
		_boat = get_node_or_null(boat_path)
		if _boat == null:
			return

	if Input.is_action_just_pressed(&"settings_toggle"):
		settings_toggled.emit()
	update_rumble(float(_boat.get_state().get("tiller_load_n", 0.0)), Input.get_connected_joypads())
	if not controls_enabled:
		_boat.tiller = _released_helm(_boat.tiller, delta)
		return

	var fast := Input.is_action_pressed(&"trim_fast")
	var sheet_step := (SHEET_FAST_RATE if fast else SHEET_RATE) * delta
	if Input.is_action_just_pressed(&"helm_centre"):
		_boat.tiller = 0.0
	_boat.tiller = _next_helm(_boat.tiller, delta, fast)
	var select := Input.is_action_pressed(&"jib_sheet_select")
	if not select:
		_boat.mainsheet = _held(_boat.mainsheet, &"mainsheet_in", &"mainsheet_out", sheet_step, 0.0, 1.0)
		var jib_in := Input.get_action_strength(&"jib_sheet_in")
		var jib_out := Input.get_action_strength(&"jib_sheet_out")
		if jib_in != jib_out:
			if _leeward_is_port():
				_boat.jib_sheet_port = clampf(_boat.jib_sheet_port + (jib_in - jib_out) * sheet_step, 0.0, 1.0)
			else:
				_boat.jib_sheet_starboard = clampf(_boat.jib_sheet_starboard + (jib_in - jib_out) * sheet_step, 0.0, 1.0)
	_work_jib_sheets(sheet_step, select)

	_boat.traveler = _held(_boat.traveler, &"traveler_leeward", &"traveler_windward", TRAVELER_RATE * delta, -1.0, 1.0)
	_boat.backstay = clampf(_boat.backstay + _backstay_push() * sheet_step, 0.0, 1.0)
	_boat.jib_car = _held(_boat.jib_car, &"jib_car_aft", &"jib_car_forward", sheet_step, 0.0, 1.0)

	if Input.is_action_just_pressed(&"reef_toggle"):
		_boat.reef = 0.0 if _boat.reef >= 0.5 else 1.0
	if Input.is_action_just_pressed(&"camera_switch"):
		camera_switch_requested.emit()
	if Input.is_action_just_pressed(&"drop_mark"):
		mark_drop_requested.emit()


func _held(value: float, increase: StringName, decrease: StringName, step: float, lo: float, hi: float) -> float:
	var push := Input.get_action_strength(increase) - Input.get_action_strength(decrease)
	return clampf(value + push * step, lo, hi)


# Each jib sheet on its own, for tacking without the crew: a release throws the sheet off at once,
# as a crew lets it run off the winch, and a trim pulls it in at the sheet rate. On a pad, holding
# jib_sheet_select makes the left trigger and bumper the port sheet's trim and release and the
# right pair the starboard sheet's, in place of the mainsheet and the leeward jib sheet.
func _work_jib_sheets(step: float, select: bool) -> void:
	var port_trim := Input.get_action_strength(&"jib_port_trim")
	var starboard_trim := Input.get_action_strength(&"jib_starboard_trim")
	var port_release := Input.is_action_just_pressed(&"jib_port_release")
	var starboard_release := Input.is_action_just_pressed(&"jib_starboard_release")
	if select:
		port_trim = maxf(port_trim, Input.get_action_strength(&"jib_sheet_in"))
		starboard_trim = maxf(starboard_trim, Input.get_action_strength(&"mainsheet_in"))
		port_release = port_release or Input.is_action_just_pressed(&"jib_sheet_out")
		starboard_release = starboard_release or Input.is_action_just_pressed(&"mainsheet_out")
	if port_release:
		_boat.jib_sheet_port = 0.0
	elif port_trim > 0.0:
		_boat.jib_sheet_port = clampf(_boat.jib_sheet_port + port_trim * step, 0.0, 1.0)
	if starboard_release:
		_boat.jib_sheet_starboard = 0.0
	elif starboard_trim > 0.0:
		_boat.jib_sheet_starboard = clampf(_boat.jib_sheet_starboard + starboard_trim * step, 0.0, 1.0)


func _backstay_push() -> float:
	var on := Input.get_action_strength(&"backstay_on")
	var off := Input.get_action_strength(&"backstay_off")
	if pad_backstay_enabled:
		on = maxf(on, Input.get_action_strength(&"backstay_pad_on"))
		off = maxf(off, Input.get_action_strength(&"backstay_pad_off"))
	return on - off


# The stick sets the tiller directly, through an expo curve for fine corrections, and recentres it
# when let go. A key press steps the tiller by HELM_TAP_STEP and holding ramps it; released keys
# leave it where it is, so a small steady angle holds until the helm_centre key zeroes it.
func _next_helm(current: float, delta: float, fast: bool) -> float:
	var stick := Input.get_axis(&"steer_axis_left", &"steer_axis_right")
	if stick != 0.0:
		_stick_active = true
		return clampf(_stick_curve(stick), -1.0, 1.0)
	if _stick_active:
		_stick_active = false
		return 0.0
	var keys := Input.get_axis(&"steer_left", &"steer_right")
	var direction := signf(keys)
	var pressed_now := direction != _key_steer_direction
	_key_steer_direction = direction
	if keys != 0.0 and pressed_now:
		return clampf(current + direction * HELM_TAP_STEP, -1.0, 1.0)
	if keys != 0.0:
		var rate := HELM_FAST_RAMP_RATE if fast else HELM_RAMP_RATE
		return clampf(current + keys * rate * delta, -1.0, 1.0)
	return current


## 0 inside the deadband, rising linearly to 1 at RUMBLE_FULL_LOAD_N, whichever way the load pulls.
static func rumble_strength(load_n: float) -> float:
	return clampf((absf(load_n) - RUMBLE_DEADBAND_N) / (RUMBLE_FULL_LOAD_N - RUMBLE_DEADBAND_N), 0.0, 1.0)


## Shakes every given pad in proportion to the tiller load; with no pads, or load inside the
## deadband, it does nothing.
func update_rumble(load_n: float, pads: Array) -> void:
	var strength := rumble_strength(load_n)
	if strength <= 0.0:
		return
	for device in pads:
		vibrate_sink.call(int(device), strength * 0.5, strength, RUMBLE_DURATION_S)


func _stick_curve(x: float) -> float:
	return (1.0 - STICK_EXPO) * x + STICK_EXPO * x * absf(x)


# The sim keeps running under a panel, so a tiller left over would circle the boat.
func _released_helm(current: float, delta: float) -> float:
	return move_toward(current, 0.0, HELM_CENTRE_RATE * delta)


# awa_deg is positive with the wind over the starboard side, so the jib is to port and the port
# sheet is the loaded one. Dead ahead counts as port so exactly one sheet is ever chosen.
func _leeward_is_port() -> bool:
	var state: Dictionary = _boat.get_state()
	return float(state.get("awa_deg", 0.0)) >= 0.0


# A pad that vanishes while a stick or button is down never sends the release, which would leave
# the action stuck on. An action still held by a key stays held.
func _on_joy_connection_changed(_device: int, connected: bool) -> void:
	if connected:
		return
	for action in InputMap.get_actions():
		if _has_pad_event(action) and Input.is_action_pressed(action) and not _held_by_key(action):
			Input.action_release(action)


func _has_pad_event(action: StringName) -> bool:
	for event in InputMap.action_get_events(action):
		if event is InputEventJoypadButton or event is InputEventJoypadMotion:
			return true
	return false


func _held_by_key(action: StringName) -> bool:
	for event in InputMap.action_get_events(action):
		if event is InputEventKey and Input.is_physical_key_pressed(event.physical_keycode):
			return true
	return false
