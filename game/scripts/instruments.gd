class_name Instruments
extends CanvasLayer
## Sailing instrument panel: BSP, AWA/AWS, TWA/TWS, heel, VMG, polar target BSP and percent of
## polar, damped like masthead electronics. Read-only on the boat. The toggle_instruments action
## shows and hides it.
##
## Every BSP-derived field (BSP, VMG, percent of polar) uses the speed along the heading, so
## all three go negative together in sternway.

## Damping time constants in seconds, the time to reach 63 percent of a step.
const SPEED_TAU_S := 1.0
const ANGLE_TAU_S := 0.8
const HEEL_TAU_S := 0.5
## Below this target speed a percent of polar is meaningless.
const MIN_TARGET_KN := 0.1
const NO_VALUE := "—"

@export var boat_path: NodePath

var readout: Label

var _boat: Node
var _shown := {}


## Fraction of the way a damped value moves towards its input in `delta_s`, independent of the
## frame rate: two steps of delta/2 move it exactly as far as one step of delta.
static func damping_alpha(delta_s: float, tau_s: float) -> float:
	if tau_s <= 0.0:
		return 1.0
	return 1.0 - exp(-maxf(delta_s, 0.0) / tau_s)


static func damp(current: float, target: float, delta_s: float, tau_s: float) -> float:
	return current + (target - current) * damping_alpha(delta_s, tau_s)


## Damps an angle in degrees along the short way round, so a value crossing 0 or 180 degrees never
## sweeps the long way. The result is in [-180, 180].
static func damp_angle(current_deg: float, target_deg: float, delta_s: float, tau_s: float) -> float:
	var step := wrapf(target_deg - current_deg, -180.0, 180.0)
	return wrapf(current_deg + step * damping_alpha(delta_s, tau_s), -180.0, 180.0)


## Speed made good to the wind, knots: positive upwind progress, from the signed BSP and the
## true wind angle.
static func vmg_kn(bsp_signed_kn: float, twa_deg: float) -> float:
	return bsp_signed_kn * cos(deg_to_rad(twa_deg))


## BSP as a percent of the polar target, or NAN when there is no usable target. Negative in
## sternway.
static func percent_of_polar(bsp_signed_kn: float, target_kn: float) -> float:
	if is_nan(target_kn) or target_kn < MIN_TARGET_KN:
		return NAN
	return 100.0 * bsp_signed_kn / target_kn


static func format_value(value: float, format: String) -> String:
	return NO_VALUE if is_nan(value) else format % value


func _ready() -> void:
	_boat = get_node_or_null(boat_path)
	var root := MarginContainer.new()
	root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	root.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_LEFT)
	root.grow_vertical = Control.GROW_DIRECTION_BEGIN
	root.add_theme_constant_override("margin_left", 8)
	root.add_theme_constant_override("margin_bottom", 8)
	add_child(root)

	readout = Label.new()
	var font := SystemFont.new()
	font.font_names = PackedStringArray(["monospace"])
	readout.add_theme_font_override("font", font)
	readout.add_theme_font_size_override("font_size", 18)
	readout.add_theme_color_override("font_outline_color", Color.BLACK)
	readout.add_theme_constant_override("outline_size", 4)
	readout.mouse_filter = Control.MOUSE_FILTER_IGNORE
	root.add_child(readout)
	readout.text = ""
	visibility_changed.connect(_on_visibility_changed)


func _process(delta: float) -> void:
	if _boat == null or not visible:
		return
	update_from_state(_boat.get_state(), delta)


# Values damped while hidden are stale, so the first sample after showing again snaps.
func _on_visibility_changed() -> void:
	if not visible:
		_shown.clear()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed(&"toggle_instruments"):
		visible = not visible
		get_viewport().set_input_as_handled()


## Advances the damped values by `delta_s` towards the state's and redraws the text. The first
## sample after the boat becomes active, or after the sim time goes backwards, is taken as is.
func update_from_state(state: Dictionary, delta_s: float) -> void:
	if not state.get("active", false):
		_shown.clear()
		readout.text = "no boat"
		return
	if _shown.is_empty() or float(state.get("time_s", 0.0)) < float(_shown["time_s"]):
		_shown = _snap(state)
	else:
		_shown = _advance(_shown, state, delta_s)
	readout.text = _text(_shown, state)


func displayed() -> Dictionary:
	return _shown


func _snap(state: Dictionary) -> Dictionary:
	return {
		"time_s": float(state.get("time_s", 0.0)),
		"bsp": float(state["bsp_signed_kn"]),
		"awa": float(state["awa_deg"]),
		"aws": float(state["aws_kn"]),
		"twa": float(state["twa_deg"]),
		"tws": float(state["tws_kn"]),
		"heel": float(state["heel_deg"]),
		"target": float(state.get("target_bsp_kn", NAN)),
	}


func _advance(shown: Dictionary, state: Dictionary, delta_s: float) -> Dictionary:
	var target_kn := float(state.get("target_bsp_kn", NAN))
	var damped_target: float = shown["target"]
	damped_target = target_kn if is_nan(target_kn) or is_nan(damped_target) else damp(damped_target, target_kn, delta_s, SPEED_TAU_S)
	return {
		"time_s": float(state.get("time_s", 0.0)),
		"bsp": damp(shown["bsp"], float(state["bsp_signed_kn"]), delta_s, SPEED_TAU_S),
		"awa": damp_angle(shown["awa"], float(state["awa_deg"]), delta_s, ANGLE_TAU_S),
		"aws": damp(shown["aws"], float(state["aws_kn"]), delta_s, SPEED_TAU_S),
		"twa": damp_angle(shown["twa"], float(state["twa_deg"]), delta_s, ANGLE_TAU_S),
		"tws": damp(shown["tws"], float(state["tws_kn"]), delta_s, SPEED_TAU_S),
		"heel": damp(shown["heel"], float(state["heel_deg"]), delta_s, HEEL_TAU_S),
		"target": damped_target,
	}


func _text(shown: Dictionary, state: Dictionary) -> String:
	var bsp: float = shown["bsp"]
	var twa: float = shown["twa"]
	var target: float = shown["target"]
	var lines: Array[String] = []
	lines.append("BSP %s kn   target %s kn   %s %% polar" % [
		format_value(bsp, "%5.2f"), format_value(target, "%5.2f"), format_value(percent_of_polar(bsp, target), "%4.0f")])
	lines.append("VMG %s kn" % format_value(vmg_kn(bsp, twa), "%5.2f"))
	lines.append("TWA %s   TWS %s kn" % [format_value(twa, "%6.1f"), format_value(shown["tws"], "%5.1f")])
	lines.append("AWA %s   AWS %s kn" % [format_value(shown["awa"], "%6.1f"), format_value(shown["aws"], "%5.1f")])
	lines.append("heel %s" % format_value(shown["heel"], "%5.1f"))
	return "\n".join(lines)
