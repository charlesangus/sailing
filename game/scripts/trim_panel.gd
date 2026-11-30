class_name TrimPanel
extends CanvasLayer
## Compact trim and crew panel: mainsheet, traveler, backstay, the active jib sheet, jib car and
## reef as bars, and the jib crew mode. Read-only on the boat. The control positions come from
## get_controls() and the wind angle and crew mode from get_state(); update_from_state takes both
## merged into one dictionary.

const BAR_SIZE := Vector2(140.0, 14.0)
const BAR_NAMES: Array[String] = ["mainsheet", "traveler", "backstay", "jib_sheet", "jib_car", "reef"]
const BAR_LABELS := {
	"mainsheet": "main",
	"traveler": "traveler",
	"backstay": "backstay",
	"jib_sheet": "jib sheet",
	"jib_car": "jib car",
	"reef": "reef",
}

@export var boat_path: NodePath

var bars := {}
var mode_label: Label

var _boat: Node


## A horizontal bar. A signed bar has its zero at the centre and fills towards the sign of the
## value; an unsigned one fills from the left. `value` is clamped to the bar's range.
class ControlBar extends Control:
	const FILL_COLOR := Color(0.95, 0.75, 0.2)
	const BACK_COLOR := Color(0, 0, 0, 0.45)

	var signed_range := false
	var value := 0.0

	func set_value(v: float) -> void:
		value = clampf(v, -1.0 if signed_range else 0.0, 1.0)
		queue_redraw()

	func _draw() -> void:
		draw_rect(Rect2(Vector2.ZERO, size), BACK_COLOR)
		if signed_range:
			var half := size.x * 0.5
			draw_rect(Rect2(half + minf(value, 0.0) * half, 0.0, absf(value) * half, size.y), FILL_COLOR)
			draw_line(Vector2(half, 0.0), Vector2(half, size.y), Color.WHITE, 1.0)
		else:
			draw_rect(Rect2(0.0, 0.0, value * size.x, size.y), FILL_COLOR)
		draw_rect(Rect2(Vector2.ZERO, size), Color(1, 1, 1, 0.5), false, 1.0)


## The jib sheet that is working: the leeward one, port when the wind comes over the starboard bow.
static func active_jib_sheet(state: Dictionary) -> float:
	var port := float(state.get("jib_sheet_port", 0.0))
	var starboard := float(state.get("jib_sheet_starboard", 0.0))
	return port if float(state.get("awa_deg", 0.0)) >= 0.0 else starboard


static func mode_text(state: Dictionary) -> String:
	var text := "jib crew " + ("auto" if state.get("crew_auto_jib", true) else "manual")
	if state.get("jib_crew_trimming", false):
		text += ", trimming"
	return text


func _ready() -> void:
	_boat = get_node_or_null(boat_path)
	var root := MarginContainer.new()
	root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	root.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_RIGHT)
	root.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	root.grow_vertical = Control.GROW_DIRECTION_BEGIN
	root.add_theme_constant_override("margin_right", 8)
	root.add_theme_constant_override("margin_bottom", 8)
	add_child(root)

	var grid := GridContainer.new()
	grid.columns = 2
	grid.mouse_filter = Control.MOUSE_FILTER_IGNORE
	root.add_child(grid)
	for bar_name in BAR_NAMES:
		var label := Label.new()
		label.text = BAR_LABELS[bar_name]
		label.add_theme_font_size_override("font_size", 14)
		label.add_theme_color_override("font_outline_color", Color.BLACK)
		label.add_theme_constant_override("outline_size", 4)
		label.mouse_filter = Control.MOUSE_FILTER_IGNORE
		grid.add_child(label)
		var bar := ControlBar.new()
		bar.signed_range = bar_name == "traveler"
		bar.custom_minimum_size = BAR_SIZE
		bar.size_flags_vertical = Control.SIZE_SHRINK_CENTER
		bar.mouse_filter = Control.MOUSE_FILTER_IGNORE
		grid.add_child(bar)
		bars[bar_name] = bar
	mode_label = Label.new()
	mode_label.add_theme_font_size_override("font_size", 14)
	mode_label.add_theme_color_override("font_outline_color", Color.BLACK)
	mode_label.add_theme_constant_override("outline_size", 4)
	mode_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	grid.add_child(Control.new())
	grid.add_child(mode_label)


func _process(_delta: float) -> void:
	if _boat == null or not visible:
		return
	update_from_state(_boat.get_state().merged(_boat.get_controls()))


func update_from_state(state: Dictionary) -> void:
	if not state.get("active", false):
		mode_label.text = "no boat"
		return
	bars["mainsheet"].set_value(float(state.get("mainsheet", 0.0)))
	bars["traveler"].set_value(float(state.get("traveler", 0.0)))
	bars["backstay"].set_value(float(state.get("backstay", 0.0)))
	bars["jib_sheet"].set_value(active_jib_sheet(state))
	bars["jib_car"].set_value(float(state.get("jib_car", 0.0)))
	bars["reef"].set_value(float(state.get("reef", 0.0)))
	mode_label.text = mode_text(state)
