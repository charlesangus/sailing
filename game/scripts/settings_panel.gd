class_name SettingsPanel
extends CanvasLayer
## Section-based settings panel opened by the settings action of the BoatInput. Sections are
## collapsible and later features add their own with register_section(). The sim keeps running
## while the panel is open so a changed setting shows its effect on the boat at once; the input
## node is also what closes the panel again, so it must keep polling.

const MAX_WIND_KN := 30.0
const MAX_GUST_KN := 6.0
const MAX_SHIFT_DEG := 20.0
const MAX_FETCH_KM := 200.0
const MAX_SWELL_HS_M := 4.0
const MIN_SWELL_TP_S := 4.0
const MAX_SWELL_TP_S := 20.0
## s, how long a sea slider must hold still before the sea is rebuilt, which restarts the boat.
const SEA_DEBOUNCE_S := 0.4
const PRESETS_PATH := "res://data/wind/presets.json"

@export var boat_path: NodePath
@export var input_path: NodePath
@export var ocean_path: NodePath

var panel: PanelContainer
var sections: VBoxContainer
var tws_slider: HSlider
var direction_slider: HSlider
var gust_slider: HSlider
var shift_slider: HSlider
var preset_picker: OptionButton
## On: the crew releases and trims the jib sheets through tacks and gybes (SailBoat.crew_auto_jib).
var crew_auto_jib_toggle: CheckButton
## On: the sea includes a wind sea grown by the true wind over the fetch.
var wind_sea_toggle: CheckButton
var fetch_slider: HSlider
var swell_hs_slider: HSlider
var swell_tp_slider: HSlider
var swell_direction_slider: HSlider
## Dictionaries with name, tws_kn, direction_deg, gust_sigma_kn, shift_sigma_deg, puff_scale_m,
## wind_sea, fetch_km, swell_hs_m, swell_tp_s, swell_direction_deg.
var presets: Array = []

var _boat: Node
var _input: Node
var _ocean: Node
var _sea_hold_s := -1.0
var _fetch_label: Label
var _swell_hs_label: Label
var _swell_tp_label: Label
var _swell_direction_label: Label
var _tws_label: Label
var _direction_label: Label
var _gust_label: Label
var _shift_label: Label
var _section_bodies: Dictionary = {}


func _ready() -> void:
	layer = 10
	_boat = get_node_or_null(boat_path)
	_input = get_node_or_null(input_path)
	_ocean = get_node_or_null(ocean_path)
	if _input != null:
		_input.settings_toggled.connect(toggle)

	# A container does the centring: anchor presets applied in _ready see a zero-sized panel and
	# park it off the right edge.
	var centre := CenterContainer.new()
	centre.set_anchors_preset(Control.PRESET_FULL_RECT)
	centre.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(centre)
	panel = PanelContainer.new()
	panel.custom_minimum_size = Vector2(360.0, 0.0)
	centre.add_child(panel)
	var margin := MarginContainer.new()
	for side in ["left", "right", "top", "bottom"]:
		margin.add_theme_constant_override("margin_" + side, 10)
	panel.add_child(margin)
	var column := VBoxContainer.new()
	margin.add_child(column)
	var title := Label.new()
	title.text = "Settings"
	column.add_child(title)
	sections = VBoxContainer.new()
	column.add_child(sections)

	register_section("Wind", _build_wind_section())
	register_section("Sea", _build_sea_section())
	register_section("Crew", _build_crew_section())
	panel.visible = false


func _process(delta: float) -> void:
	if _sea_hold_s < 0.0:
		return
	_sea_hold_s -= delta
	if _sea_hold_s <= 0.0:
		flush_sea()


func is_open() -> bool:
	return panel.visible


func toggle() -> void:
	set_open(not panel.visible)


func set_open(open: bool) -> void:
	if open == panel.visible:
		return
	panel.visible = open
	if _input != null:
		_input.controls_enabled = not open
	if open:
		_sync_from_boat()
		_relink_focus()
		var first := _focusables()
		if not first.is_empty():
			first[0].grab_focus()
	else:
		var focused := get_viewport().gui_get_focus_owner()
		if focused != null and panel.is_ancestor_of(focused):
			focused.release_focus()


## Adds a collapsible section holding control and returns its header button. Registering a title
## twice replaces the earlier section.
func register_section(title: String, control: Control) -> Button:
	if _section_bodies.has(title):
		var old: Node = _section_bodies[title].get_parent()
		sections.remove_child(old)
		old.queue_free()
	var section := VBoxContainer.new()
	section.name = title
	var header := Button.new()
	header.text = "v " + title
	header.toggle_mode = true
	header.button_pressed = true
	header.alignment = HORIZONTAL_ALIGNMENT_LEFT
	header.toggled.connect(func(open: bool) -> void:
		control.visible = open
		header.text = ("v " if open else "> ") + title
		_relink_focus())
	section.add_child(header)
	section.add_child(control)
	sections.add_child(section)
	_section_bodies[title] = control
	_relink_focus()
	return header


func section_titles() -> Array[String]:
	var titles: Array[String] = []
	for title in _section_bodies:
		titles.append(title)
	return titles


func _build_wind_section() -> Control:
	var body := VBoxContainer.new()
	presets = load_presets()
	preset_picker = OptionButton.new()
	preset_picker.focus_mode = Control.FOCUS_ALL
	preset_picker.add_item("Custom")
	for preset in presets:
		preset_picker.add_item(preset["name"])
	preset_picker.item_selected.connect(_on_preset_selected)
	body.add_child(preset_picker)
	_tws_label = Label.new()
	body.add_child(_tws_label)
	tws_slider = _slider(0.0, MAX_WIND_KN, 0.5)
	tws_slider.value_changed.connect(_on_tws_changed)
	body.add_child(tws_slider)
	_direction_label = Label.new()
	body.add_child(_direction_label)
	direction_slider = _slider(0.0, 359.0, 1.0)
	direction_slider.value_changed.connect(_on_direction_changed)
	body.add_child(direction_slider)
	_gust_label = Label.new()
	body.add_child(_gust_label)
	gust_slider = _slider(0.0, MAX_GUST_KN, 0.1)
	gust_slider.value_changed.connect(_on_gust_changed)
	body.add_child(gust_slider)
	_shift_label = Label.new()
	body.add_child(_shift_label)
	shift_slider = _slider(0.0, MAX_SHIFT_DEG, 0.5)
	shift_slider.value_changed.connect(_on_shift_changed)
	body.add_child(shift_slider)
	_sync_from_boat()
	return body


func _build_sea_section() -> Control:
	var body := VBoxContainer.new()
	wind_sea_toggle = CheckButton.new()
	wind_sea_toggle.text = "Wind sea from the wind"
	wind_sea_toggle.focus_mode = Control.FOCUS_ALL
	wind_sea_toggle.toggled.connect(_on_wind_sea_toggled)
	body.add_child(wind_sea_toggle)
	_fetch_label = Label.new()
	body.add_child(_fetch_label)
	fetch_slider = _slider(1.0, MAX_FETCH_KM, 1.0)
	fetch_slider.value_changed.connect(_on_fetch_changed)
	body.add_child(fetch_slider)
	_swell_hs_label = Label.new()
	body.add_child(_swell_hs_label)
	swell_hs_slider = _slider(0.0, MAX_SWELL_HS_M, 0.1)
	swell_hs_slider.value_changed.connect(_on_swell_hs_changed)
	body.add_child(swell_hs_slider)
	_swell_tp_label = Label.new()
	body.add_child(_swell_tp_label)
	swell_tp_slider = _slider(MIN_SWELL_TP_S, MAX_SWELL_TP_S, 0.5)
	swell_tp_slider.value_changed.connect(_on_swell_tp_changed)
	body.add_child(swell_tp_slider)
	_swell_direction_label = Label.new()
	body.add_child(_swell_direction_label)
	swell_direction_slider = _slider(0.0, 359.0, 1.0)
	swell_direction_slider.value_changed.connect(_on_swell_direction_changed)
	body.add_child(swell_direction_slider)
	_sync_from_boat()
	return body


## Gives the boat the sea the sliders describe now instead of waiting out the debounce.
func flush_sea() -> void:
	_sea_hold_s = -1.0
	if _ocean != null:
		_ocean.apply_sea_settings()


func _sea_changed() -> void:
	preset_picker.select(0)
	_sea_hold_s = SEA_DEBOUNCE_S
	_update_labels()


func _on_wind_sea_toggled(on: bool) -> void:
	if _ocean != null:
		_ocean.wind_sea_enabled = on
	_sea_changed()


func _on_fetch_changed(value: float) -> void:
	if _ocean != null:
		_ocean.fetch_km = value
	_sea_changed()


func _on_swell_hs_changed(value: float) -> void:
	if _ocean != null:
		_ocean.swell_hs_m = value
	_sea_changed()


func _on_swell_tp_changed(value: float) -> void:
	if _ocean != null:
		_ocean.swell_tp_s = value
	_sea_changed()


func _on_swell_direction_changed(value: float) -> void:
	if _ocean != null:
		_ocean.swell_direction_deg = value
	_sea_changed()


func _build_crew_section() -> Control:
	var body := VBoxContainer.new()
	crew_auto_jib_toggle = CheckButton.new()
	crew_auto_jib_toggle.text = "Crew tacks the jib"
	crew_auto_jib_toggle.focus_mode = Control.FOCUS_ALL
	crew_auto_jib_toggle.toggled.connect(_on_crew_auto_jib_toggled)
	body.add_child(crew_auto_jib_toggle)
	_sync_from_boat()
	return body


func _on_crew_auto_jib_toggled(on: bool) -> void:
	if _boat != null:
		_boat.crew_auto_jib = on


static func load_presets(path: String = PRESETS_PATH) -> Array:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		push_error("SettingsPanel: cannot read " + path)
		return []
	var parsed: Variant = JSON.parse_string(file.get_as_text())
	if typeof(parsed) != TYPE_DICTIONARY or not parsed.has("presets"):
		push_error("SettingsPanel: no presets in " + path)
		return []
	return parsed["presets"]


## Applies preset index of `presets` to the boat and the sliders at once.
func apply_preset(index: int) -> void:
	if index < 0 or index >= presets.size():
		return
	var preset: Dictionary = presets[index]
	if _boat != null:
		_boat.wind_speed_kn = preset["tws_kn"]
		_boat.wind_direction_deg = preset["direction_deg"]
		_boat.gust_strength_kn = preset["gust_sigma_kn"]
		_boat.shift_deg = preset["shift_sigma_deg"]
		if preset.has("puff_scale_m"):
			_boat.puff_scale_m = preset["puff_scale_m"]
	if _ocean != null:
		_ocean.wind_sea_enabled = preset.get("wind_sea", false)
		_ocean.fetch_km = preset.get("fetch_km", _ocean.fetch_km)
		_ocean.swell_hs_m = preset.get("swell_hs_m", 0.0)
		_ocean.swell_tp_s = preset.get("swell_tp_s", _ocean.swell_tp_s)
		_ocean.swell_direction_deg = preset.get("swell_direction_deg", _ocean.swell_direction_deg)
		flush_sea()
	preset_picker.select(index + 1)
	_sync_from_boat()


func _slider(lo: float, hi: float, step: float) -> HSlider:
	var slider := HSlider.new()
	slider.min_value = lo
	slider.max_value = hi
	slider.step = step
	slider.custom_minimum_size = Vector2(0.0, 24.0)
	slider.focus_mode = Control.FOCUS_ALL
	slider.scrollable = true
	return slider


func _sync_from_boat() -> void:
	if _boat == null:
		return
	if _ocean != null and wind_sea_toggle != null:
		wind_sea_toggle.set_pressed_no_signal(_ocean.wind_sea_enabled)
		fetch_slider.set_value_no_signal(_ocean.fetch_km)
		swell_hs_slider.set_value_no_signal(_ocean.swell_hs_m)
		swell_tp_slider.set_value_no_signal(_ocean.swell_tp_s)
		swell_direction_slider.set_value_no_signal(_ocean.swell_direction_deg)
	tws_slider.set_value_no_signal(_boat.wind_speed_kn)
	direction_slider.set_value_no_signal(_boat.wind_direction_deg)
	gust_slider.set_value_no_signal(_boat.gust_strength_kn)
	shift_slider.set_value_no_signal(_boat.shift_deg)
	if crew_auto_jib_toggle != null:
		crew_auto_jib_toggle.set_pressed_no_signal(_boat.crew_auto_jib)
	_update_labels()


func _update_labels() -> void:
	if _fetch_label != null:
		_fetch_label.text = "Fetch: %d km" % int(fetch_slider.value)
		_swell_hs_label.text = "Swell height: %.1f m" % swell_hs_slider.value
		_swell_tp_label.text = "Swell period: %.1f s" % swell_tp_slider.value
		_swell_direction_label.text = "Swell from: %d deg" % int(swell_direction_slider.value)
	_tws_label.text = "True wind speed: %.1f kn" % tws_slider.value
	_direction_label.text = "Wind from: %d deg" % int(direction_slider.value)
	_gust_label.text = "Gust strength: %.1f kn" % gust_slider.value
	_shift_label.text = "Wind shift: %.1f deg" % shift_slider.value


func _on_preset_selected(item: int) -> void:
	apply_preset(item - 1)


func _on_gust_changed(value: float) -> void:
	preset_picker.select(0)
	if _boat != null:
		_boat.gust_strength_kn = value
	_update_labels()


func _on_shift_changed(value: float) -> void:
	preset_picker.select(0)
	if _boat != null:
		_boat.shift_deg = value
	_update_labels()


func _on_tws_changed(value: float) -> void:
	preset_picker.select(0)
	if _boat != null:
		_boat.wind_speed_kn = value
	_update_labels()


func _on_direction_changed(value: float) -> void:
	preset_picker.select(0)
	if _boat != null:
		_boat.wind_direction_deg = value
	_update_labels()


# Controls a pad can land on, top to bottom: section headers and the focusable controls of the
# bodies that are open.
func _focusables() -> Array[Control]:
	var found: Array[Control] = []
	for section in sections.get_children():
		for child in section.get_children():
			_collect(child, found)
	return found


func _collect(node: Node, found: Array[Control]) -> void:
	if node is Control:
		if not node.visible:
			return
		if node.focus_mode == Control.FOCUS_ALL:
			found.append(node)
	for child in node.get_children():
		_collect(child, found)


# Vertical neighbours form a closed ring, so a stick or d-pad never leaves the panel. Left and
# right stay free because a slider uses them to change its value.
func _relink_focus() -> void:
	var list := _focusables()
	for i in list.size():
		var above := list[(i - 1 + list.size()) % list.size()]
		var below := list[(i + 1) % list.size()]
		list[i].focus_neighbor_top = list[i].get_path_to(above)
		list[i].focus_neighbor_bottom = list[i].get_path_to(below)
