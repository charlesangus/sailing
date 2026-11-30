class_name RunningRigging
extends Node3D
## Mainsheet, traveler and both jib sheets of a BoatVisual parent, in the hull frame under its
## HullFrame. Fixed points come from sails.json, sheet lengths from the controls through the same
## linear map the simulation's sheet controller uses (sheets.json max_angle, the longest and
## shortest reach of the sheet point from the lead). The jib sheet meets the cloth's actual clew; the
## mainsheet starts at the boom strop. Slack is length minus distance and sets a parabolic sag. A sheet
## is straight when its sail is not luffing and the slack is below LOADED_SLACK_M; the sim exposes
## no sheet load. Visual only. Meshes are rebuilt only when an input moves.

const SHEET_SEGMENTS := 10
const TUBE_SIDES := 4
const SHEET_RADIUS := 0.008
const TRACK_RADIUS := 0.012
const CAR_RADIUS := 0.035
const CAR_LENGTH := 0.12
const LOADED_SLACK_M := 0.04
const MAX_SAG_M := 1.0
const LAZY_MIN_SLACK_M := 0.3
const REBUILD_EPSILON := 0.005
const SIDE_DEADBAND_M := 0.05
const NEAREST_SAMPLES := 360
const SHEET_COLOUR := Color(0.9, 0.88, 0.8)
const HARDWARE_COLOUR := Color(0.45, 0.47, 0.5)

var main_sag_m := 0.0
var jib_sag_m := 0.0
var lazy_sag_m := 0.0
var main_loaded := false
var jib_loaded := false
## Port is +1, the side the clew is on.
var jib_side := 1.0
var main_side := 1.0
var rebuild_count := 0
var last_error := ""

var _visual: BoatVisual
var _boat: Node3D
var _built := false
var _drawn := PackedFloat32Array()
var _shift := Vector3.ZERO
var _main_sheet_point := Vector3.ZERO
var _traveler_centre := Vector3.ZERO
var _traveler_span := 0.0
var _jib_track_fwd := Vector3.ZERO
var _jib_track_aft := Vector3.ZERO
var _main_range := Vector2.ZERO
var _jib_range := Vector2.ZERO
var _sheet_node: MeshInstance3D
var _hardware_node: MeshInstance3D


func _ready() -> void:
	_visual = get_parent() as BoatVisual
	if _visual != null:
		_boat = _visual.get_parent() as Node3D


func _process(_delta: float) -> void:
	update_from_state()


func is_built() -> bool:
	return _built


## Builds on first use, once the parent has its hull frame, and redraws when a sheet, the car or a
## clew has moved.
func update_from_state() -> void:
	if _boat == null or not _visual.is_built():
		return
	var state: Dictionary = _boat.get_state()
	if not state.get("active", false):
		return
	if not _built and not _build():
		return

	var boom_strop: Vector3 = _visual.boom.position \
			+ _visual.boom.basis * (_main_sheet_point - _visual.boom.position)
	main_side = _side_of(boom_strop.y, main_side)
	var jib_clew := _jib_clew()
	jib_side = _side_of(jib_clew.y, jib_side)

	var mainsheet := clampf(float(_boat.mainsheet), 0.0, 1.0)
	var traveler := clampf(float(_boat.traveler), -1.0, 1.0)
	var jib_car := clampf(float(_boat.jib_car), 0.0, 1.0)
	var active_sheet := float(_boat.jib_sheet_port if jib_side > 0.0 else _boat.jib_sheet_starboard)
	var lazy_sheet := float(_boat.jib_sheet_starboard if jib_side > 0.0 else _boat.jib_sheet_port)
	var inputs := PackedFloat32Array([boom_strop.x, boom_strop.y, boom_strop.z,
			jib_clew.x, jib_clew.y, jib_clew.z, mainsheet, traveler, jib_car, active_sheet,
			lazy_sheet, main_side, jib_side, float(bool(state.get("main_luffing", false))),
			float(bool(state.get("jib_luffing", false)))])
	if _drawn.size() == inputs.size() and _max_difference(_drawn, inputs) < REBUILD_EPSILON:
		return
	_drawn = inputs
	rebuild_count += 1

	var car := _traveler_centre + Vector3(0.0, main_side * 0.5 * traveler * _traveler_span, 0.0)
	var main_length := _length(_main_range, mainsheet)
	main_sag_m = _sag(boom_strop.distance_to(car), main_length)
	main_loaded = not bool(state.get("main_luffing", false)) and _slack(
			boom_strop.distance_to(car), main_length) < LOADED_SLACK_M
	if main_loaded:
		main_sag_m = 0.0

	var lead := _jib_lead(jib_side, jib_car)
	var jib_distance := jib_clew.distance_to(lead)
	var jib_length := _length(_jib_range, active_sheet)
	jib_sag_m = _sag(jib_distance, jib_length)
	jib_loaded = not bool(state.get("jib_luffing", false)) and _slack(
			jib_distance, jib_length) < LOADED_SLACK_M
	if jib_loaded:
		jib_sag_m = 0.0

	var lazy_lead := _jib_lead(-jib_side, jib_car)
	var lazy_distance := jib_clew.distance_to(lazy_lead)
	var lazy_length := maxf(_length(_jib_range, lazy_sheet), lazy_distance + LAZY_MIN_SLACK_M)
	lazy_sag_m = _sag(lazy_distance, lazy_length)

	_sheet_node.mesh = _tube_mesh([
		_hanging(boom_strop, car, main_sag_m, -main_side),
		_hanging(jib_clew, lead, jib_sag_m, -jib_side),
		_hanging(jib_clew, lazy_lead, lazy_sag_m, jib_side)], SHEET_RADIUS)

	var half := 0.5 * _traveler_span
	var track := [PackedVector3Array([_traveler_centre + Vector3(0.0, -half, 0.0),
			_traveler_centre + Vector3(0.0, half, 0.0)])]
	for side in [-1.0, 1.0]:
		track.append(PackedVector3Array([_jib_lead(side, 0.0), _jib_lead(side, 1.0)]))
	var car_ends := PackedVector3Array([car - Vector3(0.0, 0.5 * CAR_LENGTH, 0.0),
			car + Vector3(0.0, 0.5 * CAR_LENGTH, 0.0)])
	var jib_car_ends := PackedVector3Array([lead - Vector3(0.5 * CAR_LENGTH, 0.0, 0.0),
			lead + Vector3(0.5 * CAR_LENGTH, 0.0, 0.0)])
	var hardware := _tube_mesh(track, TRACK_RADIUS)
	_add_surface(hardware, _tube_arrays([car_ends, jib_car_ends], CAR_RADIUS))
	_hardware_node.mesh = hardware


func _build() -> bool:
	var boat_dir: String = _boat.boat_dir
	var sails := _read_json(boat_dir.path_join("sails.json"))
	var sheets := _read_json(boat_dir.path_join("sheets.json"))
	var hydro := _read_json(boat_dir.path_join("hull_hydro.json"))
	if sails.is_empty() or sheets.is_empty() or hydro.is_empty():
		return false
	_shift = Vector3(float(hydro["transform"]["stem_x_in_body"]), 0.0,
			float(hydro["transform"]["flotation_z_in_body"]))
	var main: Dictionary = sails["main"]
	var jib: Dictionary = sails["jib"]
	_main_sheet_point = _vec3(main["sheet_point_on_boom"]["value"]) + _shift
	_traveler_centre = _vec3(main["traveler_centre"]["value"]) + _shift
	_traveler_span = float(main["traveler_span"]["value"])
	_jib_track_fwd = _vec3(jib["track_fwd_end"]["value"]) + _shift
	_jib_track_aft = _vec3(jib["track_aft_end"]["value"]) + _shift

	var main_max := deg_to_rad(float(sheets["main"]["max_angle"]["value"]))
	var jib_max := deg_to_rad(float(sheets["jib"]["max_angle"]["value"]))
	_main_range = _reach(_visual._main_geometry, _main_sheet_point, _traveler_centre, main_max)
	_jib_range = _reach(_visual._jib_geometry, _visual._jib_geometry["clew"],
			_jib_lead(1.0, 0.5), jib_max)

	_sheet_node = MeshInstance3D.new()
	_sheet_node.name = "Sheets"
	_sheet_node.material_override = _material(SHEET_COLOUR)
	_hardware_node = MeshInstance3D.new()
	_hardware_node.name = "Hardware"
	_hardware_node.material_override = _material(HARDWARE_COLOUR)
	_visual.hull_frame.add_child(_sheet_node)
	_visual.hull_frame.add_child(_hardware_node)
	_built = true
	return true


# (shortest, longest) sheet length: the sheet point's least distance to the lead over every swing
# about the luff, and its distance with the sail at max_angle off the centreline.
func _reach(geometry: Dictionary, point: Vector3, lead: Vector3, max_angle: float) -> Vector2:
	var tack: Vector3 = geometry["tack"]
	var axis: Vector3 = (geometry["head"] - tack).normalized()
	var shortest := INF
	for i in NEAREST_SAMPLES:
		var swing := TAU * i / NEAREST_SAMPLES
		shortest = minf(shortest, (tack + Basis(axis, swing) * (point - tack)).distance_to(lead))
	var stop: float = _visual._swing_for_chord_angle(geometry, max_angle)
	var longest := (tack + Basis(axis, stop) * (point - tack)).distance_to(lead)
	return Vector2(shortest, longest)


func _length(sheet_range: Vector2, control: float) -> float:
	return sheet_range.y - clampf(control, 0.0, 1.0) * (sheet_range.y - sheet_range.x)


func _slack(distance: float, length: float) -> float:
	return maxf(length - distance, 0.0)


# Parabola of arc length `length` over a chord of `distance`: length - distance = 8 sag^2 / (3 distance).
func _sag(distance: float, length: float) -> float:
	return minf(sqrt(3.0 * distance * _slack(distance, length) / 8.0), MAX_SAG_M)


func _jib_lead(side: float, car: float) -> Vector3:
	var lead := _jib_track_fwd.lerp(_jib_track_aft, car)
	lead.y = side * absf(lead.y)
	return lead


func _jib_clew() -> Vector3:
	var global := _visual.jib_sail.get_clew_global()
	if global != Vector3.ZERO:
		return _visual.hull_frame.to_local(global)
	var pose: Dictionary = _boat.get_sail_pose("jib")
	if pose.is_empty():
		return _visual._jib_geometry["clew"]
	return _visual.hull_frame.to_local(_boat.to_global(pose["clew_local"]))


func _side_of(y: float, previous: float) -> float:
	if absf(y) < SIDE_DEADBAND_M:
		return previous
	return 1.0 if y > 0.0 else -1.0


func _max_difference(a: PackedFloat32Array, b: PackedFloat32Array) -> float:
	var worst := 0.0
	for i in a.size():
		worst = maxf(worst, absf(a[i] - b[i]))
	return worst


# Points from `from` to `to` drooping by `sag` at mid length. Gravity's share across the chord sets
# the direction; a near-vertical chord bows towards `bow_side` of the boat instead.
func _hanging(from: Vector3, to: Vector3, sag: float, bow_side: float) -> PackedVector3Array:
	var along := to - from
	var chord := along.normalized()
	var down := Vector3(0.0, 0.0, -1.0)
	var droop := down - chord * chord.dot(down)
	var sideways := Vector3(0.0, bow_side, 0.0)
	sideways -= chord * chord.dot(sideways)
	var direction := (droop + 0.35 * sideways).normalized()
	var points := PackedVector3Array()
	for i in SHEET_SEGMENTS + 1:
		var s := float(i) / SHEET_SEGMENTS
		points.append(from + along * s + direction * sag * 4.0 * s * (1.0 - s))
	return points


func _tube_mesh(polylines: Array, radius: float) -> ArrayMesh:
	var mesh := ArrayMesh.new()
	_add_surface(mesh, _tube_arrays(polylines, radius))
	return mesh


func _add_surface(mesh: ArrayMesh, arrays: Array) -> void:
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)


func _tube_arrays(polylines: Array, radius: float) -> Array:
	var vertices := PackedVector3Array()
	var normals := PackedVector3Array()
	var indices := PackedInt32Array()
	for polyline in polylines:
		var points: PackedVector3Array = polyline
		var ring_start := vertices.size()
		for i in points.size():
			var a: Vector3 = points[maxi(i - 1, 0)]
			var b: Vector3 = points[mini(i + 1, points.size() - 1)]
			var direction := (b - a).normalized()
			var reference := Vector3.UP if absf(direction.dot(Vector3.UP)) < 0.99 else Vector3.RIGHT
			var u := direction.cross(reference).normalized()
			var v := direction.cross(u)
			for k in TUBE_SIDES:
				var angle := TAU * k / TUBE_SIDES
				var normal := u * cos(angle) + v * sin(angle)
				vertices.append(points[i] + normal * radius)
				normals.append(normal)
		for i in points.size() - 1:
			for k in TUBE_SIDES:
				var k2 := (k + 1) % TUBE_SIDES
				var p00 := ring_start + i * TUBE_SIDES + k
				var p01 := ring_start + i * TUBE_SIDES + k2
				var p10 := ring_start + (i + 1) * TUBE_SIDES + k
				var p11 := ring_start + (i + 1) * TUBE_SIDES + k2
				indices.append_array(PackedInt32Array([p00, p10, p01, p01, p10, p11]))
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = vertices
	arrays[Mesh.ARRAY_NORMAL] = normals
	arrays[Mesh.ARRAY_INDEX] = indices
	return arrays


func _material(colour: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = colour
	material.roughness = 0.7
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	return material


func _vec3(values: Array) -> Vector3:
	return Vector3(float(values[0]), float(values[1]), float(values[2]))


func _read_json(path: String) -> Dictionary:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		last_error = "cannot open " + path
		push_error("RunningRigging: " + last_error)
		return {}
	var parsed = JSON.parse_string(file.get_as_text())
	if typeof(parsed) != TYPE_DICTIONARY:
		last_error = "cannot parse " + path
		push_error("RunningRigging: " + last_error)
		return {}
	return parsed
