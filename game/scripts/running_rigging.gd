class_name RunningRigging
extends Node3D
## Mainsheet, traveler and both jib sheets of a BoatVisual parent, in the hull frame under its
## HullFrame. The sheet points, leads, lengths and slack are the sim's sheet controller's, read
## through SailBoat.get_sheet_state; the track ends come from sails.json. The jib sheets meet the
## cloth's actual clew. Slack sets a parabolic sag. A sheet is straight when its sail is not luffing
## and the slack is below LOADED_SLACK_M; the sim exposes no sheet load. Visual only. Meshes are
## rebuilt only when an input moves.

const RigMesh := preload("res://scripts/rig_mesh.gd")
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
const ROUGHNESS := 0.7
const SHEET_COLOUR := Color(0.9, 0.88, 0.8)
const HARDWARE_COLOUR := Color(0.45, 0.47, 0.5)

var main_sag_m := 0.0
var jib_sag_m := 0.0
var lazy_sag_m := 0.0
var main_loaded := false
var jib_loaded := false
## Port is +1: the side of the jib sheet in use, and the side the boom strop is on.
var jib_side := 1.0
var main_side := 1.0
var rebuild_count := 0
var last_error := ""

var _visual: BoatVisual
var _boat: Node3D
var _built := false
var _drawn := PackedFloat32Array()
var _traveler_centre := Vector3.ZERO
var _traveler_span := 0.0
var _jib_track_fwd := Vector3.ZERO
var _jib_track_aft := Vector3.ZERO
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


## Builds on first use, once the parent has its hull frame, and redraws when a sheet, a lead or a
## clew has moved.
func update_from_state() -> void:
	if _boat == null or not _visual.is_built():
		return
	var state: Dictionary = _boat.get_state()
	if not state.get("active", false):
		return
	var main: Dictionary = _boat.get_sheet_state("main")
	var jib: Dictionary = _boat.get_sheet_state("jib")
	if main.is_empty() or jib.is_empty():
		return
	if not _built and not _build():
		return

	var boom_strop: Vector3 = main["sheet_point"]
	var car: Vector3 = main["lead"]
	var lead: Vector3 = jib["lead"]
	var lazy_lead: Vector3 = jib["lazy_lead"]
	var jib_clew := _jib_clew()
	main_side = _side_of(boom_strop.y, main_side)
	jib_side = 1.0 if lead.y >= 0.0 else -1.0
	var main_slack := float(main["slack"])
	var jib_slack := float(jib["slack"])
	var lazy_length := float(jib["lazy_sheet_length"])
	var inputs := PackedFloat32Array([boom_strop.x, boom_strop.y, boom_strop.z, car.y,
			jib_clew.x, jib_clew.y, jib_clew.z, lead.x, lead.y, lazy_lead.y, main_slack, jib_slack,
			lazy_length, main_side, float(bool(main["luffing"])), float(bool(jib["luffing"]))])
	if _drawn.size() == inputs.size() and _max_difference(_drawn, inputs) < REBUILD_EPSILON:
		return
	_drawn = inputs
	rebuild_count += 1

	main_loaded = not bool(main["luffing"]) and main_slack < LOADED_SLACK_M
	main_sag_m = 0.0 if main_loaded else _sag(boom_strop.distance_to(car), main_slack)

	var jib_distance := jib_clew.distance_to(lead)
	jib_loaded = not bool(jib["luffing"]) and jib_slack < LOADED_SLACK_M
	jib_sag_m = 0.0 if jib_loaded else _sag(jib_distance, jib_slack)

	var lazy_distance := jib_clew.distance_to(lazy_lead)
	lazy_sag_m = _sag(lazy_distance, maxf(lazy_length - lazy_distance, LAZY_MIN_SLACK_M))

	_sheet_node.mesh = RigMesh.tube_mesh([
		_hanging(boom_strop, car, main_sag_m, -main_side),
		_hanging(jib_clew, lead, jib_sag_m, -jib_side),
		_hanging(jib_clew, lazy_lead, lazy_sag_m, jib_side)], SHEET_RADIUS, TUBE_SIDES)

	var half := 0.5 * _traveler_span
	var track := [PackedVector3Array([_traveler_centre + Vector3(0.0, -half, 0.0),
			_traveler_centre + Vector3(0.0, half, 0.0)])]
	for side in [-1.0, 1.0]:
		track.append(PackedVector3Array([_jib_lead(side, 0.0), _jib_lead(side, 1.0)]))
	var car_ends := PackedVector3Array([car - Vector3(0.0, 0.5 * CAR_LENGTH, 0.0),
			car + Vector3(0.0, 0.5 * CAR_LENGTH, 0.0)])
	var jib_car_ends := PackedVector3Array([lead - Vector3(0.5 * CAR_LENGTH, 0.0, 0.0),
			lead + Vector3(0.5 * CAR_LENGTH, 0.0, 0.0)])
	var hardware := RigMesh.tube_mesh(track, TRACK_RADIUS, TUBE_SIDES)
	hardware.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,
			RigMesh.tube_arrays([car_ends, jib_car_ends], CAR_RADIUS, TUBE_SIDES))
	_hardware_node.mesh = hardware


func _build() -> bool:
	var boat_dir: String = _boat.boat_dir
	var sails := _read_json(boat_dir.path_join("sails.json"))
	var hydro := _read_json(boat_dir.path_join("hull_hydro.json"))
	if sails.is_empty() or hydro.is_empty():
		return false
	var shift := Vector3(float(hydro["transform"]["stem_x_in_body"]), 0.0,
			float(hydro["transform"]["flotation_z_in_body"]))
	var main: Dictionary = sails["main"]
	var jib: Dictionary = sails["jib"]
	_traveler_centre = RigMesh.vec3(main["traveler_centre"]["value"]) + shift
	_traveler_span = float(main["traveler_span"]["value"])
	_jib_track_fwd = RigMesh.vec3(jib["track_fwd_end"]["value"]) + shift
	_jib_track_aft = RigMesh.vec3(jib["track_aft_end"]["value"]) + shift

	_sheet_node = MeshInstance3D.new()
	_sheet_node.name = "Sheets"
	_sheet_node.material_override = RigMesh.material(SHEET_COLOUR, ROUGHNESS)
	_hardware_node = MeshInstance3D.new()
	_hardware_node.name = "Hardware"
	_hardware_node.material_override = RigMesh.material(HARDWARE_COLOUR, ROUGHNESS)
	_visual.hull_frame.add_child(_sheet_node)
	_visual.hull_frame.add_child(_hardware_node)
	_built = true
	return true


# The sag of a parabola over a chord of `distance` whose arc is `slack` longer:
# slack = 8 sag^2 / (3 distance).
func _sag(distance: float, slack: float) -> float:
	return minf(sqrt(3.0 * distance * maxf(slack, 0.0) / 8.0), MAX_SAG_M)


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


func _read_json(path: String) -> Dictionary:
	var parsed := RigMesh.read_json(path)
	if parsed.is_empty():
		last_error = "cannot read " + path
		push_error("RunningRigging: " + last_error)
	return parsed
