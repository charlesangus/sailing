class_name Rigging
extends Node3D
## Standing rigging of a BoatVisual parent: a bent mast, the shrouds, the forestay and the split
## backstay, in the hull frame under BoatVisual's HullFrame so no vertex is converted by hand. Rig
## points come from the boat dir's rig.json. The bend and sag under the backstay come from SailBoat,
## which the sail cloth pins and mast collider use too. Visual only. Meshes are rebuilt only when
## the backstay control changes.

const RigMesh := preload("res://scripts/rig_mesh.gd")
const MAST_SEGMENTS := 16
const WIRE_SEGMENTS := 12
const TUBE_SIDES := 6
const MAST_RADIUS := 0.055
const WIRE_RADIUS := 0.006
const REBUILD_EPSILON := 0.005
const BACKSTAY_HALF_SPREAD := 0.45
const WIRE_COLOUR := Color(0.7, 0.72, 0.75)
const SPAR_COLOUR := Color(0.55, 0.57, 0.6)
const ROUGHNESS := 0.6

## Forward displacement of the mast at mid height, m.
var mast_bend_m := 0.0
## Aft displacement of the forestay at mid length, m.
var forestay_sag_m := 0.0
var rebuild_count := 0
var last_error := ""

var _visual: BoatVisual
var _boat: Node3D
var _built := false
var _backstay_drawn := -1.0
var _mast_base := Vector3.ZERO
var _mast_top_z := 0.0
var _hounds_z := 0.0
var _lower_spreader_z := 0.0
var _forestay_deck := Vector3.ZERO
var _chainplate := Vector3.ZERO
var _backstay_deck := Vector3.ZERO
var _mast_node: MeshInstance3D
var _wire_node: MeshInstance3D


func _ready() -> void:
	_visual = get_parent() as BoatVisual
	if _visual != null:
		_boat = _visual.get_parent() as Node3D


func _process(_delta: float) -> void:
	update_from_state()


func is_built() -> bool:
	return _built


## Builds on first use, once the parent has its hull frame, and redraws if the backstay moved.
func update_from_state() -> void:
	if _boat == null or not _visual.is_built():
		return
	if not _built and not _build():
		return
	var backstay := clampf(float(_boat.backstay), 0.0, 1.0)
	if absf(backstay - _backstay_drawn) < REBUILD_EPSILON:
		return
	_backstay_drawn = backstay
	_rebuild(backstay)


func _build() -> bool:
	var boat_dir: String = _boat.boat_dir
	var rig := _read_json(boat_dir.path_join("rig.json"))
	var hydro := _read_json(boat_dir.path_join("hull_hydro.json"))
	if rig.is_empty() or hydro.is_empty():
		return false
	var shift := Vector3(float(hydro["transform"]["stem_x_in_body"]), 0.0,
			float(hydro["transform"]["flotation_z_in_body"]))
	var freeboard := float(rig["freeboard_at_mast"]["value"])
	_mast_base = RigMesh.vec3(rig["mast_axis_at_sheer"]["value"]) + shift
	_mast_top_z = float(rig["mast_top_above_water"]["value"])
	_hounds_z = float(rig["hounds_forestay_on_mast"]["value"][2]) + shift.z
	_lower_spreader_z = freeboard + float(rig["spreader_lower_height_above_sheer"]["value"]) + shift.z
	_forestay_deck = RigMesh.vec3(rig["forestay_deck_point"]["value"]) + shift
	_chainplate = RigMesh.vec3(rig["shroud_chainplate_base"]["value"]) + shift
	# rig.json has no backstay base; the transom end of the hull at deck height stands in.
	_backstay_deck = Vector3(shift.x - float(hydro["result"]["loa"]), 0.0, _forestay_deck.z)

	_mast_node = MeshInstance3D.new()
	_mast_node.name = "BentMast"
	_mast_node.material_override = RigMesh.material(SPAR_COLOUR, ROUGHNESS)
	_wire_node = MeshInstance3D.new()
	_wire_node.name = "StandingRigging"
	_wire_node.material_override = RigMesh.material(WIRE_COLOUR, ROUGHNESS)
	_visual.hull_frame.add_child(_mast_node)
	_visual.hull_frame.add_child(_wire_node)
	_visual.mast_mesh.visible = false
	_built = true
	return true


func _rebuild(backstay: float) -> void:
	rebuild_count += 1
	mast_bend_m = SailBoat.mast_bend_for_backstay(backstay)
	forestay_sag_m = SailBoat.forestay_sag_for_backstay(backstay)

	var mast_points := PackedVector3Array()
	for i in MAST_SEGMENTS + 1:
		mast_points.append(_mast_point(float(i) / MAST_SEGMENTS * (_mast_top_z - _mast_base.z)
				+ _mast_base.z))
	_mast_node.mesh = RigMesh.tube_mesh([mast_points], MAST_RADIUS, TUBE_SIDES)

	var hounds := _mast_point(_hounds_z)
	var lower := _mast_point(_lower_spreader_z)
	var chains := [_chainplate, Vector3(_chainplate.x, -_chainplate.y, _chainplate.z)]
	var wires := []
	for plate in chains:
		wires.append(_straight(plate, hounds))
		wires.append(_straight(plate, lower))
	wires.append(_sagged(_forestay_deck, hounds, forestay_sag_m))
	var masthead := _mast_point(_mast_top_z)
	for side in [-1.0, 1.0]:
		wires.append(_straight(_backstay_deck + Vector3(0.0, side * BACKSTAY_HALF_SPREAD, 0.0),
				masthead))
	_wire_node.mesh = RigMesh.tube_mesh(wires, WIRE_RADIUS, TUBE_SIDES)


func _mast_point(z: float) -> Vector3:
	var t := (z - _mast_base.z) / (_mast_top_z - _mast_base.z)
	return Vector3(_mast_base.x + mast_bend_m * SailBoat.rig_bow(t), 0.0, z)


func _straight(from: Vector3, to: Vector3) -> PackedVector3Array:
	return _sagged(from, to, 0.0)


# Points from `from` to `to` bowed aft, in the xz plane, by `sag` at mid length.
func _sagged(from: Vector3, to: Vector3, sag: float) -> PackedVector3Array:
	var points := PackedVector3Array()
	var along := to - from
	var aft := Vector3(-along.z, 0.0, along.x).normalized()
	if aft.x > 0.0:
		aft = -aft
	for i in WIRE_SEGMENTS + 1:
		var s := float(i) / WIRE_SEGMENTS
		points.append(from + along * s + aft * sag * SailBoat.rig_bow(s))
	return points


func _read_json(path: String) -> Dictionary:
	var parsed := RigMesh.read_json(path)
	if parsed.is_empty():
		last_error = "cannot read " + path
		push_error("Rigging: " + last_error)
	return parsed
