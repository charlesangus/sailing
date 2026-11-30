class_name Rigging
extends Node3D
## Standing rigging of a BoatVisual parent: a bent mast, the shrouds, the forestay and the split
## backstay, in the hull frame under BoatVisual's HullFrame so no vertex is converted by hand. Rig
## points come from the boat dir's rig.json. The bend is visual only; the sail cloth luff stays pinned
## to the straight mast. Meshes are rebuilt only when the backstay control changes.

const MAST_SEGMENTS := 16
const WIRE_SEGMENTS := 12
const TUBE_SIDES := 6
const MAST_RADIUS := 0.055
const WIRE_RADIUS := 0.006
const MAX_BEND_M := 0.12
const MAX_FORESTAY_SAG_M := 0.1
const REBUILD_EPSILON := 0.005
const BACKSTAY_HALF_SPREAD := 0.45
const WIRE_COLOUR := Color(0.7, 0.72, 0.75)
const SPAR_COLOUR := Color(0.55, 0.57, 0.6)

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
	_mast_base = _vec3(rig["mast_axis_at_sheer"]["value"]) + shift
	_mast_top_z = float(rig["mast_top_above_water"]["value"])
	_hounds_z = float(rig["hounds_forestay_on_mast"]["value"][2]) + shift.z
	_lower_spreader_z = freeboard + float(rig["spreader_lower_height_above_sheer"]["value"]) + shift.z
	_forestay_deck = _vec3(rig["forestay_deck_point"]["value"]) + shift
	_chainplate = _vec3(rig["shroud_chainplate_base"]["value"]) + shift
	# rig.json has no backstay base; the transom end of the hull at deck height stands in.
	_backstay_deck = Vector3(shift.x - float(hydro["result"]["loa"]), 0.0, _forestay_deck.z)

	_mast_node = MeshInstance3D.new()
	_mast_node.name = "BentMast"
	_mast_node.material_override = _material(SPAR_COLOUR)
	_wire_node = MeshInstance3D.new()
	_wire_node.name = "StandingRigging"
	_wire_node.material_override = _material(WIRE_COLOUR)
	_visual.hull_frame.add_child(_mast_node)
	_visual.hull_frame.add_child(_wire_node)
	_visual.mast_mesh.visible = false
	_built = true
	return true


func _rebuild(backstay: float) -> void:
	rebuild_count += 1
	mast_bend_m = MAX_BEND_M * backstay
	forestay_sag_m = MAX_FORESTAY_SAG_M * (1.0 - backstay)

	var mast_points := PackedVector3Array()
	for i in MAST_SEGMENTS + 1:
		mast_points.append(_mast_point(float(i) / MAST_SEGMENTS * (_mast_top_z - _mast_base.z)
				+ _mast_base.z))
	_mast_node.mesh = _tube_mesh([mast_points], MAST_RADIUS)

	var hounds := _mast_point(_hounds_z)
	var lower := _mast_point(_lower_spreader_z)
	var chains := [_chainplate, Vector3(_chainplate.x, -_chainplate.y, _chainplate.z)]
	var wires := []
	for plate in chains:
		wires.append(_straight(plate, hounds))
		wires.append(_straight(plate, lower))
	wires.append(_sagged(_forestay_deck, hounds, forestay_sag_m))
	for side in [-1.0, 1.0]:
		wires.append(_straight(_backstay_deck + Vector3(0.0, side * BACKSTAY_HALF_SPREAD, 0.0), hounds))
	_wire_node.mesh = _tube_mesh(wires, WIRE_RADIUS)


# Sine bow forward between the pinned base and top.
func _mast_point(z: float) -> Vector3:
	var t := clampf((z - _mast_base.z) / (_mast_top_z - _mast_base.z), 0.0, 1.0)
	return Vector3(_mast_base.x + mast_bend_m * sin(PI * t), 0.0, z)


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
		points.append(from + along * s + aft * sag * sin(PI * s))
	return points


# One surface of constant-radius tubes along each polyline.
func _tube_mesh(polylines: Array, radius: float) -> ArrayMesh:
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
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	return mesh


func _material(colour: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = colour
	material.roughness = 0.6
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	return material


func _vec3(values: Array) -> Vector3:
	return Vector3(float(values[0]), float(values[1]), float(values[2]))


func _read_json(path: String) -> Dictionary:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		last_error = "cannot open " + path
		push_error("Rigging: " + last_error)
		return {}
	var parsed = JSON.parse_string(file.get_as_text())
	if typeof(parsed) != TYPE_DICTIONARY:
		last_error = "cannot parse " + path
		push_error("Rigging: " + last_error)
		return {}
	return parsed
