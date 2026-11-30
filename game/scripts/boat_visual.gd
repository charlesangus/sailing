class_name BoatVisual
extends Node3D
## Visuals for a SailBoat parent: the dossier hull and foils and a procedural rig, posed every frame
## from SailBoat.get_state(), and the sails, which are SailCloth children named MainCloth and
## JibCloth that shape and place themselves; this only colours them by the trim cue.
##
## Every mesh is built in the hull frame of the dossier (x forward, y to port, z up, origin at DWL
## midship) under one HullFrame node. HullFrame carries the hull-to-Godot axis change of
## gdext/src/frames.hpp and the offset to the CG, which the SailBoat node follows and which moves
## with the crew, so no vertex is converted by hand and rotations about the hull z axis are
## rotations about the hull's vertical.

const HULL_COLOUR := Color(0.93, 0.94, 0.95)
const APPENDAGE_COLOUR := Color(0.12, 0.13, 0.15)
const SPAR_COLOUR := Color(0.55, 0.57, 0.6)
const SAIL_COLOUR := Color(0.95, 0.93, 0.86)
const LUFF_COLOUR := Color(0.95, 0.72, 0.55)
const STALL_COLOUR := Color(0.8, 0.62, 0.62)

const MAST_RADIUS := 0.055
const BOOM_RADIUS := 0.047
const TILLER_LENGTH := 0.9
const TILLER_HEIGHT := 0.75
const HAND_SIZE := 0.09
const HAND_COLOUR := Color(0.95, 0.75, 0.2, 0.55)
const WINDEX_LENGTH := 0.32
const WINDEX_WIDTH := 0.03
const WINDEX_LIFT := 0.12
const WINDEX_COLOUR := Color(0.9, 0.2, 0.15)
const SWING_ITERATIONS := 30

var hull_frame: Node3D
var hull_mesh: MeshInstance3D
var keel_mesh: MeshInstance3D
var rudder_pivot: Node3D
var rudder_mesh: MeshInstance3D
var tiller_mesh: MeshInstance3D
## Pivots about the rudder stock to where the hand holds the tiller, so the gap to the tiller shows
## how far the rudder's load bends the helmsman's arm.
var hand_pivot: Node3D
var hand_mesh: MeshInstance3D
var mast_mesh: MeshInstance3D
var windex_pivot: Node3D
var boom: Node3D
var main_sail: SailCloth
var jib_sail: SailCloth
var last_error := ""

var _boat: Node3D
var _main_material: ShaderMaterial
var _jib_material: ShaderMaterial
var _main_geometry := {}
var _jib_geometry := {}


func _ready() -> void:
	_boat = get_parent() as Node3D
	if _boat == null or not _boat.has_method("get_state"):
		_fail("BoatVisual needs a SailBoat parent")
		return
	if build():
		update_from_state()


func _process(_delta: float) -> void:
	if hull_frame != null:
		update_from_state()


func is_built() -> bool:
	return hull_frame != null


func build() -> bool:
	var boat_dir: String = _boat.boat_dir
	var hydro := _read_json(boat_dir.path_join("hull_hydro.json"))
	var rig := _read_json(boat_dir.path_join("rig.json"))
	var sails := _read_json(boat_dir.path_join("sails.json"))
	var appendages := _read_json(boat_dir.path_join("appendages.json"))
	if hydro.is_empty() or rig.is_empty() or sails.is_empty() or appendages.is_empty():
		return false
	var hull_objects := _read_obj(boat_dir.path_join("hull_visual.obj"))
	var foil_objects := _read_obj(boat_dir.path_join("appendages.obj"))
	if hull_objects.is_empty() or not foil_objects.has("keel") or not foil_objects.has("rudder"):
		return _fail("the boat meshes could not be read from " + boat_dir)

	main_sail = get_node_or_null("MainCloth") as SailCloth
	jib_sail = get_node_or_null("JibCloth") as SailCloth
	if main_sail == null or jib_sail == null:
		return _fail("BoatVisual needs SailCloth children MainCloth and JibCloth")
	for sail in [main_sail, jib_sail]:
		if not (sail.material_override is ShaderMaterial):
			return _fail("SailCloth %s needs a ShaderMaterial material_override" % sail.name)

	# Rig and sail positions are in the provisional frame, which the dossier maps to the hull frame.
	var shift := Vector3(float(hydro["transform"]["stem_x_in_body"]), 0.0,
			float(hydro["transform"]["flotation_z_in_body"]))
	var stock := _vec3(appendages["foils"]["rudder"]["stock_position"]["value"])

	hull_frame = Node3D.new()
	hull_frame.name = "HullFrame"
	hull_frame.basis = SailBoat.hull_to_local_basis()
	add_child(hull_frame)

	var hull_material := _material(HULL_COLOUR)
	var dark := _material(APPENDAGE_COLOUR)
	var grey := _material(SPAR_COLOUR)

	hull_mesh = _mesh_node("Hull", _mesh_from_obj(hull_objects.values()[0]), hull_material)
	hull_frame.add_child(hull_mesh)
	keel_mesh = _mesh_node("Keel", _mesh_from_obj(foil_objects["keel"]), dark)
	hull_frame.add_child(keel_mesh)

	rudder_pivot = Node3D.new()
	rudder_pivot.name = "RudderPivot"
	rudder_pivot.position = stock
	hull_frame.add_child(rudder_pivot)
	rudder_mesh = _mesh_node("Rudder", _mesh_from_obj(foil_objects["rudder"]), dark)
	rudder_mesh.position = -stock
	rudder_pivot.add_child(rudder_mesh)
	tiller_mesh = _box_node("Tiller", Vector3(TILLER_LENGTH, 0.04, 0.04), dark)
	tiller_mesh.position = Vector3(TILLER_LENGTH * 0.5, 0.0, TILLER_HEIGHT)
	rudder_pivot.add_child(tiller_mesh)
	hand_pivot = Node3D.new()
	hand_pivot.name = "HandPivot"
	hand_pivot.position = stock
	hull_frame.add_child(hand_pivot)
	var hand_material := _material(HAND_COLOUR)
	hand_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	hand_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	hand_mesh = _box_node("Hand", Vector3.ONE * HAND_SIZE, hand_material)
	hand_mesh.position = Vector3(TILLER_LENGTH, 0.0, TILLER_HEIGHT)
	hand_pivot.add_child(hand_mesh)

	var mast_base := _vec3(rig["mast_axis_at_sheer"]["value"]) + shift
	var mast_top := Vector3(mast_base.x, 0.0, float(rig["mast_top_above_water"]["value"]))
	mast_mesh = _cylinder_node("Mast", mast_base, mast_top, MAST_RADIUS, grey)
	hull_frame.add_child(mast_mesh)

	windex_pivot = Node3D.new()
	windex_pivot.name = "Windex"
	windex_pivot.position = mast_top + Vector3(0.0, 0.0, WINDEX_LIFT)
	hull_frame.add_child(windex_pivot)
	var windex_shaft := _box_node("WindexShaft", Vector3(WINDEX_LENGTH, WINDEX_WIDTH, WINDEX_WIDTH), grey)
	windex_pivot.add_child(windex_shaft)
	var windex_head := _box_node("WindexHead", Vector3(WINDEX_LENGTH * 0.3, WINDEX_WIDTH * 1.4, WINDEX_WIDTH * 1.4), _material(WINDEX_COLOUR))
	windex_head.position = Vector3(WINDEX_LENGTH * 0.35, 0.0, 0.0)
	windex_pivot.add_child(windex_head)

	var main: Dictionary = sails["main"]
	_main_geometry = {
		"tack": _vec3(main["tack"]["value"]) + shift,
		"head": _vec3(main["head"]["value"]) + shift,
		"clew": _vec3(main["clew"]["value"]) + shift,
	}
	var jib: Dictionary = sails["jib"]
	_jib_geometry = {
		"tack": _vec3(jib["tack"]["value"]) + shift,
		"head": _vec3(jib["head"]["value"]) + shift,
		"clew": _vec3(jib["clew"]["value"]) + shift,
	}

	boom = Node3D.new()
	boom.name = "Boom"
	boom.position = _main_geometry["tack"]
	hull_frame.add_child(boom)
	var boom_vector: Vector3 = _main_geometry["clew"] - _main_geometry["tack"]
	var boom_mesh := _cylinder_node("BoomSpar", Vector3.ZERO, boom_vector, BOOM_RADIUS, grey)
	boom.add_child(boom_mesh)

	_main_material = _sail_material(main_sail)
	_jib_material = _sail_material(jib_sail)
	return true


func _sail_colour(state: Dictionary, sail: String) -> Color:
	var error := Hud.trim_error_deg(state, sail)
	if is_nan(error):
		return SAIL_COLOUR
	match Hud.trim_cue(error):
		Hud.Cue.LUFF:
			return LUFF_COLOUR
		Hud.Cue.STALL:
			return STALL_COLOUR
	return SAIL_COLOUR


## Poses the hull frame, boom and rudder, and colours the sails, from the boat's current state.
func update_from_state() -> void:
	var state: Dictionary = _boat.get_state()
	if not state.get("active", false):
		return
	hull_frame.position = state["hull_origin_local"]
	rudder_pivot.basis = Basis(Vector3(0.0, 0.0, 1.0), deg_to_rad(float(state["rudder_angle_deg"])))
	hand_pivot.basis = Basis(Vector3(0.0, 0.0, 1.0), deg_to_rad(float(state["tiller_command_deg"])))

	windex_pivot.basis = windex_basis(float(state["awa_deg"]))

	var main_swing := _swing_for_chord_angle(_main_geometry, deg_to_rad(float(state["main_angle_deg"])))
	boom.basis = Basis(Vector3(0.0, 0.0, 1.0), main_swing)

	_main_material.set_shader_parameter("cloth_color", _sail_colour(state, "main"))
	_jib_material.set_shader_parameter("cloth_color", _sail_colour(state, "jib"))


## Orientation of the windex for an apparent wind angle, degrees from the bow and positive to
## starboard. The red head points to where the wind comes from, so the windex weathervanes with it.
## Hull y is to port, so a starboard angle is a negative rotation about hull z.
static func windex_basis(awa_deg: float) -> Basis:
	return Basis(Vector3(0.0, 0.0, 1.0), -deg_to_rad(awa_deg))


# The sail's chord angle is measured in the body xy plane from dead aft, positive with the clew to
# port. A rotation about the luff axis moves the clew along a cone, so for a raked luff the rotation
# that gives a wanted projected angle is found by iteration. About a vertical luff it is exactly
# minus the angle: positive rotation about hull z carries the clew to starboard.
func _swing_for_chord_angle(geometry: Dictionary, wanted: float) -> float:
	var axis := _luff_axis(geometry)
	var chord: Vector3 = geometry["clew"] - geometry["tack"]
	var swing := -wanted
	for i in SWING_ITERATIONS:
		var clew := Basis(axis, swing) * chord
		var error := wanted - atan2(clew.y, -clew.x)
		if absf(error) < 1e-6:
			break
		swing -= error
	return swing


func _luff_axis(geometry: Dictionary) -> Vector3:
	return (geometry["head"] - geometry["tack"]).normalized()


func _fail(message: String) -> bool:
	last_error = message
	push_error("BoatVisual: " + message)
	return false


func _read_json(path: String) -> Dictionary:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		_fail("cannot open " + path)
		return {}
	var parsed = JSON.parse_string(file.get_as_text())
	if typeof(parsed) != TYPE_DICTIONARY:
		_fail("cannot parse " + path)
		return {}
	return parsed


func _vec3(values: Array) -> Vector3:
	return Vector3(float(values[0]), float(values[1]), float(values[2]))


# Reads an OBJ at runtime rather than importing it: the dossier is the single source and the folder
# is .gdignore'd, so the same files the simulation loads are the ones drawn, with no copy to
# regenerate. Returns object name to {"vertices": PackedVector3Array, "indices": PackedInt32Array},
# triangulating polygons as fans. A file with no "o" lines is one object named "".
func _read_obj(path: String) -> Dictionary:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		_fail("cannot open " + path)
		return {}
	var positions := PackedVector3Array()
	var objects := {}
	var current := ""
	var remap := {}
	var vertices := PackedVector3Array()
	var indices := PackedInt32Array()
	var started := false
	while not file.eof_reached():
		var line := file.get_line()
		if line.begins_with("v "):
			var parts := line.split(" ", false)
			positions.append(Vector3(float(parts[1]), float(parts[2]), float(parts[3])))
		elif line.begins_with("o "):
			if started:
				objects[current] = {"vertices": vertices, "indices": indices}
			current = line.substr(2).strip_edges()
			remap = {}
			vertices = PackedVector3Array()
			indices = PackedInt32Array()
			started = true
		elif line.begins_with("f "):
			started = true
			var parts := line.split(" ", false)
			var face := PackedInt32Array()
			for i in range(1, parts.size()):
				var source := int(parts[i].get_slice("/", 0)) - 1
				if not remap.has(source):
					remap[source] = vertices.size()
					vertices.append(positions[source])
				face.append(remap[source])
			for i in range(1, face.size() - 1):
				indices.append_array(PackedInt32Array([face[0], face[i], face[i + 1]]))
	if started:
		objects[current] = {"vertices": vertices, "indices": indices}
	return objects


func _mesh_from_obj(object: Dictionary) -> ArrayMesh:
	return _indexed_mesh(object["vertices"], object["indices"])


# Smooth, area-weighted vertex normals. The input triangles are counter-clockwise seen from outside,
# as in the dossier OBJs; Godot's front faces are clockwise, so the emitted indices swap two
# vertices. Left as they were, every face would be a back face and the renderer would light the
# hull with its normals flipped inward.
func _indexed_mesh(vertices: PackedVector3Array, indices: PackedInt32Array) -> ArrayMesh:
	var normals := PackedVector3Array()
	normals.resize(vertices.size())
	for t in range(0, indices.size(), 3):
		var a := indices[t]
		var b := indices[t + 1]
		var c := indices[t + 2]
		var face_normal := (vertices[b] - vertices[a]).cross(vertices[c] - vertices[a])
		normals[a] += face_normal
		normals[b] += face_normal
		normals[c] += face_normal
	for i in normals.size():
		normals[i] = normals[i].normalized()
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = vertices
	arrays[Mesh.ARRAY_NORMAL] = normals
	var clockwise := indices.duplicate()
	for t in range(0, clockwise.size(), 3):
		clockwise[t + 1] = indices[t + 2]
		clockwise[t + 2] = indices[t + 1]
	arrays[Mesh.ARRAY_INDEX] = clockwise
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	return mesh


func _mesh_node(node_name: String, mesh: Mesh, material: Material) -> MeshInstance3D:
	var node := MeshInstance3D.new()
	node.name = node_name
	node.mesh = mesh
	node.material_override = material
	return node


func _box_node(node_name: String, size: Vector3, material: Material) -> MeshInstance3D:
	var box := BoxMesh.new()
	box.size = size
	return _mesh_node(node_name, box, material)


func _cylinder_node(node_name: String, from: Vector3, to: Vector3, radius: float,
		material: Material) -> MeshInstance3D:
	var cylinder := CylinderMesh.new()
	cylinder.top_radius = radius
	cylinder.bottom_radius = radius
	cylinder.height = from.distance_to(to)
	var node := _mesh_node(node_name, cylinder, material)
	node.basis = Basis(Quaternion(Vector3.UP, (to - from).normalized()))
	node.position = (from + to) * 0.5
	return node


func _material(colour: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = colour
	material.roughness = 0.6
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	return material


# Each sail gets its own copy of the scene's material so the trim tint of one does not colour the other.
func _sail_material(sail: SailCloth) -> ShaderMaterial:
	var material := sail.material_override.duplicate() as ShaderMaterial
	material.set_shader_parameter("cloth_color", SAIL_COLOUR)
	sail.material_override = material
	return material
