class_name OceanDebug
extends Node3D

## F9 toggles a grid of small markers at the core's physics water height around the boat, so a
## mismatch with the GPU-rendered surface shows. Read-only: it only asks the boat for heights.

const GRID := 9
const SPACING_M := 1.75
const MARKER_RADIUS_M := 0.07
const QUERY_HZ := 15.0

@export var boat_path: NodePath

var _boat: Node3D
var _multimesh: MultiMesh
var _instance: MultiMeshInstance3D
var _since_query := 0.0


func _ready() -> void:
	_boat = get_node_or_null(boat_path) as Node3D
	var mesh := SphereMesh.new()
	mesh.radius = MARKER_RADIUS_M
	mesh.height = 2.0 * MARKER_RADIUS_M
	mesh.radial_segments = 8
	mesh.rings = 4
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = Color(1.0, 0.2, 0.1)
	material.no_depth_test = true
	mesh.material = material
	_multimesh = MultiMesh.new()
	_multimesh.transform_format = MultiMesh.TRANSFORM_3D
	_multimesh.mesh = mesh
	_multimesh.instance_count = GRID * GRID
	_instance = MultiMeshInstance3D.new()
	_instance.multimesh = _multimesh
	_instance.top_level = true
	_instance.custom_aabb = AABB(Vector3(-1.0e4, -1.0e3, -1.0e4), Vector3(2.0e4, 2.0e3, 2.0e4))
	add_child(_instance)
	set_enabled(false)


func is_enabled() -> bool:
	return visible


func set_enabled(on: bool) -> void:
	visible = on
	set_process(on)
	if on:
		_since_query = 1.0 / QUERY_HZ
		refresh()


## The grid's world (x, z) points, centred on the boat and axis-aligned.
func grid_points() -> PackedVector3Array:
	var centre := _boat.global_position if _boat != null else Vector3.ZERO
	var points := PackedVector3Array()
	var half := (GRID - 1) * 0.5
	for row in GRID:
		for col in GRID:
			points.append(Vector3(centre.x + (col - half) * SPACING_M, 0.0, centre.z + (row - half) * SPACING_M))
	return points


## Moves the markers to the physics heights now; false when there is no boat to ask.
func refresh() -> bool:
	if _boat == null or not _boat.has_method("get_physics_water_heights"):
		return false
	var points := grid_points()
	var heights: PackedFloat32Array = _boat.get_physics_water_heights(points)
	for i in points.size():
		_multimesh.set_instance_transform(i, Transform3D(Basis.IDENTITY, Vector3(points[i].x, heights[i], points[i].z)))
	return true


func _process(delta: float) -> void:
	_since_query += delta
	if _since_query >= 1.0 / QUERY_HZ:
		_since_query = 0.0
		refresh()


func _unhandled_key_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo or key.keycode != KEY_F9:
		return
	set_enabled(not visible)
	get_viewport().set_input_as_handled()
