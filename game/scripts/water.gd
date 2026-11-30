class_name Water
extends MeshInstance3D

## The sea surface: a clipmap grid centred on the camera, displaced by the Ocean's cascades and
## flat at y = 0 without them. The node follows the camera horizontally in whole snap_m steps,
## while the shader centres the grid on the camera itself and snaps each level to its own
## lattice. It feeds the shader a depth texture baked from the terrain's bathymetry, which fades
## the waves out towards the shore and leaves land without any.
##
## A camera under a crest sees the surface's underside, shaded as from below; nothing clamps it.

const DEPTH_SHADER_RECT := "depth_rect"

@export var terrain_path: NodePath
@export var ocean_path: NodePath
@export var snap_m := 64.0
@export var depth_resolution := 256
## m, cell side of the finest clipmap level.
@export var cell_m := 0.5
## Cells from the centre to the edge of each level; even.
@export var level_half_cells := 64
@export var levels := 9
## m, the deepest trough or highest crest the culling box allows for.
@export var max_wave_m := 20.0

var depth_image: Image
var depth_texture: ImageTexture
## World x, z of the depth texture's min corner and its extent in metres.
var depth_rect := Rect2()

var _terrain: Node
var _ocean: Ocean
var _material: ShaderMaterial
var _textures_bound := false


func _ready() -> void:
	# After the camera has moved this frame.
	process_priority = 200
	top_level = true
	_material = material_override as ShaderMaterial
	mesh = OceanMesh.build(cell_m, level_half_cells, levels)
	var extent := OceanMesh.outer_extent(cell_m, level_half_cells, levels) + snap_m
	mesh.custom_aabb = AABB(Vector3(-extent, -max_wave_m, -extent),
		Vector3(2.0 * extent, 2.0 * max_wave_m, 2.0 * extent))
	_terrain = _find_sibling(terrain_path, func(n: Node) -> bool: return n is TerrainBuilder)
	_ocean = _find_sibling(ocean_path, func(n: Node) -> bool: return n is Ocean) as Ocean
	if _terrain != null and _terrain.is_built():
		bake_depth(_terrain)
	_follow_camera()
	_update_waves()


func _process(_delta: float) -> void:
	_follow_camera()
	_update_waves()


## Bakes water depth in metres (0 on land) into a low-resolution float texture. Pixel i covers
## the world span [i, i + 1] / resolution of the terrain's extent, sampled at its centre.
func bake_depth(terrain: Node) -> void:
	depth_rect = terrain.godot_bounds()
	var min_x := depth_rect.position.x
	var min_z := depth_rect.position.y
	var size_x := depth_rect.size.x
	var size_z := depth_rect.size.y
	depth_image = Image.create(depth_resolution, depth_resolution, false, Image.FORMAT_RF)
	for row in depth_resolution:
		var z := min_z + (row + 0.5) / depth_resolution * size_z
		for col in depth_resolution:
			var x := min_x + (col + 0.5) / depth_resolution * size_x
			var height: float = terrain.height_at_godot(Vector3(x, 0.0, z))
			depth_image.set_pixel(col, row, Color(maxf(-height, 0.0), 0.0, 0.0))
	depth_texture = ImageTexture.create_from_image(depth_image)
	if _material != null:
		_material.set_shader_parameter("depth_tex", depth_texture)
		_material.set_shader_parameter(DEPTH_SHADER_RECT,
			Vector4(depth_rect.position.x, depth_rect.position.y, depth_rect.size.x, depth_rect.size.y))


## Baked depth in metres at a Godot-frame point; open-sea depth is not applied outside the map.
func depth_at(point: Vector3) -> float:
	if depth_image == null or not depth_rect.has_point(Vector2(point.x, point.z)):
		return -1.0
	var col := clampi(int((point.x - depth_rect.position.x) / depth_rect.size.x * depth_resolution), 0, depth_resolution - 1)
	var row := clampi(int((point.z - depth_rect.position.y) / depth_rect.size.y * depth_resolution), 0, depth_resolution - 1)
	return depth_image.get_pixel(col, row).r


func _follow_camera() -> void:
	var camera := get_viewport().get_camera_3d()
	if camera == null:
		return
	var at := camera.global_position
	global_position = Vector3(snappedf(at.x, snap_m), 0.0, snappedf(at.z, snap_m))
	if _material != null:
		_material.set_shader_parameter("view_centre", Vector2(at.x, at.z))


func _update_waves() -> void:
	if _material == null:
		return
	var live := _ocean != null and _ocean.has_sea()
	if live and not _textures_bound:
		_material.set_shader_parameter("displacement_tex", _ocean.displacement_texture)
		_material.set_shader_parameter("slope_tex", _ocean.slope_texture)
		_material.set_shader_parameter("jacobian_tex", _ocean.jacobian_texture)
		_textures_bound = true
	if live:
		var patches := _ocean.patch_sizes
		_material.set_shader_parameter("patch_m", Vector3(patches[0], patches[1], patches[2]))
		_material.set_shader_parameter("crest_height_m", maxf(0.5 * _ocean.significant_height(), 0.05))
	_material.set_shader_parameter("wave_mix", 1.0 if live else 0.0)


func _find_sibling(path: NodePath, matches: Callable) -> Node:
	if not path.is_empty():
		return get_node_or_null(path)
	var ancestor := get_parent()
	while ancestor != null:
		for child in ancestor.get_children():
			if matches.call(child):
				return child
		ancestor = ancestor.get_parent()
	return null
