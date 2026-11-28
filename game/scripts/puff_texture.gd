class_name PuffTexture
extends Node
## Bakes the core gust field around the boat into a float texture at 10 Hz and feeds it to the
## water. The texture is the reusable input for any surface shader: `texture` holds the ratio of
## gusty to mean wind speed in its red channel, and `rect` is (min world x, min world z, extent x,
## extent z) in Godot's frame, so uv = (world.xz - rect.xy) / rect.zw. Image row 0 is the
## northern edge (Godot -Z), the reverse of the core grid's row order.

signal updated

@export var boat_path: NodePath
@export var water_path: NodePath
@export var size_m := 1024.0
@export var resolution := 128
@export var rate_hz := 10.0

var texture: ImageTexture
var image: Image
var rect := Vector4(0.0, 0.0, 1.0, 1.0)

var _boat: Node3D
var _material: ShaderMaterial
var _since := 0.0


func _ready() -> void:
	_boat = get_node_or_null(boat_path) as Node3D
	var water := get_node_or_null(water_path) as MeshInstance3D
	if water != null:
		_material = water.material_override as ShaderMaterial
	refresh()


func _process(delta: float) -> void:
	_since += delta
	if _since >= 1.0 / rate_hz:
		refresh()


## Rebuilds the texture around the boat now.
func refresh() -> void:
	_since = 0.0
	if _boat == null:
		return
	var cell := size_m / resolution
	var at := _boat.global_position
	# Snapping the centre to whole cells keeps the pattern from shimmering as the boat moves.
	var centre := Vector3(snappedf(at.x, cell), 0.0, snappedf(at.z, cell))
	var grid: PackedFloat32Array = _boat.get_gust_grid(centre, size_m, resolution)
	if grid.size() != resolution * resolution:
		return
	var bytes := PackedByteArray()
	bytes.resize(grid.size() * 4)
	for row in resolution:
		var source := (resolution - 1 - row) * resolution
		for col in resolution:
			bytes.encode_float((row * resolution + col) * 4, grid[source + col])
	image = Image.create_from_data(resolution, resolution, false, Image.FORMAT_RF, bytes)
	rect = Vector4(centre.x - size_m * 0.5, centre.z - size_m * 0.5, size_m, size_m)
	if texture == null:
		texture = ImageTexture.create_from_image(image)
	else:
		texture.update(image)
	apply_to(_material)
	updated.emit()


## Sets the puff uniforms on a ShaderMaterial that declares puff_tex and puff_rect.
func apply_to(material: ShaderMaterial) -> void:
	if material == null or texture == null:
		return
	material.set_shader_parameter("puff_tex", texture)
	material.set_shader_parameter("puff_rect", rect)


## The speed ratio in the texel under a Godot-frame point, or 1 outside the texture.
func ratio_at(point: Vector3) -> float:
	if image == null:
		return 1.0
	var u := (point.x - rect.x) / rect.z
	var v := (point.z - rect.y) / rect.w
	if u < 0.0 or u >= 1.0 or v < 0.0 or v >= 1.0:
		return 1.0
	return image.get_pixel(int(u * resolution), int(v * resolution)).r
