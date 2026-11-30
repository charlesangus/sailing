class_name Ocean
extends Node

## The visual ocean's FFT cascades on the GPU. Each frame it evolves the shared h0 amplitudes of
## the boat's OceanGpu to the boat's sim time, inverse transforms them and writes one layer per
## cascade of three textures, in Godot's world frame with texel (u, v) at world (x, z) =
## (u, v) * patch / RESOLUTION:
##   displacement_texture  RGBA32F: (east, up, south) displacement in m, the height in .g
##   slope_texture         RG32F:   dh/dx and dh/dz
##   jacobian_texture      R32F:    det of the horizontal displacement map, < 1 where compressed
## Without a RenderingDevice (headless, Compatibility renderer) it stays inert.

const RESOLUTION := 256
const CASCADES := 3
const FIELDS := 4
## Workgroups per axis of the per-texel shaders, whose groups are 16 x 16.
const TEXEL_GROUPS := 16
const EVOLVE_SHADER := "res://shaders/ocean/evolve.glsl"
const FFT_SHADER := "res://shaders/ocean/fft.glsl"
const OUTPUT_SHADER := "res://shaders/ocean/output.glsl"

@export var boat_path: NodePath

var displacement_texture := Texture2DArrayRD.new()
var slope_texture := Texture2DArrayRD.new()
var jacobian_texture := Texture2DArrayRD.new()
## m, patch side of each cascade of the uploaded sea.
var patch_sizes := PackedFloat32Array()
## s, the time the textures were last evolved to.
var time_s := 0.0

var _rd: RenderingDevice
var _boat: Node
var _sea: Object
var _has_sea := false
var _choppiness := 0.0
var _gravity := 0.0
var _rids: Array[RID] = []
var _evolve_pipeline := RID()
var _fft_pipeline := RID()
var _output_pipeline := RID()
var _h0_buffer := RID()
var _spectrum_buffer := RID()
var _displacement := RID()
var _slope := RID()
var _jacobian := RID()
var _evolve_set := RID()
var _fft_set := RID()
var _output_set := RID()
var _error := ""


func _ready() -> void:
	# After the boat has stepped this frame, so the cascades show the sim time its pose shows.
	process_priority = 100
	if not boat_path.is_empty():
		_boat = get_node_or_null(boat_path)
	setup(RenderingServer.get_rendering_device())


func _process(_delta: float) -> void:
	if _boat == null or not is_supported():
		return
	var sea: Object = _boat.get("ocean")
	if sea != _sea:
		set_sea(sea)
	if _has_sea:
		update(_boat.get_sim_time())


func _notification(what: int) -> void:
	if what == NOTIFICATION_PREDELETE:
		_release()


## Builds the pipelines and textures on `rd`; false, with last_error() set, when there is no
## device or a shader fails. Called by _ready with the main device.
func setup(rd: RenderingDevice) -> bool:
	_release()
	_rd = rd
	if _rd == null:
		_error = "no RenderingDevice"
		return false
	var evolve := _load_shader(EVOLVE_SHADER)
	var fft := _load_shader(FFT_SHADER)
	var output := _load_shader(OUTPUT_SHADER)
	if not (evolve.is_valid() and fft.is_valid() and output.is_valid()):
		_release()
		return false
	_evolve_pipeline = _track(_rd.compute_pipeline_create(evolve))
	_fft_pipeline = _track(_rd.compute_pipeline_create(fft))
	_output_pipeline = _track(_rd.compute_pipeline_create(output))

	var cells := RESOLUTION * RESOLUTION
	var complex_bytes := 8
	_h0_buffer = _track(_rd.storage_buffer_create(CASCADES * cells * complex_bytes))
	_spectrum_buffer = _track(_rd.storage_buffer_create(CASCADES * FIELDS * cells * complex_bytes))
	_displacement = _track(_create_texture(RenderingDevice.DATA_FORMAT_R32G32B32A32_SFLOAT))
	_slope = _track(_create_texture(RenderingDevice.DATA_FORMAT_R32G32_SFLOAT))
	_jacobian = _track(_create_texture(RenderingDevice.DATA_FORMAT_R32_SFLOAT))

	_evolve_set = _track(_rd.uniform_set_create([
		_buffer_uniform(0, _h0_buffer), _buffer_uniform(1, _spectrum_buffer)], evolve, 0))
	_fft_set = _track(_rd.uniform_set_create([_buffer_uniform(0, _spectrum_buffer)], fft, 0))
	_output_set = _track(_rd.uniform_set_create([
		_buffer_uniform(0, _spectrum_buffer), _image_uniform(1, _displacement),
		_image_uniform(2, _slope), _image_uniform(3, _jacobian)], output, 0))

	for rid in _rids:
		if not rid.is_valid():
			_release()
			_error = "creating the ocean's GPU resources failed"
			push_error("Ocean: " + _error)
			return false
	displacement_texture.texture_rd_rid = _displacement
	slope_texture.texture_rd_rid = _slope
	jacobian_texture.texture_rd_rid = _jacobian
	_error = ""
	return true


func is_supported() -> bool:
	return _rd != null and _output_set.is_valid()


func last_error() -> String:
	return _error


## Uploads the amplitudes of an OceanGpu, or clears the sea for null.
func set_sea(sea: Object) -> bool:
	_sea = sea
	if sea == null or not sea.is_configured():
		_has_sea = false
		return true
	var h0: Array[PackedFloat32Array] = []
	var patches := PackedFloat32Array()
	for c in CASCADES:
		h0.append(sea.get_h0(c))
		patches.append(sea.get_patch_m(c))
	return upload(h0, patches, sea.get_choppiness(), sea.get_gravity())


## Uploads raw amplitudes: per cascade, interleaved re, im of the centred RESOLUTION^2 grid in
## the layout of OceanGpu.get_h0.
func upload(h0: Array[PackedFloat32Array], patch_m: PackedFloat32Array, choppiness: float,
		gravity: float) -> bool:
	if not is_supported():
		return false
	var cells := RESOLUTION * RESOLUTION
	if h0.size() != CASCADES or patch_m.size() != CASCADES:
		push_error("Ocean upload: expected %d cascades" % CASCADES)
		return false
	var bytes := PackedByteArray()
	for c in CASCADES:
		if h0[c].size() != 2 * cells:
			push_error("Ocean upload: cascade %d holds %d floats" % [c, h0[c].size()])
			return false
		bytes.append_array(h0[c].to_byte_array())
	_rd.buffer_update(_h0_buffer, 0, bytes.size(), bytes)
	patch_sizes = patch_m
	_choppiness = choppiness
	_gravity = gravity
	_has_sea = true
	return true


## Evolves the cascades to sim time t, in s, and refreshes the textures.
func update(t: float) -> void:
	if not is_supported() or not _has_sea:
		return
	time_s = t
	var whole := floorf(t)
	var evolve_params := PackedFloat32Array([
		patch_sizes[0], patch_sizes[1], patch_sizes[2], 0.0,
		whole, t - whole, _choppiness, _gravity]).to_byte_array()

	var list := _rd.compute_list_begin()
	_rd.compute_list_bind_compute_pipeline(list, _evolve_pipeline)
	_rd.compute_list_bind_uniform_set(list, _evolve_set, 0)
	_rd.compute_list_set_push_constant(list, evolve_params, evolve_params.size())
	_rd.compute_list_dispatch(list, TEXEL_GROUPS, TEXEL_GROUPS, CASCADES)
	_rd.compute_list_end()

	for vertical in [0, 1]:
		var fft_params := PackedInt32Array([vertical, 0, 0, 0]).to_byte_array()
		list = _rd.compute_list_begin()
		_rd.compute_list_bind_compute_pipeline(list, _fft_pipeline)
		_rd.compute_list_bind_uniform_set(list, _fft_set, 0)
		_rd.compute_list_set_push_constant(list, fft_params, fft_params.size())
		_rd.compute_list_dispatch(list, RESOLUTION, FIELDS, CASCADES)
		_rd.compute_list_end()

	list = _rd.compute_list_begin()
	_rd.compute_list_bind_compute_pipeline(list, _output_pipeline)
	_rd.compute_list_bind_uniform_set(list, _output_set, 0)
	_rd.compute_list_dispatch(list, TEXEL_GROUPS, TEXEL_GROUPS, CASCADES)
	_rd.compute_list_end()


## Reads one cascade's displacement layer back: RGBA floats per texel, row-major in (u, v). This
## stalls the GPU and is meant for checks only.
func read_displacement(cascade: int) -> PackedFloat32Array:
	if not is_supported() or cascade < 0 or cascade >= CASCADES:
		return PackedFloat32Array()
	return _rd.texture_get_data(_displacement, cascade).to_float32_array()


func _load_shader(path: String) -> RID:
	var file := load(path) as RDShaderFile
	if file == null:
		_error = "cannot load " + path
		push_error("Ocean: " + _error)
		return RID()
	var spirv := file.get_spirv()
	if not spirv.compile_error_compute.is_empty():
		_error = "%s: %s" % [path, spirv.compile_error_compute]
		push_error("Ocean: " + _error)
		return RID()
	return _track(_rd.shader_create_from_spirv(spirv, path.get_file()))


func _create_texture(data_format: int) -> RID:
	var format := RDTextureFormat.new()
	format.texture_type = RenderingDevice.TEXTURE_TYPE_2D_ARRAY
	format.format = data_format
	format.width = RESOLUTION
	format.height = RESOLUTION
	format.array_layers = CASCADES
	format.usage_bits = (RenderingDevice.TEXTURE_USAGE_STORAGE_BIT
		| RenderingDevice.TEXTURE_USAGE_SAMPLING_BIT
		| RenderingDevice.TEXTURE_USAGE_CAN_COPY_FROM_BIT)
	return _rd.texture_create(format, RDTextureView.new())


func _buffer_uniform(binding: int, buffer: RID) -> RDUniform:
	var u := RDUniform.new()
	u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
	u.binding = binding
	u.add_id(buffer)
	return u


func _image_uniform(binding: int, texture: RID) -> RDUniform:
	var u := RDUniform.new()
	u.uniform_type = RenderingDevice.UNIFORM_TYPE_IMAGE
	u.binding = binding
	u.add_id(texture)
	return u


func _track(rid: RID) -> RID:
	_rids.append(rid)
	return rid


func _release() -> void:
	displacement_texture.texture_rd_rid = RID()
	slope_texture.texture_rd_rid = RID()
	jacobian_texture.texture_rd_rid = RID()
	if _rd != null:
		# Dependants first: uniform sets and pipelines before the shaders, buffers and textures.
		for i in range(_rids.size() - 1, -1, -1):
			if _rids[i].is_valid():
				_rd.free_rid(_rids[i])
	_rids.clear()
	_evolve_set = RID()
	_fft_set = RID()
	_output_set = RID()
	_has_sea = false
