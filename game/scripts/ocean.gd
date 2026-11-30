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
##
## The sea state is set from the Sea section of the settings panel, which fills the wind-sea and
## swell fields below and calls apply_sea_settings(). The dev controls override the wind sea's
## height directly: the exported hs_m, the command line (`-- --hs=1.5`, optionally `--tp=6`), or
## F8 in game, which cycles DEV_HS_STEPS. Each gives the boat a new OceanGpu, which restarts it in
## place.

const RESOLUTION := 256
const CASCADES := 3
const FIELDS := 4
## Workgroups per axis of the per-texel shaders, whose groups are 16 x 16.
const TEXEL_GROUPS := 16
const EVOLVE_SHADER := "res://shaders/ocean/evolve.glsl"
const FFT_SHADER := "res://shaders/ocean/fft.glsl"
const OUTPUT_SHADER := "res://shaders/ocean/output.glsl"

## Significant height steps the F8 key cycles through, in m.
const DEV_HS_STEPS: Array[float] = [0.0, 0.3, 1.5, 3.0]
## s, how long the wind must hold still before a changed wind rebuilds a wind-coupled sea; a
## rebuild restarts the boat in place, so a slider drag must not trigger one per step.
const WIND_DEBOUNCE_S := 0.5

@export var boat_path: NodePath
## m, significant wave height given to the boat at start; 0 is flat water.
@export var hs_m := 0.0
## s, peak period; 0 picks one from hs_m.
@export var tp_s := 0.0
@export var sea_seed := 1
@export var choppiness := 1.0
## On: a fetch-limited wind sea grown by the boat's true wind speed.
@export var wind_sea_enabled := false
## km, the distance the wind blows over water, which limits the wind sea.
@export var fetch_km := 20.0
## m, significant height of the optional swell; 0 is none.
@export var swell_hs_m := 0.0
## s, peak period of the swell.
@export var swell_tp_s := 12.0
## Compass bearing the swell comes from, degrees true.
@export var swell_direction_deg := 270.0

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
var _wind_key := Vector2.ZERO
var _wind_hold_s := -1.0


func _ready() -> void:
	# After the boat has stepped this frame, so the cascades show the sim time its pose shows.
	process_priority = 100
	if not boat_path.is_empty():
		_boat = get_node_or_null(boat_path)
	setup(RenderingServer.get_rendering_device())
	_read_command_line()
	if _boat != null:
		_wind_key = _wind_signature()
		if hs_m > 0.0 or wind_sea_enabled or swell_hs_m > 0.0:
			apply_sea_settings()


func _process(delta: float) -> void:
	_follow_wind(delta)
	if _boat == null or not is_supported():
		return
	var sea: Object = _boat.get("ocean")
	if sea != _sea:
		set_sea(sea)
	if _has_sea:
		update(_boat.get_sim_time())


func _unhandled_key_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo or key.keycode != KEY_F8:
		return
	var next := 0
	for i in DEV_HS_STEPS.size():
		if DEV_HS_STEPS[i] <= hs_m + 1e-3:
			next = (i + 1) % DEV_HS_STEPS.size()
	apply_sea_state(DEV_HS_STEPS[next], tp_s)
	print("Ocean: Hs %.1f m" % hs_m)
	get_viewport().set_input_as_handled()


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


## Gives the boat a JONSWAP sea of significant height hs, in m, from the boat's wind direction,
## with peak period tp in s (0 picks one from hs); hs 0 gives flat water. Works without a GPU, as
## the boat's physics needs none.
func apply_sea_state(hs: float, tp: float = 0.0) -> bool:
	if _boat == null:
		return false
	hs_m = maxf(hs, 0.0)
	tp_s = tp
	return apply_sea_settings()


## Gives the boat the sea the settings describe: the wind sea (when enabled, or forced by a
## direct Hs from hs_m) plus the swell. No wave height at all is flat water.
func apply_sea_settings() -> bool:
	if _boat == null:
		return false
	_wind_key = _wind_signature()
	_wind_hold_s = -1.0
	var args := _sea_args()
	if spectrum_height() <= 0.0:
		_boat.ocean = null
		return true
	var sea := OceanGpu.new()
	if not sea.configure_sea(args[0], args[1], args[2], args[3], args[4], args[5], args[6],
			args[7], args[8], sea_seed, choppiness):
		return false
	_boat.ocean = sea
	return true


## m, significant height of the sea the current settings describe, from the core spectrum; 0 for
## flat water. Needs no GPU.
func spectrum_height() -> float:
	if _boat == null:
		return 0.0
	var a := _sea_args()
	return OceanGpu.sea_significant_height(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8])


func _sea_args() -> Array:
	var forced := hs_m > 0.0
	var period := 0.0
	if forced:
		period = tp_s if tp_s > 0.0 else default_peak_period(hs_m)
	return [_boat.wind_speed_kn, wind_sea_enabled or forced, fetch_km * 1000.0,
		_boat.wind_direction_deg, swell_hs_m, swell_tp_s, swell_direction_deg,
		hs_m if forced else 0.0, period]


func _wind_signature() -> Vector2:
	return Vector2(_boat.wind_speed_kn, _boat.wind_direction_deg)


func _follow_wind(delta: float) -> void:
	if _boat == null or not (wind_sea_enabled or hs_m > 0.0):
		return
	var key := _wind_signature()
	if key != _wind_key:
		_wind_key = key
		_wind_hold_s = WIND_DEBOUNCE_S
		return
	if _wind_hold_s < 0.0:
		return
	_wind_hold_s -= delta
	if _wind_hold_s <= 0.0:
		apply_sea_settings()


## s, a fetch-limited wind sea's peak period for significant height hs in m.
static func default_peak_period(hs: float) -> float:
	return 1.0 + 4.0 * sqrt(hs)


## True while the textures hold a live sea.
func has_sea() -> bool:
	return is_supported() and _has_sea


## m, significant height of the sea on show, 0 for none.
func significant_height() -> float:
	if not has_sea() or _sea == null:
		return 0.0
	return _sea.get_significant_height()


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


func _read_command_line() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--hs="):
			hs_m = arg.trim_prefix("--hs=").to_float()
		elif arg.begins_with("--tp="):
			tp_s = arg.trim_prefix("--tp=").to_float()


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
