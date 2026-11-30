extends SceneTree

const EASED_SHEET := 0.0
const TRIMMED_SHEET := 1.0
const SETTLE_SECONDS := 8.0
const EASE_SECONDS := 1.0
const UPWIND_WIND_FROM_DEG := 300.0


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	quit(1)


func _vertex_count(node: MeshInstance3D) -> int:
	return (node.mesh as ArrayMesh).surface_get_arrays(0)[Mesh.ARRAY_VERTEX].size()


func _initialize() -> void:
	var packed: PackedScene = load("res://scenes/boat.tscn")
	if packed == null:
		_fail("cannot load boat.tscn")
		return
	var boat = packed.instantiate()
	root.add_child(boat)
	await process_frame
	var visual: BoatVisual = boat.get_node("Visual")
	var rigging = visual.get_node("RunningRigging")
	if not visual.is_built():
		_fail("visual not built: " + visual.last_error)
		return

	boat.wind_direction_deg = UPWIND_WIND_FROM_DEG
	boat.mainsheet = TRIMMED_SHEET
	boat.jib_sheet_port = TRIMMED_SHEET
	boat.jib_sheet_starboard = TRIMMED_SHEET
	boat.step_seconds(SETTLE_SECONDS)
	visual.update_from_state()
	visual.main_sail.advance(1.0 / 60.0)
	visual.jib_sail.advance(1.0 / 60.0)
	rigging.update_from_state()
	if not rigging.is_built():
		_fail("running rigging not built: " + rigging.last_error)
		return
	var main_trimmed = rigging.main_sag_m
	var jib_trimmed = rigging.jib_sag_m
	var side_trimmed = rigging.jib_side
	var hull_children: Array = visual.hull_frame.get_children()
	var sheets: MeshInstance3D = visual.hull_frame.get_node("Sheets")
	if _vertex_count(sheets) <= 0:
		_fail("no sheet vertices")
		return

	boat.mainsheet = EASED_SHEET
	boat.jib_sheet_port = EASED_SHEET
	boat.jib_sheet_starboard = EASED_SHEET
	boat.step_seconds(EASE_SECONDS)
	visual.update_from_state()
	visual.main_sail.advance(1.0 / 60.0)
	visual.jib_sail.advance(1.0 / 60.0)
	rigging.update_from_state()
	if rigging.main_sag_m <= main_trimmed + 0.02:
		_fail("mainsheet sag %f eased is not above %f trimmed" % [rigging.main_sag_m, main_trimmed])
		return
	if rigging.jib_sag_m <= jib_trimmed + 0.02:
		_fail("jib sheet sag %f eased is not above %f trimmed" % [rigging.jib_sag_m, jib_trimmed])
		return
	if rigging.lazy_sag_m <= 0.0:
		_fail("lazy jib sheet does not hang")
		return
	var jib_clew_y: float = visual.hull_frame.to_local(visual.jib_sail.get_clew_global()).y
	if rigging.jib_side != (1.0 if jib_clew_y > 0.0 else -1.0) and absf(jib_clew_y) > 0.05:
		_fail("active jib sheet side %f disagrees with clew y %f" % [rigging.jib_side, jib_clew_y])
		return

	var rebuilds = rigging.rebuild_count
	rigging.update_from_state()
	if rigging.rebuild_count != rebuilds:
		_fail("meshes rebuilt with nothing moved")
		return
	print("main sag %.3f -> %.3f m, jib %.3f -> %.3f m, lazy %.3f m, side %.0f -> %.0f, %d nodes" % [
		main_trimmed, rigging.main_sag_m, jib_trimmed, rigging.jib_sag_m, rigging.lazy_sag_m,
		side_trimmed, rigging.jib_side, hull_children.size()])
	print("PASS")
	quit(0)
