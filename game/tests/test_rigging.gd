extends SceneTree


func _fail(message: String) -> void:
	printerr("FAIL: " + message)
	quit(1)


func _max_x(node: MeshInstance3D) -> float:
	var vertices: PackedVector3Array = node.mesh.surface_get_arrays(0)[Mesh.ARRAY_VERTEX]
	var best := -INF
	for v in vertices:
		best = maxf(best, v.x)
	return best


func _initialize() -> void:
	var packed: PackedScene = load("res://scenes/boat.tscn")
	if packed == null:
		_fail("cannot load boat.tscn")
		return
	var boat = packed.instantiate()
	root.add_child(boat)
	await process_frame
	var visual: BoatVisual = boat.get_node("Visual")
	var rigging = visual.get_node("Rigging")
	if not visual.is_built():
		_fail("visual not built: " + visual.last_error)
		return

	boat.backstay = 0.0
	rigging.update_from_state()
	if not rigging.is_built():
		_fail("rigging not built: " + rigging.last_error)
		return
	var bend_slack = rigging.mast_bend_m
	var sag_slack = rigging.forestay_sag_m
	var mast_x_slack := _max_x(rigging.get_node("../HullFrame/BentMast"))

	boat.backstay = 1.0
	rigging.update_from_state()
	var bend_tight = rigging.mast_bend_m
	var sag_tight = rigging.forestay_sag_m
	var mast_x_tight := _max_x(rigging.get_node("../HullFrame/BentMast"))

	if bend_slack != 0.0 or bend_tight <= 0.01:
		_fail("mast bend %f slack, %f tight" % [bend_slack, bend_tight])
		return
	if sag_tight >= sag_slack:
		_fail("forestay sag %f tight is not below %f slack" % [sag_tight, sag_slack])
		return
	if mast_x_tight <= mast_x_slack + 0.5 * bend_tight:
		_fail("mast mesh did not bend: max x %f slack, %f tight" % [mast_x_slack, mast_x_tight])
		return

	var rebuilds = rigging.rebuild_count
	rigging.update_from_state()
	if rigging.rebuild_count != rebuilds:
		_fail("meshes rebuilt with the backstay unchanged")
		return
	print("bend %.3f -> %.3f m, sag %.3f -> %.3f m" % [bend_slack, bend_tight, sag_slack, sag_tight])
	print("PASS")
	quit(0)
