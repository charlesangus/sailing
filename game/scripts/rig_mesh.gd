extends RefCounted
## Mesh and data helpers shared by the rigging scripts.


## The arrays of one surface of constant-radius tubes along each polyline.
static func tube_arrays(polylines: Array, radius: float, sides: int) -> Array:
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
			for k in sides:
				var angle := TAU * k / sides
				var normal := u * cos(angle) + v * sin(angle)
				vertices.append(points[i] + normal * radius)
				normals.append(normal)
		for i in points.size() - 1:
			for k in sides:
				var k2 := (k + 1) % sides
				var p00 := ring_start + i * sides + k
				var p01 := ring_start + i * sides + k2
				var p10 := ring_start + (i + 1) * sides + k
				var p11 := ring_start + (i + 1) * sides + k2
				indices.append_array(PackedInt32Array([p00, p10, p01, p01, p10, p11]))
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = vertices
	arrays[Mesh.ARRAY_NORMAL] = normals
	arrays[Mesh.ARRAY_INDEX] = indices
	return arrays


static func tube_mesh(polylines: Array, radius: float, sides: int) -> ArrayMesh:
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, tube_arrays(polylines, radius, sides))
	return mesh


static func material(colour: Color, roughness: float) -> StandardMaterial3D:
	var result := StandardMaterial3D.new()
	result.albedo_color = colour
	result.roughness = roughness
	result.cull_mode = BaseMaterial3D.CULL_DISABLED
	return result


static func vec3(values: Array) -> Vector3:
	return Vector3(float(values[0]), float(values[1]), float(values[2]))


## The file's JSON object, or an empty Dictionary if it cannot be opened or is not an object.
static func read_json(path: String) -> Dictionary:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		return {}
	var parsed = JSON.parse_string(file.get_as_text())
	return parsed if typeof(parsed) == TYPE_DICTIONARY else {}
