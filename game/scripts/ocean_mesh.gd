class_name OceanMesh
extends RefCounted

## A clipmap grid for the ocean surface: a square of (2 half_cells)^2 cells of side cell_m, then
## rings each twice the extent and cell of the one inside it. Vertex positions are relative to
## the view centre; UV holds (cell side, the level's outer half extent) in metres, which the
## surface shader uses to snap each level to its own world lattice and to morph a level's outer
## band onto the next level's lattice, so neighbouring levels share their boundary vertices.


## Builds the grid; half_cells must be even so each ring's hole lands on its own lattice.
static func build(cell_m: float, half_cells: int, levels: int) -> ArrayMesh:
	assert(half_cells > 0 and half_cells % 2 == 0 and levels > 0)
	var vertices := PackedVector3Array()
	var normals := PackedVector3Array()
	var uvs := PackedVector2Array()
	var indices := PackedInt32Array()
	var side := 2 * half_cells
	var hole_lo := half_cells / 2
	var hole_hi := hole_lo + half_cells
	for level in levels:
		var cell := cell_m * pow(2.0, level)
		var extent := cell * half_cells
		var base := vertices.size()
		for j in side + 1:
			for i in side + 1:
				vertices.append(Vector3((i - half_cells) * cell, 0.0, (j - half_cells) * cell))
				normals.append(Vector3.UP)
				uvs.append(Vector2(cell, extent))
		for j in side:
			for i in side:
				if level > 0 and i >= hole_lo and i < hole_hi and j >= hole_lo and j < hole_hi:
					continue
				var a := base + j * (side + 1) + i
				var b := a + 1
				var c := a + side + 1
				var d := c + 1
				indices.append_array([a, b, c, b, d, c])
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = vertices
	arrays[Mesh.ARRAY_NORMAL] = normals
	arrays[Mesh.ARRAY_TEX_UV] = uvs
	arrays[Mesh.ARRAY_INDEX] = indices
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	return mesh


## Half extent in metres of the outermost level.
static func outer_extent(cell_m: float, half_cells: int, levels: int) -> float:
	return cell_m * pow(2.0, levels - 1) * half_cells
