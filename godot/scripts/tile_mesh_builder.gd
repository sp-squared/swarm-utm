class_name TileMeshBuilder
extends RefCounted
## Decodes elevation tiles and builds terrain mesh arrays.
## Everything here is static and thread-safe, so it runs on worker threads.

const ENCODING_TERRARIUM := 0 ## h = R*256 + G + B/256 - 32768
const ENCODING_TERRAIN_RGB := 1 ## h = -10000 + (R*65536 + G*256 + B) * 0.1


static func decode_height(r: int, g: int, b: int, encoding: int) -> float:
	if encoding == ENCODING_TERRAIN_RGB:
		return -10000.0 + float(r * 65536 + g * 256 + b) * 0.1
	return float(r) * 256.0 + float(g) + float(b) / 256.0 - 32768.0


## Inverse of the Terrarium decoding (used by tests and synthetic tiles).
## Returns [r, g, b] bytes.
static func encode_terrarium(height: float) -> PackedInt32Array:
	var v := height + 32768.0
	var r := int(floor(v / 256.0))
	var g := int(floor(v)) % 256
	var b := int(floor((v - floor(v)) * 256.0))
	return PackedInt32Array([r, g, b])


## Decodes PNG/JPEG/WebP bytes by sniffing the header. Returns null on failure.
static func decode_image(bytes: PackedByteArray) -> Image:
	if bytes.size() < 12:
		return null
	var img := Image.new()
	var err := ERR_FILE_UNRECOGNIZED
	if bytes[0] == 0x89 and bytes[1] == 0x50:
		err = img.load_png_from_buffer(bytes)
	elif bytes[0] == 0xFF and bytes[1] == 0xD8:
		err = img.load_jpg_from_buffer(bytes)
	elif bytes[0] == 0x52 and bytes[1] == 0x49 and bytes[8] == 0x57:
		err = img.load_webp_from_buffer(bytes)
	if err != OK:
		return null
	return img


## Builds a terrain tile from an elevation image.
##
## The mesh origin is the tile's north-west corner: x goes east, z goes south,
## y is elevation in meters times `exaggeration`. Returns a Dictionary with
## mesh arrays (vertices, normals, uvs, indices), the height grid used for
## ground queries (heights, n), and h_min / h_max in real meters.
##
## u0, v0, span select a square part of the image (u east, v south, as
## fractions of its width): a z19 tile built from its z17 ancestor uses a
## quarter of a quarter of it. The default is the whole image.
static func build_from_image(img: Image, encoding: int, segments: int, ground_size: float,
		exaggeration: float, u0: float = 0.0, v0: float = 0.0, span: float = 1.0) -> Dictionary:
	if img.get_format() != Image.FORMAT_RGB8 and img.get_format() != Image.FORMAT_RGBA8:
		img.convert(Image.FORMAT_RGB8)
	var bpp := 3 if img.get_format() == Image.FORMAT_RGB8 else 4
	return build_from_bytes(img.get_data(), img.get_width(), img.get_height(), bpp, encoding,
			segments, ground_size, exaggeration, u0, v0, span)


static func build_from_bytes(data: PackedByteArray, w: int, h: int, bpp: int, encoding: int,
		segments: int, ground_size: float, exaggeration: float, u0: float = 0.0, v0: float = 0.0,
		span: float = 1.0) -> Dictionary:
	var n := segments + 1
	var heights := PackedFloat32Array()
	heights.resize(n * n)
	var h_min := INF
	var h_max := -INF

	# Sample the image at each grid vertex with bilinear filtering. Pixel
	# centers sit at (p + 0.5) / size, so edges clamp to the outer pixels.
	for j in n:
		var py := clampf((v0 + float(j) / segments * span) * h - 0.5, 0.0, h - 1.0)
		var y0 := int(py)
		var y1 := mini(y0 + 1, h - 1)
		var fy := py - y0
		for i in n:
			var px := clampf((u0 + float(i) / segments * span) * w - 0.5, 0.0, w - 1.0)
			var x0 := int(px)
			var x1 := mini(x0 + 1, w - 1)
			var fx := px - x0
			var o00 := (y0 * w + x0) * bpp
			var o10 := (y0 * w + x1) * bpp
			var o01 := (y1 * w + x0) * bpp
			var o11 := (y1 * w + x1) * bpp
			var h00 := decode_height(data[o00], data[o00 + 1], data[o00 + 2], encoding)
			var h10 := decode_height(data[o10], data[o10 + 1], data[o10 + 2], encoding)
			var h01 := decode_height(data[o01], data[o01 + 1], data[o01 + 2], encoding)
			var h11 := decode_height(data[o11], data[o11 + 1], data[o11 + 2], encoding)
			var v := lerpf(lerpf(h00, h10, fx), lerpf(h01, h11, fx), fy)
			heights[j * n + i] = v
			h_min = minf(h_min, v)
			h_max = maxf(h_max, v)

	var step := ground_size / segments
	# Skirts hang below every edge to hide cracks between tiles of different
	# zoom levels.
	var skirt_depth := maxf(ground_size * 0.02, 5.0) + (h_max - h_min) * 0.05
	var edge_count := 4 * n
	var vertices := PackedVector3Array()
	var normals := PackedVector3Array()
	var uvs := PackedVector2Array()
	vertices.resize(n * n + edge_count)
	normals.resize(n * n + edge_count)
	uvs.resize(n * n + edge_count)

	for j in n:
		for i in n:
			var idx := j * n + i
			var hv := heights[idx] * exaggeration
			vertices[idx] = Vector3(i * step, hv, j * step)
			var il := maxi(i - 1, 0)
			var ir := mini(i + 1, segments)
			var jt := maxi(j - 1, 0)
			var jb := mini(j + 1, segments)
			var dhdx := (heights[j * n + ir] - heights[j * n + il]) * exaggeration / (float(ir - il) * step)
			var dhdz := (heights[jb * n + i] - heights[jt * n + i]) * exaggeration / (float(jb - jt) * step)
			normals[idx] = Vector3(-dhdx, 1.0, -dhdz).normalized()
			uvs[idx] = Vector2(float(i) / segments, float(j) / segments)

	var indices := PackedInt32Array()
	indices.resize(segments * segments * 6 + 4 * segments * 6)
	var t := 0
	for j in segments:
		for i in segments:
			var a := j * n + i
			var b := a + 1
			var c := a + n
			var d := c + 1
			# Clockwise when seen from above, which is Godot's front face.
			indices[t] = a
			indices[t + 1] = b
			indices[t + 2] = c
			indices[t + 3] = b
			indices[t + 4] = d
			indices[t + 5] = c
			t += 6

	# Skirts: north, south, west, east edges.
	var base := n * n
	var edges: Array[PackedInt32Array] = []
	for e in 4:
		var edge := PackedInt32Array()
		edge.resize(n)
		for k in n:
			match e:
				0: edge[k] = k
				1: edge[k] = segments * n + k
				2: edge[k] = k * n
				3: edge[k] = k * n + segments
		edges.append(edge)
	for e in 4:
		var edge := edges[e]
		var first := base + e * n
		for k in n:
			var top := edge[k]
			vertices[first + k] = vertices[top] - Vector3(0.0, skirt_depth, 0.0)
			normals[first + k] = normals[top]
			uvs[first + k] = uvs[top]
		for k in segments:
			indices[t] = edge[k]
			indices[t + 1] = edge[k + 1]
			indices[t + 2] = first + k
			indices[t + 3] = edge[k + 1]
			indices[t + 4] = first + k + 1
			indices[t + 5] = first + k
			t += 6

	return {
		"vertices": vertices,
		"normals": normals,
		"uvs": uvs,
		"indices": indices,
		"heights": heights,
		"n": n,
		"h_min": h_min,
		"h_max": h_max,
	}


static func to_array_mesh(result: Dictionary) -> ArrayMesh:
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = result["vertices"]
	arrays[Mesh.ARRAY_NORMAL] = result["normals"]
	arrays[Mesh.ARRAY_TEX_UV] = result["uvs"]
	arrays[Mesh.ARRAY_INDEX] = result["indices"]
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	return mesh


## Bilinear height (meters) at fractional grid position u, v in [0, 1]
## (u east, v south) from a heights grid built above.
static func sample_grid(heights: PackedFloat32Array, n: int, u: float, v: float) -> float:
	var gx := clampf(u, 0.0, 1.0) * (n - 1)
	var gy := clampf(v, 0.0, 1.0) * (n - 1)
	var x0 := mini(int(gx), n - 2)
	var y0 := mini(int(gy), n - 2)
	var fx := gx - x0
	var fy := gy - y0
	var a := lerpf(heights[y0 * n + x0], heights[y0 * n + x0 + 1], fx)
	var b := lerpf(heights[(y0 + 1) * n + x0], heights[(y0 + 1) * n + x0 + 1], fx)
	return lerpf(a, b, fy)
