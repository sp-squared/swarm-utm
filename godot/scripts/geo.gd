class_name Geo
extends RefCounted
## Web Mercator (EPSG:3857) math and slippy-map tile keys.
##
## Mercator coordinates are kept in GDScript floats (64-bit). Do not store them
## in Vector2/Vector3, which are 32-bit and lose about a meter of precision at
## these magnitudes.

const EARTH_RADIUS := 6378137.0
const ORIGIN_SHIFT := PI * EARTH_RADIUS
const MAX_LAT := 85.05112878


static func lon_to_merc_x(lon: float) -> float:
	return lon * ORIGIN_SHIFT / 180.0


static func lat_to_merc_y(lat: float) -> float:
	var l := clampf(lat, -MAX_LAT, MAX_LAT)
	return log(tan((90.0 + l) * PI / 360.0)) * EARTH_RADIUS


static func merc_x_to_lon(mx: float) -> float:
	return mx / ORIGIN_SHIFT * 180.0


static func merc_y_to_lat(my: float) -> float:
	return rad_to_deg(2.0 * atan(exp(my / EARTH_RADIUS)) - PI / 2.0)


## Width of one tile at zoom z, in Mercator meters.
static func tile_size_merc(z: int) -> float:
	return 2.0 * ORIGIN_SHIFT / float(1 << z)


## Mercator x of a tile's west edge.
static func tile_west(z: int, x: int) -> float:
	return -ORIGIN_SHIFT + float(x) * tile_size_merc(z)


## Mercator y of a tile's north edge.
static func tile_north(z: int, y: int) -> float:
	return ORIGIN_SHIFT - float(y) * tile_size_merc(z)


static func merc_to_tile_x(mx: float, z: int) -> int:
	return clampi(int(floor((mx + ORIGIN_SHIFT) / tile_size_merc(z))), 0, (1 << z) - 1)


static func merc_to_tile_y(my: float, z: int) -> int:
	return clampi(int(floor((ORIGIN_SHIFT - my) / tile_size_merc(z))), 0, (1 << z) - 1)


# --- Tile keys: z, x, y packed into one int (z < 256, x and y < 2^24). ---

static func make_key(z: int, x: int, y: int) -> int:
	return (z << 48) | (x << 24) | y


static func key_z(key: int) -> int:
	return (key >> 48) & 0xFF


static func key_x(key: int) -> int:
	return (key >> 24) & 0xFFFFFF


static func key_y(key: int) -> int:
	return key & 0xFFFFFF


static func key_to_string(key: int) -> String:
	return "%d/%d/%d" % [key_z(key), key_x(key), key_y(key)]


static func parent_key(key: int) -> int:
	var z := key_z(key)
	if z == 0:
		return -1
	return make_key(z - 1, key_x(key) >> 1, key_y(key) >> 1)


static func child_keys(key: int) -> Array[int]:
	var z := key_z(key) + 1
	var x := key_x(key) * 2
	var y := key_y(key) * 2
	return [make_key(z, x, y), make_key(z, x + 1, y), make_key(z, x, y + 1), make_key(z, x + 1, y + 1)]


## True when `ancestor` contains `key` (or is the same tile).
static func is_ancestor_or_self(ancestor: int, key: int) -> bool:
	var dz := key_z(key) - key_z(ancestor)
	if dz < 0:
		return false
	return (key_x(key) >> dz) == key_x(ancestor) and (key_y(key) >> dz) == key_y(ancestor)


## Fills {z}, {x}, {y} in a URL template.
static func format_url(template: String, key: int) -> String:
	return template.replace("{z}", str(key_z(key))).replace("{x}", str(key_x(key))).replace("{y}", str(key_y(key)))


## The ancestor of `key` at zoom `src_z` (or `key` itself when src_z >= its zoom)
## and where `key` sits inside it: [src_key, u0, v0, span], with u east and
## v south in [0, 1]. Lets a deep tile be cut out of a coarser source tile
## ("overzoom"), for elevation and imagery alike.
static func ancestor_window(key: int, src_z: int) -> Array:
	var z := key_z(key)
	if src_z >= z:
		return [key, 0.0, 0.0, 1.0]
	var shift := z - maxi(src_z, 0)
	var sx := key_x(key) >> shift
	var sy := key_y(key) >> shift
	var span := 1.0 / float(1 << shift)
	var u0 := float(key_x(key) - (sx << shift)) * span
	var v0 := float(key_y(key) - (sy << shift)) * span
	return [make_key(z - shift, sx, sy), u0, v0, span]
