class_name GeoFrame
extends RefCounted
## Local scene frame centered on a lat/lon.
##
## Godot axes: +X = east, +Y = up, -Z = north. One unit = one ground meter
## (Mercator meters scaled by cos(center latitude)). The scale is exact at the
## center and off by under 0.5% across a 40 km area at mid latitudes, which is
## fine for a city-scale twin. Swap in a proper ENU/ECEF frame for larger areas.

var center_lat: float
var center_lon: float
var center_mx: float
var center_my: float
## Ground meters per Mercator meter at the center.
var scale: float


func _init(lat: float, lon: float) -> void:
	center_lat = lat
	center_lon = lon
	center_mx = Geo.lon_to_merc_x(lon)
	center_my = Geo.lat_to_merc_y(lat)
	scale = cos(deg_to_rad(lat))


func merc_to_local(mx: float, my: float, height: float = 0.0) -> Vector3:
	return Vector3((mx - center_mx) * scale, height, -(my - center_my) * scale)


func local_to_merc_x(p: Vector3) -> float:
	return p.x / scale + center_mx


func local_to_merc_y(p: Vector3) -> float:
	return -p.z / scale + center_my


func lonlat_to_local(lon: float, lat: float, height: float = 0.0) -> Vector3:
	return merc_to_local(Geo.lon_to_merc_x(lon), Geo.lat_to_merc_y(lat), height)


## Returns [lon, lat] in degrees for a local position.
func local_to_lonlat(p: Vector3) -> PackedFloat64Array:
	return PackedFloat64Array([Geo.merc_x_to_lon(local_to_merc_x(p)), Geo.merc_y_to_lat(local_to_merc_y(p))])


## Tile footprint size in local (ground) meters.
func tile_ground_size(z: int) -> float:
	return Geo.tile_size_merc(z) * scale


## Local position of a tile's north-west corner (y = 0).
func tile_origin_local(key: int) -> Vector3:
	var z := Geo.key_z(key)
	return merc_to_local(Geo.tile_west(z, Geo.key_x(key)), Geo.tile_north(z, Geo.key_y(key)))
