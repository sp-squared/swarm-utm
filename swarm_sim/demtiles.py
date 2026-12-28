"""Terrarium elevation tiles from 1 m DEMs (USGS 3DEP or any GeoTIFF), for the Godot viewer's detail source.

The viewer (godot/, docs/godot.md) streams 256 x 256 Terrarium PNGs on the Web Mercator (slippy-map) grid. AWS Terrain
Tiles stop at z15 (about 4 m per pixel, built from coarser data). This module samples 1 m DEMs onto the same grid at
z16-z18, so the viewer can draw street-level ground where you have lidar, and keep the AWS tiles everywhere else.

Pixel registration matches the viewer and AWS: pixel (i, j) of tile (z, x, y) is the value at the centre of that
pixel's Mercator square. Heights are whatever the DEM holds (3DEP: metres, NAVD88, the same as AWS over the US).

Only numpy is needed for the maths below; reading DEMs uses rasterio and pyproj (requirements-dem.txt), imported
lazily so the pure functions stay testable without them.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Iterator, Sequence

import numpy as np

EARTH_RADIUS = 6378137.0
ORIGIN_SHIFT = math.pi * EARTH_RADIUS
TILE_PX = 256

# USGS 3DEP 1 m DEM tiles over Redlands, CA (lidar: CA SoCal Wildfires B1 2018). Cloud-optimized GeoTIFFs on the
# public USGS bucket, read by range requests: only the area you ask for is downloaded. Public domain (USGS).
USGS_1M_BASE = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1m/Projects"
REDLANDS_1M = [
    f"{USGS_1M_BASE}/CA_SoCal_Wildfires_B1_2018/TIFF/USGS_one_meter_{t}_CA_SoCal_Wildfires_B1_2018.tif"
    for t in ("x47y377", "x47y378", "x48y377", "x48y378", "x49y377", "x49y378")
]
REDLANDS_CENTER = (34.0556, -117.1825)  # lat, lon (downtown, as in godot/terrain_config.cfg)


# --- Web Mercator / slippy-map maths ----------------------------------------------------------------------------

def lon_to_merc_x(lon: Any) -> Any:
    return np.asarray(lon, dtype=np.float64) * ORIGIN_SHIFT / 180.0


def lat_to_merc_y(lat: Any) -> Any:
    lat = np.clip(np.asarray(lat, dtype=np.float64), -85.05112878, 85.05112878)
    return np.log(np.tan((90.0 + lat) * np.pi / 360.0)) * EARTH_RADIUS


def merc_x_to_lon(mx: Any) -> Any:
    return np.asarray(mx, dtype=np.float64) / ORIGIN_SHIFT * 180.0


def merc_y_to_lat(my: Any) -> Any:
    return np.degrees(2.0 * np.arctan(np.exp(np.asarray(my, dtype=np.float64) / EARTH_RADIUS)) - np.pi / 2.0)


def tile_size_merc(z: int) -> float:
    return 2.0 * ORIGIN_SHIFT / float(1 << z)


def tile_bounds_merc(z: int, x: int, y: int) -> tuple[float, float, float, float]:
    """(west, south, east, north) in Mercator metres."""
    s = tile_size_merc(z)
    west = -ORIGIN_SHIFT + x * s
    north = ORIGIN_SHIFT - y * s
    return west, north - s, west + s, north


def tile_for_lonlat(lon: float, lat: float, z: int) -> tuple[int, int]:
    s = tile_size_merc(z)
    n = (1 << z) - 1
    tx = int(math.floor((float(lon_to_merc_x(lon)) + ORIGIN_SHIFT) / s))
    ty = int(math.floor((ORIGIN_SHIFT - float(lat_to_merc_y(lat))) / s))
    return min(max(tx, 0), n), min(max(ty, 0), n)


def tiles_in_bbox(bbox: Sequence[float], z: int) -> Iterator[tuple[int, int]]:
    """Tiles at zoom z touching bbox = (west, south, east, north) in degrees."""
    w, s, e, n = bbox
    x0, y0 = tile_for_lonlat(w, n, z)
    x1, y1 = tile_for_lonlat(e, s, z)
    for ty in range(y0, y1 + 1):
        for tx in range(x0, x1 + 1):
            yield tx, ty


def tile_extent(bbox: Sequence[float], z: int) -> tuple[float, float, float, float]:
    """(west, south, east, north) degrees of the outer edges of the zoom-z tiles touching bbox. Finer zooms tile this
    extent exactly, so a pyramid built over it has every child of every tile."""
    tiles = list(tiles_in_bbox(bbox, z))
    xs = [t[0] for t in tiles]
    ys = [t[1] for t in tiles]
    w, _, _, n = tile_bounds_merc(z, min(xs), min(ys))
    _, s, e, _ = tile_bounds_merc(z, max(xs), max(ys))
    return (float(merc_x_to_lon(w)), float(merc_y_to_lat(s)), float(merc_x_to_lon(e)), float(merc_y_to_lat(n)))


def shrink(bbox: Sequence[float], eps: float = 1e-6) -> tuple[float, float, float, float]:
    """bbox pulled in by eps degrees, so edges that sit on tile boundaries do not pick up the next tile."""
    w, s, e, n = bbox
    return w + eps, s + eps, e - eps, n - eps


def bbox_around(lat: float, lon: float, radius_m: float) -> tuple[float, float, float, float]:
    """(west, south, east, north) degrees of a square of +/- radius_m ground metres around a point."""
    dlat = radius_m / 111_320.0
    dlon = radius_m / (111_320.0 * math.cos(math.radians(lat)))
    return lon - dlon, lat - dlat, lon + dlon, lat + dlat


def pixel_centers_lonlat(z: int, x: int, y: int, size: int = TILE_PX) -> tuple[np.ndarray, np.ndarray]:
    """Lon and lat (degrees) of every pixel centre of a tile, as (size, size) arrays, row 0 = north."""
    w, _s, _e, n = tile_bounds_merc(z, x, y)
    step = tile_size_merc(z) / size
    offs = (np.arange(size, dtype=np.float64) + 0.5) * step
    mx = w + offs
    my = n - offs
    lon = np.broadcast_to(merc_x_to_lon(mx)[None, :], (size, size))
    lat = np.broadcast_to(merc_y_to_lat(my)[:, None], (size, size))
    return np.array(lon), np.array(lat)


def ground_metres_per_pixel(z: int, lat: float) -> float:
    return tile_size_merc(z) / TILE_PX * math.cos(math.radians(lat))


# --- Terrarium encoding ---------------------------------------------------------------------------------------

def encode_terrarium(h: np.ndarray) -> np.ndarray:
    """Heights (m) -> uint8 RGB (..., 3). h = R*256 + G + B/256 - 32768, so the step is 1/256 m."""
    v = np.clip(np.asarray(h, dtype=np.float64) + 32768.0, 0.0, 65535.996)
    q = np.round(v * 256.0).astype(np.int64)  # 1/256 m units
    r = (q >> 16) & 0xFF
    g = (q >> 8) & 0xFF
    b = q & 0xFF
    return np.stack([r, g, b], axis=-1).astype(np.uint8)


def decode_terrarium(rgb: np.ndarray) -> np.ndarray:
    a = np.asarray(rgb, dtype=np.float64)
    return a[..., 0] * 256.0 + a[..., 1] + a[..., 2] / 256.0 - 32768.0


# --- Sampling ------------------------------------------------------------------------------------------------

@dataclass
class Grid:
    """A north-up raster window: data[row, col], value at pixel centres; x0, y0 = outer corner of pixel (0, 0)."""
    data: np.ndarray  # float32/64, NaN = no data
    x0: float  # west edge (CRS units)
    y0: float  # north edge
    dx: float  # pixel width (> 0)
    dy: float  # pixel height (> 0; rows go south)


def sample_bilinear(grid: Grid, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Bilinear sample at CRS points. NaN where any of the 4 neighbours is NaN or the point is off the grid."""
    rows, cols = grid.data.shape
    fc = (np.asarray(xs, dtype=np.float64) - grid.x0) / grid.dx - 0.5
    fr = (grid.y0 - np.asarray(ys, dtype=np.float64)) / grid.dy - 0.5
    inside = (fc >= 0.0) & (fr >= 0.0) & (fc <= cols - 1) & (fr <= rows - 1)
    c0 = np.clip(np.floor(fc).astype(np.int64), 0, max(cols - 2, 0))
    r0 = np.clip(np.floor(fr).astype(np.int64), 0, max(rows - 2, 0))
    c1 = np.minimum(c0 + 1, cols - 1)
    r1 = np.minimum(r0 + 1, rows - 1)
    tx = np.clip(fc - c0, 0.0, 1.0)
    ty = np.clip(fr - r0, 0.0, 1.0)
    d = grid.data
    top = d[r0, c0] * (1.0 - tx) + d[r0, c1] * tx
    bot = d[r1, c0] * (1.0 - tx) + d[r1, c1] * tx
    out = top * (1.0 - ty) + bot * ty
    return np.where(inside, out, np.nan)


def fill_from(dst: np.ndarray, src: np.ndarray) -> np.ndarray:
    """Where dst is NaN, take src."""
    return np.where(np.isnan(dst), src, dst)


# --- Reading DEMs --------------------------------------------------------------------------------------------

def _gdal_env() -> dict[str, Any]:
    import os
    env: dict[str, Any] = {"GDAL_DISABLE_READDIR_ON_OPEN": "EMPTY_DIR", "GDAL_HTTP_MULTIRANGE": "YES",
                           "GDAL_HTTP_MERGE_CONSECUTIVE_RANGES": "YES", "GDAL_CACHEMAX": 512}
    for var in ("CURL_CA_BUNDLE", "SSL_CERT_FILE", "REQUESTS_CA_BUNDLE"):
        if os.environ.get(var):
            env["CURL_CA_BUNDLE"] = os.environ[var]
            break
    return env


def _open_path(src: str) -> str:
    return "/vsicurl/" + src if src.startswith(("http://", "https://")) else src


@dataclass
class DemMosaic:
    """1 m DEM windows covering an area, in the DEMs' own CRS (all inputs must share it, as 3DEP tiles in one UTM
    zone do). Built once, then sampled for every output tile."""
    grids: list[Grid]
    crs: Any
    sources: list[str] = field(default_factory=list)

    @classmethod
    def read(cls, srcs: Iterable[str], bbox: Sequence[float], margin_m: float = 20.0) -> "DemMosaic":
        import rasterio
        from rasterio.warp import transform_bounds
        from rasterio.windows import from_bounds

        grids: list[Grid] = []
        used: list[str] = []
        crs = None
        with rasterio.Env(**_gdal_env()):
            for src in srcs:
                with rasterio.open(_open_path(src)) as ds:
                    if crs is None:
                        crs = ds.crs
                    elif ds.crs != crs:
                        raise ValueError(f"{src}: CRS {ds.crs} differs from the first DEM's {crs}")
                    l, b, r, t = transform_bounds("EPSG:4326", ds.crs, *bbox, densify_pts=21)
                    l, b, r, t = l - margin_m, b - margin_m, r + margin_m, t + margin_m
                    il, ib = max(l, ds.bounds.left), max(b, ds.bounds.bottom)
                    ir, it = min(r, ds.bounds.right), min(t, ds.bounds.top)
                    if il >= ir or ib >= it:
                        continue  # this DEM does not touch the area
                    win = from_bounds(il, ib, ir, it, ds.transform).round_offsets().round_lengths()
                    data = ds.read(1, window=win, masked=True).astype(np.float64).filled(np.nan)
                    tr = ds.window_transform(win)
                    if tr.b != 0.0 or tr.d != 0.0 or tr.e >= 0.0:
                        raise ValueError(f"{src}: only north-up DEMs are supported")
                    nodata = ds.nodata
                    if nodata is not None and not math.isnan(nodata):
                        data[np.isclose(data, nodata)] = np.nan
                    data[(data < -1000.0) | (data > 9000.0)] = np.nan  # stray fill values
                    grids.append(Grid(data, tr.c, tr.f, tr.a, -tr.e))
                    used.append(src)
        if crs is None or not grids:
            raise ValueError("none of the DEMs cover the requested area")
        return cls(grids, crs, used)

    def sample_lonlat(self, lon: np.ndarray, lat: np.ndarray) -> np.ndarray:
        from pyproj import Transformer
        tf = Transformer.from_crs("EPSG:4326", self.crs, always_xy=True)
        xs, ys = tf.transform(lon, lat)
        out = np.full(np.shape(lon), np.nan)
        for g in self.grids:
            out = fill_from(out, sample_bilinear(g, np.asarray(xs), np.asarray(ys)))
        return out


# --- Tile pyramid --------------------------------------------------------------------------------------------

@dataclass
class BuildReport:
    written: int = 0
    skipped_partial: int = 0
    by_zoom: dict[int, int] = field(default_factory=dict)
    h_min: float = math.inf
    h_max: float = -math.inf


def tile_heights(sampler: Any, z: int, x: int, y: int) -> np.ndarray:
    lon, lat = pixel_centers_lonlat(z, x, y)
    return np.asarray(sampler(lon, lat), dtype=np.float64)


def build_pyramid(sampler: Any, bbox: Sequence[float], zooms: Iterable[int], out_dir: Path,
                  min_valid: float = 1.0, log: Any = None) -> BuildReport:
    """Writes out_dir/{z}/{x}/{y}.png for every tile touching bbox. sampler(lon, lat) -> heights (NaN = no data).

    A tile with less than min_valid of its pixels covered is skipped, so the viewer falls back to its base terrain
    there. Partly covered tiles above min_valid have their holes filled with the mean of the covered pixels.
    """
    from PIL import Image

    rep = BuildReport()
    for z in zooms:
        tiles = list(tiles_in_bbox(bbox, z))
        for i, (x, y) in enumerate(tiles):
            h = tile_heights(sampler, z, x, y)
            valid = ~np.isnan(h)
            frac = float(valid.mean())
            if frac < min_valid or frac == 0.0:
                rep.skipped_partial += 1
                continue
            if frac < 1.0:
                h = np.where(valid, h, float(np.nanmean(h)))
            rep.h_min = min(rep.h_min, float(h.min()))
            rep.h_max = max(rep.h_max, float(h.max()))
            path = out_dir / str(z) / str(x) / f"{y}.png"
            path.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(encode_terrarium(h), "RGB").save(path, optimize=False, compress_level=6)
            rep.written += 1
            rep.by_zoom[z] = rep.by_zoom.get(z, 0) + 1
            if log is not None and (i + 1) % 64 == 0:
                log(f"  z{z}: {i + 1}/{len(tiles)}")
    return rep


def write_metadata(out_dir: Path, bbox: Sequence[float], zooms: Sequence[int], sources: Sequence[str],
                   rep: BuildReport, attribution: str) -> Path:
    """tiles.json beside the tiles: the viewer reads bounds and zooms from it (godot/terrain_config.cfg [detail])."""
    meta = {
        "format": "terrarium",
        "tile_size": TILE_PX,
        "minzoom": min(zooms),
        "maxzoom": max(zooms),
        "bounds": [float(v) for v in bbox],
        "tiles": rep.written,
        "tiles_by_zoom": {str(k): v for k, v in sorted(rep.by_zoom.items())},
        "height_range_m": [round(rep.h_min, 2), round(rep.h_max, 2)] if rep.written else None,
        "sources": list(sources),
        "attribution": attribution,
    }
    path = out_dir / "tiles.json"
    path.write_text(json.dumps(meta, indent=2) + "\n")
    return path
