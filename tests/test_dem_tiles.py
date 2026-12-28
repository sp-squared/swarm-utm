"""1 m DEM -> Terrarium tiles for the Godot viewer (swarm_sim/demtiles.py, scripts/build_dem_tiles.py).

The maths runs everywhere; the GeoTIFF end-to-end test is skipped without rasterio and pyproj
(pip install -r requirements-dem.txt). Nothing here touches the network.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim import demtiles as D  # noqa: E402


def test_tile_math_matches_the_viewer():
    # Same tile as godot/tests/run_tests.gd: downtown Redlands is 5717/13083 at z15.
    assert D.tile_for_lonlat(-117.1825, 34.0556, 15) == (5717, 13083)
    w, s, e, n = D.tile_bounds_merc(15, 5717, 13083)
    assert w < float(D.lon_to_merc_x(-117.1825)) < e and s < float(D.lat_to_merc_y(34.0556)) < n
    assert math.isclose(D.ground_metres_per_pixel(17, 34.0556), 0.99, abs_tol=0.01)
    lon, lat = D.pixel_centers_lonlat(17, 22870, 52335)
    assert lon.shape == (256, 256) and lon[0, 0] < lon[0, 1] and lat[0, 0] > lat[1, 0]  # row 0 north, col 0 west


def test_extent_tiles_every_zoom_exactly():
    bbox = D.bbox_around(34.0556, -117.1825, 700.0)
    ext = D.tile_extent(D.shrink(bbox), 16)
    t16 = list(D.tiles_in_bbox(D.shrink(ext), 16))
    t17 = list(D.tiles_in_bbox(D.shrink(ext), 17))
    assert len(t17) == 4 * len(t16)  # every z16 tile has its four children
    assert {(x // 2, y // 2) for x, y in t17} == set(t16)


def test_terrarium_round_trip():
    h = np.array([-432.5, 0.0, 412.25, 3505.75, 8848.0, 387.123])
    back = D.decode_terrarium(D.encode_terrarium(h))
    assert np.all(np.abs(back - h) <= 0.5 / 256 + 1e-9)
    assert tuple(D.encode_terrarium(np.array(0.0))) == (128, 0, 0)


def test_bilinear_sampling_and_nodata():
    data = np.add.outer(np.arange(5.0) * 10.0, np.arange(4.0))  # value = 10*row + col
    g = D.Grid(data, x0=100.0, y0=50.0, dx=1.0, dy=1.0)
    # Pixel centres sit half a pixel in: (100.5, 49.5) is row 0 col 0.
    v = D.sample_bilinear(g, np.array([100.5, 101.0, 102.5]), np.array([49.5, 48.0, 47.5]))
    assert np.allclose(v, [0.0, 15.5, 22.0])
    assert np.isnan(D.sample_bilinear(g, np.array([99.0]), np.array([49.0]))[0])  # off the grid
    data[2, 2] = np.nan
    assert np.isnan(D.sample_bilinear(g, np.array([102.0]), np.array([47.0]))[0])  # touches a hole


def test_pyramid_skips_uncovered_tiles(tmp_path):
    bbox = D.tile_extent(D.shrink(D.bbox_around(34.0556, -117.1825, 300.0)), 16)
    west_half = (bbox[0] + bbox[2]) / 2

    def sampler(lon, lat):  # covers only the western half
        return np.where(lon < west_half, 400.0 + 0.0 * lat, np.nan)

    rep = D.build_pyramid(sampler, D.shrink(bbox), [16, 17], tmp_path, min_valid=0.98)
    assert rep.written > 0 and rep.skipped_partial > 0
    meta = json.loads(D.write_metadata(tmp_path, bbox, [16, 17], ["x"], rep, "test").read_text())
    assert meta["minzoom"] == 16 and meta["maxzoom"] == 17 and meta["tiles"] == rep.written


def test_geotiff_to_tiles_end_to_end(tmp_path):
    rasterio = pytest.importorskip("rasterio")
    pytest.importorskip("pyproj")
    from PIL import Image
    from rasterio.transform import from_origin

    # A 1 m UTM 11N DEM over downtown Redlands holding a known plane.
    e0, n0, size = 482_000.0, 3_770_000.0, 3000
    cols = e0 + 0.5 + np.arange(size)
    rows = n0 - 0.5 - np.arange(size)
    plane = 400.0 + 0.01 * (cols[None, :] - e0) + 0.02 * (rows[:, None] - (n0 - size))
    dem = tmp_path / "dem.tif"
    with rasterio.open(dem, "w", driver="GTiff", width=size, height=size, count=1, dtype="float32",
                       crs="EPSG:26911", transform=from_origin(e0, n0, 1.0, 1.0), nodata=-9999.0) as ds:
        ds.write(plane.astype(np.float32), 1)

    bbox = D.tile_extent(D.shrink(D.bbox_around(34.0556, -117.1825, 200.0)), 16)
    mosaic = D.DemMosaic.read([str(dem)], bbox)
    out = tmp_path / "tiles"
    rep = D.build_pyramid(mosaic.sample_lonlat, D.shrink(bbox), [16, 17], out)
    assert rep.skipped_partial == 0 and rep.by_zoom[17] == 4 * rep.by_zoom[16]

    from pyproj import Transformer
    tf = Transformer.from_crs("EPSG:4326", "EPSG:26911", always_xy=True)
    worst = 0.0
    for z, x, y in [(17, *D.tile_for_lonlat(-117.1825, 34.0556, 17)), (16, *D.tile_for_lonlat(-117.1825, 34.0556, 16))]:
        h = D.decode_terrarium(np.array(Image.open(out / str(z) / str(x) / f"{y}.png").convert("RGB")))
        lon, lat = D.pixel_centers_lonlat(z, x, y)
        e, n = tf.transform(lon, lat)
        expect = 400.0 + 0.01 * (np.asarray(e) - e0) + 0.02 * (np.asarray(n) - (n0 - size))
        worst = max(worst, float(np.abs(h - expect).max()))
    assert worst < 0.01  # bilinear is exact on a plane; the rest is Terrarium's 1/256 m step
