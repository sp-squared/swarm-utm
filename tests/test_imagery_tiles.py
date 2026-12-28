"""NAIP / world photo -> imagery tiles for the Godot viewer (swarm_sim/imagerytiles.py, scripts/build_naip_tiles.py).

Nothing here touches the network: the image service is replaced by a function that paints a gradient over Web
Mercator, so registration can be checked pixel by pixel.
"""
import io
import json
import subprocess
import sys
import urllib.parse
from pathlib import Path

import numpy as np
import pytest

PIL = pytest.importorskip("PIL")
from PIL import Image  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim import demtiles as D  # noqa: E402
from swarm_sim import imagerytiles as I  # noqa: E402

AREA = D.bbox_around(34.0556, -117.1825, 300.0)


def area_merc(bbox):
    w, s, e, n = bbox
    return (float(D.lon_to_merc_x(w)), float(D.lat_to_merc_y(s)), float(D.lon_to_merc_x(e)),
            float(D.lat_to_merc_y(n)))


class FakeService:
    """exportImage stand-in: red grows east, green grows south over `paint` (Mercator box); transparent outside
    `cover` (a Mercator box) to mimic the service's edge of coverage. `fail` services raise."""

    def __init__(self, paint, cover=None, fail=()):
        self.paint, self.cover, self.fail = paint, cover, set(fail)
        self.calls: list[str] = []

    def __call__(self, url: str) -> bytes:
        self.calls.append(url)
        svc = url.split("/services/")[1].split("/")[0]
        if svc in self.fail:
            raise OSError(f"{svc}: HTTP Error 504: Gateway Time-out")
        q = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
        assert q["bboxSR"] == ["3857"] and q["imageSR"] == ["3857"] and q["f"] == ["image"]
        w, s, e, n = (float(v) for v in q["bbox"][0].split(","))
        px = int(q["size"][0].split(",")[0])
        step = (e - w) / px
        mx = w + (np.arange(px) + 0.5) * step
        my = n - (np.arange(px) + 0.5) * step
        W, S, E, N = self.paint
        img = np.zeros((px, px, 4), np.uint8)
        img[..., 0] = np.clip(255 * (mx[None, :] - W) / (E - W), 1, 254)
        img[..., 1] = np.clip(255 * (N - my[:, None]) / (N - S), 1, 254)
        img[..., 2] = 128
        img[..., 3] = 255
        if self.cover:
            cw, cs, ce, cn = self.cover
            out = (mx[None, :] < cw) | (mx[None, :] > ce) | (my[:, None] < cs) | (my[:, None] > cn)
            img[out] = 0
        buf = io.BytesIO()
        Image.fromarray(img, "RGBA").save(buf, "PNG")
        return buf.getvalue()


def expected_rgb(paint, z, x, y, row, col):
    w, _, _, n = D.tile_bounds_merc(z, x, y)
    step = D.tile_size_merc(z) / 256
    mx, my = w + (col + 0.5) * step, n - (row + 0.5) * step
    W, S, E, N = paint
    return np.clip([255 * (mx - W) / (E - W), 255 * (N - my) / (N - S)], 1, 254)


def read(path):
    return np.asarray(Image.open(path).convert("RGB")).astype(int)


def test_export_url_asks_for_web_mercator():
    url = I.export_url("USGSNAIPPlus", (1.0, 2.0, 3.0, 4.0), 2048)
    q = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
    assert url.startswith("https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPPlus/ImageServer/exportImage?")
    assert q["bbox"] == ["1.000,2.000,3.000,4.000"] and q["size"] == ["2048,2048"]
    assert q["bboxSR"] == ["3857"] and q["imageSR"] == ["3857"] and q["format"] == ["png"]


def test_blocks_group_tiles():
    tiles = [(x, y) for x in range(14, 20) for y in range(5, 9)]
    bl = I.blocks(tiles, 4)
    assert [(bx, by) for bx, by, _ in bl] == [(12, 4), (12, 8), (16, 4), (16, 8)]
    assert sum(len(ts) for _, _, ts in bl) == len(tiles)
    w, s, e, n = I.block_bounds_merc(18, 12, 4, 4)
    assert (w, n) == D.tile_bounds_merc(18, 12, 4)[0::3] and np.isclose(e - w, 4 * D.tile_size_merc(18))


def test_service_tiles_are_registered_and_resume(tmp_path):
    paint = area_merc(AREA)
    fake = FakeService(paint, fail={"USGSNAIPPlus"})
    area = D.shrink(D.tile_extent(D.shrink(AREA), 16))
    rep = I.build_from_service(area, 18, tmp_path, per=4, fetch=fake, log=lambda *_: None)
    tiles = list(D.tiles_in_bbox(area, 18))
    assert rep.written == len(tiles) and not rep.failed_blocks
    assert any("USGSNAIPImagery" in c for c in fake.calls)  # fell back to the second service
    x, y = tiles[len(tiles) // 2]
    got = read(I.tile_path(tmp_path, 18, x, y))
    for row, col in [(5, 7), (128, 128), (250, 3)]:
        assert np.all(np.abs(got[row, col, :2] - expected_rgb(paint, 18, x, y, row, col)) <= 6)
    n_calls = len(fake.calls)
    again = I.build_from_service(area, 18, tmp_path, per=4, fetch=fake, log=lambda *_: None)
    assert again.written == 0 and again.kept == len(tiles) and len(fake.calls) == n_calls


def test_tiles_outside_coverage_are_skipped(tmp_path):
    paint = area_merc(AREA)
    w, s, e, n = paint
    cover = (w, s, (w + e) / 2, n)  # only the west half has imagery
    area = D.shrink(D.tile_extent(D.shrink(AREA), 16))
    rep = I.build_from_service(area, 18, tmp_path, per=4, fetch=FakeService(paint, cover), log=lambda *_: None)
    assert rep.written > 0 and rep.skipped > 0
    for p in tmp_path.glob("18/*/*.jpg"):
        tw, _, te, _ = D.tile_bounds_merc(18, int(p.parent.name), int(p.stem))
        assert te <= cover[2] + 1e-6  # no written tile reaches into the hole


def test_failed_blocks_are_reported(tmp_path):
    area = D.shrink(D.tile_extent(D.shrink(AREA), 17))
    rep = I.build_from_service(area, 18, tmp_path, per=2, fetch=FakeService(area_merc(AREA), fail=I.SERVICES),
                               log=lambda *_: None)
    assert rep.written == 0 and rep.failed_blocks and "504" in rep.failed_blocks[0]


def test_parents_average_children_and_metadata(tmp_path):
    paint = area_merc(AREA)
    area = D.shrink(D.tile_extent(D.shrink(AREA), 16))
    I.build_from_service(area, 18, tmp_path, per=4, fetch=FakeService(paint), log=lambda *_: None)
    par = I.build_parents(tmp_path, 18, 16)
    n16 = len(list(D.tiles_in_bbox(area, 16)))
    assert par.by_zoom == {17: 4 * n16, 16: n16}
    x, y = next(iter(D.tiles_in_bbox(area, 16)))
    got = read(I.tile_path(tmp_path, 16, x, y))
    assert np.all(np.abs(got[64, 192, :2] - expected_rgb(paint, 16, x, y, 64, 192)) <= 6)
    meta = json.loads(I.write_metadata(tmp_path, [16, 17, 18], "test").read_text())
    assert meta["minzoom"] == 16 and meta["maxzoom"] == 18 and meta["format"] == "jpg"
    assert meta["tiles"] == n16 * 21
    for got_b, want in zip(meta["bounds"], D.tile_extent(D.shrink(AREA), 16)):
        assert abs(got_b - want) < 1e-9


def make_world(tmp_path, rgb, bbox, **flags):
    """A world folder as fetch_imagery.py leaves it: imagery/ground.png (flipped/rotated as asked) + imagery.json."""
    img = Image.fromarray(rgb, "RGB")
    if flags.get("flip_x"):
        img = img.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
    if flags.get("flip_y"):
        img = img.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    if flags.get("rotate"):
        img = img.rotate(flags["rotate"], expand=True)
    wd = tmp_path / "world"
    (wd / "imagery").mkdir(parents=True)
    img.save(wd / "imagery" / "ground.png")
    (wd / "imagery" / "imagery.json").write_text(json.dumps({
        "source": "test", "attribution": "Imagery: test photo.", "bbox_wsen_deg": list(bbox),
        "flip_x": bool(flags.get("flip_x")), "flip_y": bool(flags.get("flip_y")), "rotate": flags.get("rotate", 0)}))
    return wd


def gradient_photo(px=512):
    rgb = np.zeros((px, px, 3), np.uint8)
    rgb[..., 0] = np.linspace(10, 245, px)[None, :]   # red grows east
    rgb[..., 1] = np.linspace(10, 245, px)[:, None]   # green grows south
    rgb[..., 2] = 90
    return rgb


@pytest.mark.parametrize("flags", [{}, {"flip_x": True}, {"rotate": 90}, {"flip_y": True, "rotate": 270}])
def test_world_photo_is_unflipped_and_sampled(tmp_path, flags):
    bbox = AREA
    photo = I.PhotoSampler.from_world(make_world(tmp_path, gradient_photo(), bbox, **flags))
    lon = np.array([bbox[0] + 0.25 * (bbox[2] - bbox[0])])
    lat = np.array([bbox[3] - 0.75 * (bbox[3] - bbox[1])])
    rgb, inside = photo.sample(lon, lat)
    assert inside.all()
    assert abs(int(rgb[0, 0]) - (10 + 0.25 * 235)) <= 2 and abs(int(rgb[0, 1]) - (10 + 0.75 * 235)) <= 2
    _, out = photo.sample(np.array([bbox[0] - 0.001]), np.array([lat[0]]))
    assert not out.any()


def test_world_photo_script_end_to_end(tmp_path):
    wd = make_world(tmp_path, gradient_photo(), AREA)
    out = tmp_path / "tiles"
    r = subprocess.run([sys.executable, str(ROOT / "scripts/build_naip_tiles.py"), "--from-world", str(wd),
                        "--out", str(out), "--min-zoom", "17", "--zoom", "18"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    meta = json.loads((out / "tiles.json").read_text())
    assert meta["maxzoom"] == 18 and meta["minzoom"] == 17 and meta["tiles"] > 0
    assert meta["attribution"] == "Imagery: test photo." and (out / ".gdignore").exists()
    w, s, e, n = meta["bounds"]
    assert AREA[0] <= w < e <= AREA[2] and AREA[1] <= s < n <= AREA[3]  # only tiles the photo covers
