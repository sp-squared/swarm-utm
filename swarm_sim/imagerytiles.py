"""Aerial imagery tiles for the Godot viewer: USGS NAIP (0.6 m, public domain) cut into 256 px XYZ tiles.

Two sources, both without an account or key:

* the USGS NAIP image services (`USGSNAIPPlus`, then `USGSNAIPImagery`), the same ones `scripts/fetch_imagery.py`
  drapes in Gazebo, asked for Web Mercator blocks of several tiles at a time (`export_url`), and
* a north-up photo of a known lon/lat box, such as a world's `imagery/ground.png` from `fetch_imagery.py`
  (`PhotoSampler`), so the Godot ground can use exactly the photo Gazebo shows, offline.

`scripts/build_naip_tiles.py` writes `<out>/{z}/{x}/{y}.jpg` and `<out>/tiles.json`, which
godot/terrain_config.cfg [imagery_detail] reads. z18 is about 0.5 m per pixel at this latitude, which matches NAIP's
0.6 m; coarser zooms are averaged from their four children.
"""
from __future__ import annotations

import io
import json
import urllib.parse
import urllib.request
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from . import demtiles as D

SERVICES = ("USGSNAIPPlus", "USGSNAIPImagery")
EXPORT_BASE = "https://imagery.nationalmap.gov/arcgis/rest/services/{svc}/ImageServer/exportImage"
ATTRIBUTION = "Imagery: USGS National Agriculture Imagery Program (NAIP), public domain."
USER_AGENT = "swarm-utm imagery tiles (research/teaching)"
TILE_PX = D.TILE_PX
# Share of a tile's pixels that must hold imagery for the tile to be written (the viewer uses its base imagery
# wherever a tile is missing).
MIN_VALID = 0.98


def export_url(service: str, bbox_merc: Sequence[float], px: int) -> str:
    """exportImage request for a Web Mercator box (EPSG:3857 metres west, south, east, north) at px x px."""
    w, s, e, n = bbox_merc
    q = {"bbox": f"{w:.3f},{s:.3f},{e:.3f},{n:.3f}", "bboxSR": 3857, "imageSR": 3857, "size": f"{px},{px}",
         "format": "png", "interpolation": "RSP_BilinearInterpolation", "f": "image"}
    return EXPORT_BASE.format(svc=service) + "?" + urllib.parse.urlencode(q)


def http_get(url: str, timeout: float = 120.0) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=timeout) as r:  # noqa: S310 (https only, fixed host)
        return bytes(r.read())


def decode_rgba(data: bytes) -> np.ndarray:
    """PNG/JPEG bytes -> HxWx4 uint8 (alpha 255 where the source has no alpha). Raises ValueError if not an image."""
    from PIL import Image
    try:
        img = Image.open(io.BytesIO(data))
        img.load()
    except Exception as err:  # noqa: BLE001
        raise ValueError(f"reply is not an image ({data[:200]!r})") from err
    return np.asarray(img.convert("RGBA"))


def valid_mask(rgba: np.ndarray) -> np.ndarray:
    """Pixels that hold imagery: not transparent, and not the pure black or white an image service fills gaps with."""
    rgb = rgba[..., :3].astype(np.int32)
    s = rgb.sum(axis=-1)
    return (rgba[..., 3] > 0) & (s > 0) & (s < 765)


@dataclass
class BuildReport:
    written: int = 0
    skipped: int = 0
    kept: int = 0               # already on disk (resume)
    by_zoom: dict[int, int] = field(default_factory=dict)
    requests: int = 0
    failed_blocks: list[str] = field(default_factory=list)

    def add(self, z: int) -> None:
        self.written += 1
        self.by_zoom[z] = self.by_zoom.get(z, 0) + 1


def tile_path(out_dir: Path, z: int, x: int, y: int, ext: str = "jpg") -> Path:
    return out_dir / str(z) / str(x) / f"{y}.{ext}"


def save_tile(rgb: np.ndarray, path: Path, quality: int = 88) -> None:
    from PIL import Image
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.ascontiguousarray(rgb[..., :3]), "RGB").save(path, quality=quality, optimize=True)


def blocks(tiles: Iterable[tuple[int, int]], per: int) -> list[tuple[int, int, list[tuple[int, int]]]]:
    """Groups tiles into per x per blocks: [(bx, by, [tiles in it]), ...] with bx, by the block's top-left tile."""
    out: dict[tuple[int, int], list[tuple[int, int]]] = {}
    for x, y in tiles:
        out.setdefault((x - x % per, y - y % per), []).append((x, y))
    return [(bx, by, sorted(ts)) for (bx, by), ts in sorted(out.items())]


def block_bounds_merc(z: int, bx: int, by: int, per: int) -> tuple[float, float, float, float]:
    w, _, _, n = D.tile_bounds_merc(z, bx, by)
    size = D.tile_size_merc(z) * per
    return w, n - size, w + size, n


Fetch = Callable[[str], bytes]


def build_from_service(bbox: Sequence[float], z: int, out_dir: Path, *, per: int = 8,
                       services: Sequence[str] = SERVICES, fetch: Fetch = http_get, resume: bool = True,
                       min_valid: float = MIN_VALID, quality: int = 88,
                       log: Callable[[str], Any] = print) -> BuildReport:
    """Downloads per x per tile blocks at zoom z over bbox (west, south, east, north degrees) and cuts them into
    tiles. A block whose tiles are all on disk is skipped when resume is set."""
    rep = BuildReport()
    todo = blocks(D.tiles_in_bbox(bbox, z), per)
    px = per * TILE_PX
    for i, (bx, by, tiles) in enumerate(todo):
        if resume and all(tile_path(out_dir, z, x, y).exists() for x, y in tiles):
            rep.kept += len(tiles)
            continue
        rgba = None
        err: Exception | None = None
        for svc in services:
            try:
                rep.requests += 1
                rgba = decode_rgba(fetch(export_url(svc, block_bounds_merc(z, bx, by, per), px)))
                break
            except Exception as e:  # noqa: BLE001 (network, server or decode errors: try the next service)
                err = e
        if rgba is None or rgba.shape[:2] != (px, px):
            rep.failed_blocks.append(f"z{z} block {bx},{by}: {err or 'wrong image size'}")
            log(f"  block {bx},{by} failed: {err or 'wrong image size'}")
            continue
        ok = valid_mask(rgba)
        for x, y in tiles:
            r0, c0 = (y - by) * TILE_PX, (x - bx) * TILE_PX
            if ok[r0:r0 + TILE_PX, c0:c0 + TILE_PX].mean() < min_valid:
                rep.skipped += 1
                continue
            save_tile(rgba[r0:r0 + TILE_PX, c0:c0 + TILE_PX], tile_path(out_dir, z, x, y), quality)
            rep.add(z)
        if (i + 1) % 4 == 0 or i + 1 == len(todo):
            log(f"  z{z}: block {i + 1}/{len(todo)}")
    return rep


class PhotoSampler:
    """A north-up photo of a lon/lat box (equirectangular, as fetch_imagery.py saves ground.png)."""

    def __init__(self, rgb: np.ndarray, bbox_wsen: Sequence[float]):
        self.rgb = rgb.astype(np.float32)
        self.w, self.s, self.e, self.n = (float(v) for v in bbox_wsen)
        self.h_px, self.w_px = rgb.shape[:2]

    @classmethod
    def from_world(cls, world_dir: Path) -> "PhotoSampler":
        """world_dir/imagery/ground.png with its imagery.json (bbox, flips and rotation are undone)."""
        from PIL import Image
        meta = json.loads((world_dir / "imagery" / "imagery.json").read_text())
        img = Image.open(world_dir / "imagery" / "ground.png").convert("RGB")
        if meta.get("rotate"):                          # saved = original rotated ccw; undo it first
            img = img.rotate(-int(meta["rotate"]), expand=True)
        if meta.get("flip_y"):
            img = img.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        if meta.get("flip_x"):
            img = img.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
        return cls(np.asarray(img), meta["bbox_wsen_deg"])

    def bbox(self) -> tuple[float, float, float, float]:
        return self.w, self.s, self.e, self.n

    def sample(self, lon: np.ndarray, lat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Bilinear RGB at lon/lat, and a mask of the points inside the photo."""
        u = (lon - self.w) / (self.e - self.w) * self.w_px - 0.5
        v = (self.n - lat) / (self.n - self.s) * self.h_px - 0.5
        inside = (u >= -0.5) & (u <= self.w_px - 0.5) & (v >= -0.5) & (v <= self.h_px - 0.5)
        u = np.clip(u, 0, self.w_px - 1)
        v = np.clip(v, 0, self.h_px - 1)
        u0 = np.minimum(np.floor(u).astype(int), self.w_px - 2) if self.w_px > 1 else np.zeros_like(u, int)
        v0 = np.minimum(np.floor(v).astype(int), self.h_px - 2) if self.h_px > 1 else np.zeros_like(v, int)
        fu = (u - u0)[..., None]
        fv = (v - v0)[..., None]
        p = self.rgb
        top = p[v0, u0] * (1 - fu) + p[v0, np.minimum(u0 + 1, self.w_px - 1)] * fu
        bot = p[np.minimum(v0 + 1, self.h_px - 1), u0] * (1 - fu) \
            + p[np.minimum(v0 + 1, self.h_px - 1), np.minimum(u0 + 1, self.w_px - 1)] * fu
        out = top * (1 - fv) + bot * fv
        return np.clip(out + 0.5, 0, 255).astype(np.uint8), inside


def build_from_photo(photo: PhotoSampler, z: int, out_dir: Path, *, bbox: Sequence[float] | None = None,
                     min_valid: float = MIN_VALID, quality: int = 88) -> BuildReport:
    """Resamples the photo onto every zoom-z tile it covers (to within min_valid)."""
    rep = BuildReport()
    for x, y in D.tiles_in_bbox(D.shrink(bbox or photo.bbox()), z):
        lon, lat = D.pixel_centers_lonlat(z, x, y)
        rgb, inside = photo.sample(lon, lat)
        if inside.mean() < min_valid:
            rep.skipped += 1
            continue
        save_tile(rgb, tile_path(out_dir, z, x, y), quality)
        rep.add(z)
    return rep


def build_parents(out_dir: Path, z_child: int, z_parent: int, quality: int = 88) -> BuildReport:
    """Averages each set of four zoom-(z+1) tiles into its zoom-z parent, from z_child up to z_parent. A parent
    is written only when all four children exist, so it never mixes imagery with a hole."""
    from PIL import Image
    rep = BuildReport()
    for z in range(z_child - 1, z_parent - 1, -1):
        zdir = out_dir / str(z + 1)
        parents: set[tuple[int, int]] = set()
        for p in zdir.glob("*/*.jpg"):
            parents.add((int(p.parent.name) // 2, int(p.stem) // 2))
        for px_, py_ in sorted(parents):
            kids = [tile_path(out_dir, z + 1, 2 * px_ + dx, 2 * py_ + dy) for dy in (0, 1) for dx in (0, 1)]
            if not all(k.exists() for k in kids):
                rep.skipped += 1
                continue
            big = np.zeros((2 * TILE_PX, 2 * TILE_PX, 3), np.uint8)
            for i, k in enumerate(kids):
                dy, dx = divmod(i, 2)
                big[dy * TILE_PX:(dy + 1) * TILE_PX, dx * TILE_PX:(dx + 1) * TILE_PX] = \
                    np.asarray(Image.open(k).convert("RGB"))
            small = np.asarray(Image.fromarray(big).resize((TILE_PX, TILE_PX), Image.Resampling.BOX))
            save_tile(small, tile_path(out_dir, z, px_, py_), quality)
            rep.add(z)
    return rep


def tiles_on_disk(out_dir: Path) -> dict[int, list[tuple[int, int]]]:
    out: dict[int, list[tuple[int, int]]] = {}
    for p in out_dir.glob("*/*/*.jpg"):
        try:
            out.setdefault(int(p.parent.parent.name), []).append((int(p.parent.name), int(p.stem)))
        except ValueError:
            continue
    return out


def covered_bounds(tiles: dict[int, list[tuple[int, int]]], z: int) -> tuple[float, float, float, float] | None:
    """(west, south, east, north) degrees of the box around the zoom-z tiles on disk."""
    ts = tiles.get(z)
    if not ts:
        return None
    xs = [t[0] for t in ts]
    ys = [t[1] for t in ts]
    w, _, _, n = D.tile_bounds_merc(z, min(xs), min(ys))
    _, s, e, _ = D.tile_bounds_merc(z, max(xs), max(ys))
    return (float(D.merc_x_to_lon(w)), float(D.merc_y_to_lat(s)), float(D.merc_x_to_lon(e)),
            float(D.merc_y_to_lat(n)))


def write_metadata(out_dir: Path, zooms: Sequence[int], source: str, attribution: str = ATTRIBUTION) -> Path:
    """tiles.json beside the tiles (bounds from the finest zoom on disk): the viewer's [imagery_detail] reads it."""
    tiles = tiles_on_disk(out_dir)
    zs = [z for z in sorted(set(zooms)) if tiles.get(z)]
    bounds = covered_bounds(tiles, max(zs)) if zs else None
    meta = {
        "format": "jpg",
        "tile_size": TILE_PX,
        "minzoom": min(zs) if zs else None,
        "maxzoom": max(zs) if zs else None,
        "bounds": list(bounds) if bounds else None,
        "tiles": sum(len(tiles.get(z, [])) for z in zs),
        "tiles_by_zoom": {str(z): len(tiles.get(z, [])) for z in zs},
        "ground_m_per_px": round(D.ground_metres_per_pixel(max(zs), (bounds[1] + bounds[3]) / 2), 3)
        if zs and bounds else None,
        "source": source,
        "attribution": attribution,
    }
    path = out_dir / "tiles.json"
    path.write_text(json.dumps(meta, indent=2) + "\n")
    return path


def tile_count(bbox: Sequence[float], z: int) -> int:
    return sum(1 for _ in D.tiles_in_bbox(D.shrink(bbox), z))
