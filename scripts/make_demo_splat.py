"""Write a small synthetic Gaussian splat (a 22 m tree inside a 30 m orange ring) for trying splats in the Godot viewer.

    python scripts/make_demo_splat.py                 # godot/splats/demo_tree.ply, 60k gaussians, about 4 MB
    python scripts/make_demo_splat.py --count 20000

Standard 3DGS PLY (x y z, f_dc_*, opacity as a logit, log scales, rotation), y up, the ring at y = 0. Open the viewer
once in the Godot editor so GDGS imports it, then add it to godot/terrain_config.cfg [splats] (docs/godot.md).
Real captures (Postshot, Polycam, Luma, nerfstudio, gsplat, ...) go the same way.
"""
import argparse
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--out", type=Path, default=ROOT / "godot/splats/demo_tree.ply")
ap.add_argument("--count", type=int, default=60_000, help="total gaussians (default 60000)")
ap.add_argument("--seed", type=int, default=1)
args = ap.parse_args()

rng = np.random.default_rng(args.seed)
n_trunk, n_ring = args.count * 2 // 15, args.count // 5
n_crown = args.count - n_trunk - n_ring
a = rng.uniform(0, 2 * np.pi, n_trunk)
trunk = np.c_[0.6 * np.cos(a), rng.uniform(0, 10, n_trunk), 0.6 * np.sin(a)]
d = rng.normal(size=(n_crown, 3))
d /= np.linalg.norm(d, axis=1)[:, None]
crown = d * (7 * rng.uniform(0.6, 1, n_crown) ** 0.5)[:, None] * [1, 0.8, 1] + [0, 15, 0]
a = rng.uniform(0, 2 * np.pi, n_ring)
r = rng.uniform(13, 15, n_ring)
ring = np.c_[r * np.cos(a), rng.uniform(0, 0.4, n_ring), r * np.sin(a)]
g = rng.uniform(0.25, 0.55, n_crown)
colors = np.vstack([np.tile([0.35, 0.22, 0.12], (n_trunk, 1)), np.c_[0.15 * g, g, 0.12 * g + 0.05],
                    np.tile([0.95, 0.45, 0.1], (n_ring, 1))])
sizes = np.concatenate([np.full(n_trunk, 0.18), np.full(n_crown, 0.35), np.full(n_ring, 0.25)])

props = ["x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2", "opacity",
         "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]
rows = np.zeros((args.count, len(props)), np.float32)
rows[:, 0:3] = np.vstack([trunk, crown, ring])
rows[:, 6:9] = (colors - 0.5) / 0.28209479  # SH band 0
rows[:, 9] = 3.0  # opacity logit (about 0.95)
rows[:, 10:13] = np.log(sizes)[:, None]
rows[:, 13] = 1.0  # identity rotation (w, x, y, z)
header = (f"ply\nformat binary_little_endian 1.0\nelement vertex {args.count}\n"
          + "".join(f"property float {p}\n" for p in props) + "end_header\n")
args.out.parent.mkdir(parents=True, exist_ok=True)
args.out.write_bytes(header.encode() + rows.tobytes())
print(f"wrote {args.out} ({args.count} gaussians, {args.out.stat().st_size / 1e6:.1f} MB)")
