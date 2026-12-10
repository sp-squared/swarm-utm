"""Static maps and charts for the GIS workflow (matplotlib, headless).

Colour follows the data-viz palette used across the project docs: mission kinds take the first three categorical
slots in fixed order (delivery blue, emergency orange, inspection aqua), magnitude is one blue ramp, hot / cold
spots are red / blue on a gray neutral. Credit OpenStreetMap contributors (ODbL) on any published figure.
"""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

from .analysis import clustering_verdict  # noqa: E402

INK, INK2, GRID, SURFACE, NEUTRAL = "#191919", "#666666", "#e7e7e7", "#ffffff", "#efefef"
KIND = {"delivery": "#257de0", "emergency": "#f47230", "inspection": "#00b894"}
BLUES = LinearSegmentedColormap.from_list("blues", ["#cce3fd", "#84b9f3", "#338ced", "#1b64be", "#0e3d7e"])
CLASS_COLOR = {"hot99": "#c92a2b", "hot95": "#f08a8b", "ns": NEUTRAL, "cold95": "#9dc8f7", "cold99": "#338ced"}
CLASS_LABEL = {"hot99": "hot spot, 99 %", "hot95": "hot spot, 95 %", "ns": "not a hot spot",
               "cold95": "cold spot, 95 %", "cold99": "cold spot, 99 %"}
STATUS_REJECT = "#dc3c3d"
CREDIT = "Map data © OpenStreetMap contributors (ODbL). Local UTM grid, metres."


def _figsize(layers: dict, panels: int, width: float, extra: float = 1.7):
    """Figure size that fits `panels` map panels of the extent's aspect ratio, without blank bands."""
    x0, y0, x1, y1 = layers["extent"].total_bounds
    per = width / panels - 1.0                      # axes width left after the colour bar and margins
    return (width, max(3.2, per * (y1 - y0) / (x1 - x0) + extra))


def _moran_title(label: str, st: dict) -> str:
    z = st.get("moran_z", float("nan"))
    zt = f", z = {z:.1f}" if z == z else ""
    return f"{label}  (Moran's I = {st.get('moran_I', float('nan')):.2f}{zt}: {clustering_verdict(st)})"


def _style(ax):
    ax.set_aspect("equal")
    ax.tick_params(colors=INK2, labelsize=7)
    for sp in ax.spines.values():
        sp.set_color("#c2c2c2")
    ax.set_xlabel("easting (m)", fontsize=7, color=INK2)
    ax.set_ylabel("northing (m)", fontsize=7, color=INK2)
    ax.ticklabel_format(useOffset=False, style="plain")
    ax.tick_params(axis="x", labelrotation=30)


def basemap(ax, layers: dict, buildings: bool = True):
    """Buildings, roads, no-fly zones and hubs on `ax`."""
    ext = layers["extent"].total_bounds
    if buildings and len(layers["buildings"]):
        layers["buildings"].plot(ax=ax, facecolor="#dcdcdc", edgecolor="#a8a8a8", linewidth=0.3, zorder=2)
    if len(layers["roads"]):
        layers["roads"].plot(ax=ax, color="#bdbdbd", linewidth=0.6, zorder=1)
    if len(layers["no_fly"]):
        layers["no_fly"].plot(ax=ax, facecolor="none", edgecolor=STATUS_REJECT, hatch="///", linewidth=0.8, zorder=3)
    hubs = layers["hubs"]
    ax.scatter(hubs.geometry.x, hubs.geometry.y, marker="s", s=28, color=INK, zorder=9)
    for _, h in hubs.iterrows():
        top = h.geometry.y > ext[1] + 0.85 * (ext[3] - ext[1])
        ax.annotate(h["name"], (h.geometry.x, h.geometry.y), xytext=(0, -12 if top else 7), textcoords="offset points",
                    ha="center", fontsize=7, color=INK, zorder=10)
    ax.set_xlim(ext[0], ext[2])
    ax.set_ylim(ext[1], ext[3])
    _style(ax)


def _save(fig, path: Path):
    fig.text(0.01, 0.005, CREDIT, fontsize=6, color=INK2)
    fig.savefig(path, dpi=200, facecolor=SURFACE)
    plt.close(fig)


HOT_ONLY = CLASS_COLOR | {"cold95": NEUTRAL, "cold99": NEUTRAL}      # cold cells of sparse counts mean "no events"


def _hot_patches(grid, col: str):
    present = [c for c in ("hot99", "hot95", "ns") if (grid[f"{col}_class"] == c).any() or c == "ns"]
    return [Patch(facecolor=CLASS_COLOR[c], edgecolor="#c2c2c2", label=CLASS_LABEL[c]) for c in present]


def plot_hotspots(layers: dict, grid, stats: dict, path: Path, title: str):
    """Left: airborne flight-seconds per cell. Right: Getis-Ord Gi* hot spots of loss-of-separation events."""
    fig, axes = plt.subplots(1, 2, figsize=_figsize(layers, 2, 12))
    ax = axes[0]
    grid.plot(ax=ax, column="traffic_s", cmap=BLUES, edgecolor="white", linewidth=0.3, zorder=0, legend=True,
              legend_kwds={"shrink": 0.7, "label": "airborne flight-seconds per cell"})
    basemap(ax, layers, buildings=False)
    ax.set_title(_moran_title("Traffic density", stats.get("traffic_s", {})), fontsize=9, color=INK, loc="left")
    ax = axes[1]
    col = "los_all"
    grid.plot(ax=ax, color=[HOT_ONLY[c] for c in grid[f"{col}_class"]], edgecolor="white", linewidth=0.3, zorder=0)
    basemap(ax, layers)
    ev = layers["los_events"]
    ax.scatter(ev.geometry.x, ev.geometry.y, s=3, color=INK, alpha=0.35, zorder=8, linewidths=0)
    ax.set_title(_moran_title(f"Loss-of-separation hot spots, Gi*: {len(ev)} events", stats.get(col, {})), fontsize=9,
                 color=INK, loc="left")
    ax.legend(handles=_hot_patches(grid, col) + [Line2D([], [], marker="o", ls="", color=INK, alpha=0.5, markersize=3,
                                                       label="event")], loc="lower right", fontsize=6.5, frameon=True)
    fig.suptitle(title, fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0.02, 1, 0.96))
    _save(fig, path)


def plot_exposure(layers: dict, buildings, path: Path, title: str, exposure_m: float):
    """Buildings shaded by the number of distinct flights passing within `exposure_m`."""
    fig, ax = plt.subplots(figsize=_figsize(layers, 1, 7.5))
    if len(layers["flights"]):
        layers["flights"].plot(ax=ax, color="#9dc8f7", linewidth=0.25, alpha=0.5, zorder=1)
    buildings.plot(ax=ax, column="overflights", cmap=BLUES, edgecolor="#6b6b6b", linewidth=0.3, zorder=3, legend=True,
                   legend_kwds={"shrink": 0.7, "label": f"flights within {exposure_m:g} m"})
    basemap(ax, layers | {"buildings": buildings.iloc[0:0]})
    ax.set_title(title, fontsize=9, color=INK, loc="left")
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    _save(fig, path)


def plot_requests(layers: dict, zones, path: Path, title: str):
    """Requests at their targets over the hub service areas: flown (by kind) and rejected (x)."""
    req = layers["requests"]
    fig, ax = plt.subplots(figsize=_figsize(layers, 1, 7.5))
    zones.plot(ax=ax, facecolor="none", edgecolor=INK2, linewidth=0.8, linestyle="--", zorder=0)
    basemap(ax, layers)
    rej = req["status"] == "rejected"
    for kind, c in KIND.items():
        r = req[(req["kind"] == kind) & ~rej]
        ax.scatter(r.geometry.x, r.geometry.y, s=14, color=c, edgecolors="white", linewidths=0.5, zorder=6, label=kind)
    r = req[rej]
    if len(r):
        ax.scatter(r.geometry.x, r.geometry.y, s=34, marker="X", color=STATUS_REJECT, edgecolors="white",
                   linewidths=0.6, zorder=7, label="rejected")
    lines = [f"{z['zone']} area: {int(z['rej_n'])} of {int(z['req_n'])} requests rejected" if z["rej_n"]
             else f"{z['zone']} area: {int(z['req_n'])} requests" for _, z in zones.iterrows()]
    ax.text(0.015, 0.985, "\n".join(lines), transform=ax.transAxes, va="top", fontsize=7, color=INK,
            bbox={"boxstyle": "round,pad=0.35", "fc": "white", "ec": "#c2c2c2"}, zorder=11)
    ax.legend(loc="lower right", fontsize=7, frameon=True, title="request", title_fontsize=7)
    ax.set_title(title, fontsize=9, color=INK, loc="left")
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    _save(fig, path)


def plot_delay(layers: dict, grid, path: Path, title: str):
    """Ground delay held by the scheduler, interpolated (IDW, k = 8, power 2) from the request targets. The surface
    shows when and where requests arrive in this run, not a physical field."""
    fig, ax = plt.subplots(figsize=_figsize(layers, 1, 7.5))
    grid.plot(ax=ax, column="delay_idw_s", cmap=BLUES, edgecolor="none", zorder=0, legend=True,
              legend_kwds={"shrink": 0.7, "label": "interpolated ground delay (s)"})
    basemap(ax, layers)
    req = layers["requests"]
    ax.scatter(req.geometry.x, req.geometry.y, s=7, color=INK, alpha=0.55, linewidths=0, zorder=6)
    ax.set_title(title, fontsize=9, color=INK, loc="left")
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    _save(fig, path)


def plot_road_vs_drone(od, path: Path, speed_kmh: float, title: str):
    """Trip time against straight-line distance: simulated drone flights and the road route at `speed_kmh`."""
    fig, ax = plt.subplots(figsize=(6.4, 4.4))
    ax.scatter(od["straight_m"], od["road_s"], s=12, color="#f47230", edgecolors="white", linewidths=0.4, zorder=3)
    ax.scatter(od["straight_m"], od["drone_s"], s=12, color="#257de0", edgecolors="white", linewidths=0.4, zorder=3)
    ax.set_xlim(left=0)
    ax.set_ylim(bottom=0)
    ax.grid(color=GRID, linewidth=0.6, zorder=0)
    xr = ax.get_xlim()[1]
    for series, color, dy in (("drone_s", "#257de0", 8), ("road_s", "#f47230", -22)):
        ax.annotate("drone (simulated)" if series == "drone_s" else f"road ({speed_kmh:g} km/h)",
                    (xr * 0.98, np.polyval(np.polyfit(od["straight_m"], od[series], 1), xr * 0.98)),
                    xytext=(-4, dy), textcoords="offset points", ha="right", fontsize=8, color=INK)
        ax.plot([], [], color=color)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color("#c2c2c2")
    ax.tick_params(colors=INK2, labelsize=8)
    ax.set_xlabel("straight-line distance hub to target (m)", fontsize=8, color=INK2)
    ax.set_ylabel("time from take-off to arrival at target (s)", fontsize=8, color=INK2)
    ax.legend(handles=[Line2D([], [], marker="o", ls="", color="#257de0", label="drone (simulated)"),
                       Line2D([], [], marker="o", ls="", color="#f47230", label=f"road route at {speed_kmh:g} km/h")],
              fontsize=8, frameon=False, loc="upper left")
    ax.set_title(title, fontsize=9, color=INK, loc="left")
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    _save(fig, path)


def plot_compare(layers: dict, ga, gb, la: str, lb: str, path: Path, col: str = "los_all", what: str = "events"):
    """Loss-of-separation events (`col`) per cell in two runs on one scale, and the difference B - A."""
    fig, axes = plt.subplots(1, 3, figsize=_figsize(layers, 3, 15))
    vmax = float(max(ga[col].max(), gb[col].max(), 1))
    for ax, g, lab in ((axes[0], ga, la), (axes[1], gb, lb)):
        g.plot(ax=ax, column=col, cmap=BLUES, vmin=0, vmax=vmax, edgecolor="white", linewidth=0.3, zorder=0, legend=True,
               legend_kwds={"shrink": 0.7, "label": f"{what} per cell"})
        basemap(ax, layers, buildings=False)
        ax.set_title(f"{lab}\n{int(g[col].sum())} {what}", fontsize=8.5, color=INK, loc="left")
    d = gb[col].to_numpy() - ga[col].to_numpy()
    lim = float(max(np.abs(d).max(), 1))
    diff = ga[["geometry"]].assign(delta=d)
    cmap = LinearSegmentedColormap.from_list("div", ["#1b64be", "#84b9f3", NEUTRAL, "#f08a8b", "#c92a2b"])
    diff.plot(ax=axes[2], column="delta", cmap=cmap, vmin=-lim, vmax=lim, edgecolor="white", linewidth=0.3, zorder=0,
              legend=True, legend_kwds={"shrink": 0.7, "label": f"change in {what} per cell (B - A)"})
    basemap(axes[2], layers, buildings=False)
    axes[2].set_title(f"Change, B - A\n{int((d < 0).sum())} cells fewer, {int((d > 0).sum())} more", fontsize=8.5,
                      color=INK, loc="left")
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    _save(fig, path)

