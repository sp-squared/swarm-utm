"""Self-contained Leaflet web map of a processed run (one HTML file, layers embedded as GeoJSON in WGS84).

Leaflet loads from cdnjs. The OpenStreetMap basemap is off by default (the bundled mini_town is synthetic, so tiles
would show an unrelated place); pass basemap=True for a real extract. Credit OpenStreetMap contributors (ODbL).
"""
from __future__ import annotations

import json
from pathlib import Path

import shapely

KEEP = {
    "buildings": ["osm_id", "kind", "height_m", "overflights"],
    "flights": ["mission", "kind", "hub", "schedule_status", "ground_delay_s", "max_alt_m", "min_clearance_m"],
    "los_events": ["kind_a", "kind_b", "t_start", "duration_s", "min_dist_m", "z_m", "terminal", "nearest_hub"],
    "requests": ["request", "kind", "hub", "status", "ground_delay_s"],
    "hubs": ["name", "pads"],
    "grid": ["los_all", "traffic_s", "los_all_class", "los_all_gi_z", "los_all_gi_q"],
    "service_areas": ["zone", "flight_km", "km_per_km2", "req_n", "rej_n", "rej_rate"],
    "no_fly": ["reason"],
}


def _geojson(gdf, cols: list[str], simplify_m: float = 0.0) -> dict:
    g = gdf[[c for c in cols if c in gdf.columns] + ["geometry"]].copy()
    if simplify_m:
        g["geometry"] = g.geometry.simplify(simplify_m)
    g = g.to_crs(4326)
    g["geometry"] = shapely.set_precision(g.geometry.to_numpy(), 1e-6)         # ~0.1 m: keeps the file small
    return json.loads(g.to_json(drop_id=True))


def write_webmap(path, layers: dict, run, basemap: bool = False) -> Path:
    path = Path(path)
    data = {}
    for name, cols in KEEP.items():
        gdf = layers.get(name)
        if gdf is None or len(gdf) == 0:
            continue
        if name == "grid":
            gdf = gdf[gdf["los_all_class"].isin(["hot95", "hot99"])]              # hot spots only (cold = no events)
        data[name] = _geojson(gdf, cols, simplify_m=1.0 if name == "flights" else 0.0)
    c = layers["extent"].to_crs(4326).total_bounds
    center = [(c[1] + c[3]) / 2, (c[0] + c[2]) / 2]
    m = run.metrics
    title = f"{run.name}: {m['missions']} flights, {len(layers['los_events'])} loss-of-separation events"
    html = _TEMPLATE.replace("__DATA__", json.dumps(data, separators=(",", ":")).replace("</", "<\\/")) \
                    .replace("__CENTER__", json.dumps(center)).replace("__TITLE__", title) \
                    .replace("__BASEMAP__", "true" if basemap else "false")
    path.write_text(html)
    return path


_TEMPLATE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Swarm UTM web map</title>
<link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/leaflet/1.9.4/leaflet.css">
<style>
 html,body{height:100%;margin:0;font:13px system-ui,-apple-system,"Segoe UI",sans-serif;color:#191919}
 #map{position:absolute;inset:36px 0 0 0;background:#f4f4f4}
 header{position:absolute;inset:0 0 auto 0;height:36px;line-height:36px;padding:0 12px;background:#fff;border-bottom:1px solid #e7e7e7;font-weight:600;z-index:1000;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
 .legend{background:#fff;padding:8px 10px;border-radius:4px;box-shadow:0 0 0 1px #e7e7e7;line-height:1.5}
 .legend i{display:inline-block;width:12px;height:12px;margin-right:6px;vertical-align:-1px;border-radius:2px}
 .legend small{color:#666}
</style></head><body>
<header>__TITLE__</header><div id="map"></div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/leaflet/1.9.4/leaflet.js"></script>
<script>
const D = __DATA__, KIND = {delivery:"#257de0", emergency:"#f47230", inspection:"#00b894"};
const CLS = {hot99:"#c92a2b", hot95:"#f08a8b"};
const map = L.map("map",{preferCanvas:true}).setView(__CENTER__, 16);
if (__BASEMAP__) L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png",{maxZoom:19,attribution:"© OpenStreetMap contributors"}).addTo(map);
const tip = (p) => Object.entries(p).filter(([k,v]) => v !== null && v !== undefined).map(([k,v]) => k+": "+(typeof v==="number"?+v.toFixed(2):v)).join("<br>");
const on = (f,l) => l.bindPopup(tip(f.properties));
const overlays = {};
const add = (name, key, opts, show=true) => { if (!D[key]) return; const l = L.geoJSON(D[key], Object.assign({onEachFeature:on}, opts)); overlays[name]=l; if (show) l.addTo(map); };
add("Loss-of-separation hot spots (Gi*)", "grid", {style:f=>({color:"#fff",weight:.5,fillColor:CLS[f.properties.los_all_class]||"#efefef",fillOpacity:.65})});
add("Hub service areas", "service_areas", {style:()=>({color:"#666",weight:1.2,dashArray:"5 4",fill:false})}, false);
add("Buildings", "buildings", {style:f=>({color:"#a8a8a8",weight:.5,fillColor:"#dcdcdc",fillOpacity:.9})});
add("No-fly zones", "no_fly", {style:()=>({color:"#dc3c3d",weight:1,fillOpacity:.15})});
add("Flights", "flights", {style:f=>({color:KIND[f.properties.kind]||"#666",weight:1.1,opacity:.55})});
add("Loss-of-separation events", "los_events", {pointToLayer:(f,ll)=>L.circleMarker(ll,{radius:3,color:"#191919",weight:0,fillColor:"#191919",fillOpacity:.45})}, false);
add("Requests", "requests", {pointToLayer:(f,ll)=>L.circleMarker(ll,f.properties.status==="rejected"?{radius:5,color:"#fff",weight:1,fillColor:"#dc3c3d",fillOpacity:1}:{radius:3,color:"#fff",weight:.6,fillColor:KIND[f.properties.kind]||"#666",fillOpacity:.9})}, false);
add("Hubs", "hubs", {pointToLayer:(f,ll)=>L.marker(ll,{icon:L.divIcon({className:"",html:"<div style='background:#191919;width:10px;height:10px'></div>",iconSize:[10,10]})}).bindTooltip(f.properties.name,{permanent:true,direction:"top",offset:[0,-6]})});
L.control.layers(null, overlays, {collapsed:false}).addTo(map);
const lg = L.control({position:"bottomleft"});
lg.onAdd = () => { const d = L.DomUtil.create("div","legend"); d.innerHTML =
  Object.entries(KIND).map(([k,c])=>"<i style='background:"+c+"'></i>"+k).join("<br>")+
  "<br><i style='background:#c92a2b'></i>LoS hot spot (99 %)<br><i style='background:#f08a8b'></i>LoS hot spot (95 %)<br><i style='background:#dc3c3d'></i>rejected request<br><small>Data © OpenStreetMap contributors (ODbL)</small>"; return d; };
lg.addTo(map);
const all = L.featureGroup(Object.values(overlays)); if (all.getLayers().length) map.fitBounds(all.getBounds().pad(.05));
</script></body></html>
"""
