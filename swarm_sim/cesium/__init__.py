"""Drone poses over a WebSocket to a CesiumJS page (Google Photorealistic 3D Tiles, Cesium OSM Buildings).

* `protocol`  the JSON messages (hello, frame, boxes) built from a `swarm_sim.viz.scene.Scene`
* `server`    WebSocket server (replay a finished run, or follow a live twin) and the static page server
* `web/`      the browser app (index.html, app.js)

Display only, like the Gazebo viewer: the twin never reads from it. Run: scripts/cesium_view.py, docs/cesium.md.
"""
