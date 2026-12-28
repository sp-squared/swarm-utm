# Data attribution

This project downloads public map data at runtime. No data is bundled.
If you show or publish anything made with it, keep these credits visible
(the in-app HUD shows a short version).

## Code: GDGS (Gaussian splatting for Godot)

`addons/gdgs` is GDGS v3.3.0 by ReconWorldLab
(https://github.com/ReconWorldLab/godot-gaussian-splatting, commit
c22024b), MIT License, copied unchanged; its licence is in
`addons/gdgs/LICENSE`. Splat captures you add keep their own terms.

## Elevation detail: USGS 3DEP 1 m DEM (optional)

`scripts/build_dem_tiles.py` (repo root) builds `dem_tiles/` from the USGS
3D Elevation Program 1 m DEM (for Redlands: lidar project CA SoCal Wildfires
B1 2018), public domain. Suggested credit: "1 m elevation: U.S. Geological
Survey, 3D Elevation Program." The HUD adds "1 m terrain: USGS 3DEP" when
the tiles are in use.

## Elevation: AWS Terrain Tiles (Terrarium PNG)

Source: Terrain Tiles on the Registry of Open Data on AWS,
https://registry.opendata.aws/terrain-tiles/ (dataset originally built by
Mapzen / the Tilezen project, https://github.com/tilezen/joerd).

Required attribution, as published by the dataset's maintainers
(docs/attribution.md in the tilezen/joerd repository):

```
* ArcticDEM terrain data DEM(s) were created from DigitalGlobe, Inc., imagery and
  funded under National Science Foundation awards 1043681, 1559691, and 1542736;
* Australia terrain data © Commonwealth of Australia (Geoscience Australia) 2017;
* Austria terrain data © offene Daten Österreichs – Digitales Geländemodell (DGM)
  Österreich;
* Canada terrain data contains information licensed under the Open Government
  Licence – Canada;
* Europe terrain data produced using Copernicus data and information funded by the
  European Union - EU-DEM layers;
* Global ETOPO1 terrain data U.S. National Oceanic and Atmospheric Administration
* Mexico terrain data source: INEGI, Continental relief, 2016;
* New Zealand terrain data Copyright 2011 Crown copyright (c) Land Information New
  Zealand and the New Zealand Government (All rights reserved);
* Norway terrain data © Kartverket;
* United Kingdom terrain data © Environment Agency copyright and/or database right
  2015. All rights reserved;
* United States 3DEP (formerly NED) and global GMTED2010 and SRTM terrain data
  courtesy of the U.S. Geological Survey.
```

For a Redlands-area scene the relevant lines are the U.S. ones:
"United States 3DEP (formerly NED) and global GMTED2010 and SRTM terrain
data courtesy of the U.S. Geological Survey."

## Imagery (optional): USGS The National Map, Imagery Only basemap

Service: https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer
USGS-authored or produced data and information are in the public domain;
USGS asks for credit when the data is presented or published, for example
"Imagery courtesy of the U.S. Geological Survey, The National Map."
Check the service description page for current terms before heavy use.

## Sharp imagery (optional): USGS NAIP

Tiles made by scripts/build_naip_tiles.py come from the USGS National
Agriculture Imagery Program image services (imagery.nationalmap.gov,
USGSNAIPPlus / USGSNAIPImagery), public domain. Credit: "Imagery: USGS
National Agriculture Imagery Program (NAIP)."

## Buildings: OpenStreetMap

Building footprints and heights drawn from a world folder (or the twin
feed) come from OpenStreetMap: (c) OpenStreetMap contributors, available
under the Open Database License (ODbL), https://www.openstreetmap.org/copyright.
