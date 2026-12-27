# Credits

## 3D models

- **Land-Rover Defender 110 Station Wagon 2011** by [niev](https://sketchfab.com/niev), from
  [Sketchfab](https://sketchfab.com/3d-models/33405304ad6848259f18dd2a9b504cad),
  licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 2.4 TDCi Puma; decimated,
  recoloured and refitted by `tools/prepare_defender_model.py` into `assets/models/defender110.glb`.
- **Toyota Land Cruiser 2016 (76)** by [DR1KING100K](https://sketchfab.com/DR1KING100K), from
  [Sketchfab](https://sketchfab.com/3d-models/194b33a136f947b8aec574936aa8681e), licensed under
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). A single-cab 79 series; rescaled, merged and
  decimated by `tools/prepare_landcruiser_model.py` into `assets/models/landcruiser70.glb`.
- **Toyota Corolla MK7 (E100) 1992-1997** by [Merc_TV](https://sketchfab.com/szymonpasterczyk), from
  [Sketchfab](https://sketchfab.com/3d-models/toyota-corolla-mk7-e100-1992-1997-c5ca8d403fbe40a1a438e1cb59d0469c),
  licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). A BeamNG mod export; the stock
  sedan picked from its alternate parts, painted, and given tyres and rims by `tools/prepare_corolla_model.py`
  into `assets/models/corolla.glb`.

## Animals

From [Sketchfab](https://sketchfab.com), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), in
`assets/animals/` as downloaded (scaled, placed and posed at run time; `animals.json` maps their clips):

- **Hare (animated)** by [bluekiwi.dog](https://sketchfab.com/bluekiwi.dog), from
  [Sketchfab](https://sketchfab.com/3d-models/hare-animated-948938cd237d49a9868662213fa05543). File: `hare.glb`, the
  scrub hare.
- **Gazelle** by [planeta-elefante](https://sketchfab.com/planeta-elefante), from
  [Sketchfab](https://sketchfab.com/3d-models/gazelle-cb987b6bd52f4811b452ca444205ce92). File: `springbok.glb`, standing
  in for the springbok.

## Textures

Ground and obstacle textures from [Poly Haven](https://polyhaven.com), [CC0](https://creativecommons.org/publicdomain/zero/1.0/)
(no attribution required; credited anyway), 1k diffuse maps in `assets/textures/` (the ground's six also at 2k in
`assets/textures/2k/`, for the Textures setting's High):

| File | Poly Haven asset | Author |
|---|---|---|
| grass.jpg | [Sparse Grass](https://polyhaven.com/a/sparse_grass) | Amal Kumar |
| earth.jpg | [Dirt](https://polyhaven.com/a/dirt) | Charlotte Baglioni |
| rock.jpg | [Rock 01](https://polyhaven.com/a/rock_01) | Rob Tuytel |
| sand.jpg | [Sand 01](https://polyhaven.com/a/sand_01) | Rob Tuytel |
| mud.jpg | [Brown Mud 03](https://polyhaven.com/a/brown_mud_03) | Rob Tuytel |
| gravel.jpg | [Gravel Floor](https://polyhaven.com/a/gravel_floor) | Jenelle van Heerden, Matterfield |
| concrete.jpg | [Concrete Floor 01](https://polyhaven.com/a/concrete_floor_01) (proving ground obstacles) | Rob Tuytel |
| bark.jpg | [Bark Brown 02](https://polyhaven.com/a/bark_brown_02) (proving ground logs) | Rob Tuytel |

Building materials, also Poly Haven CC0: the 1k diffuse and OpenGL normal maps made into 512 px detail and normal
maps by `tools/prepare_building_textures.py`, in `assets/textures/buildings/`:

| Material | Poly Haven asset | Author |
|---|---|---|
| brick | [Red Brick 03](https://polyhaven.com/a/red_brick_03) | Rob Tuytel |
| plaster | [White Stucco](https://polyhaven.com/a/white_stucco) | Amal Kumar |
| block | [Concrete Wall 002](https://polyhaven.com/a/t_concrete_wall_002) | Dimitrios Savva, Rico Cilliers |
| tile | [Grey Roof Tiles](https://polyhaven.com/a/grey_roof_tiles) | Rob Tuytel |
| iron | [Corrugated Iron](https://polyhaven.com/a/corrugated_iron) | Jenelle van Heerden, Dimitrios Savva |

## Scenery models

From [Poly Haven](https://polyhaven.com), CC0, reduced for real time in Blender (leaf cards, decimation)
and exported to `assets/models/foliage/`:

| File | Poly Haven asset | Author |
|---|---|---|
| tree_syringa.glb | [Tree Small 02](https://polyhaven.com/a/tree_small_02) (*Burkea africana*, wild syringa) | Rico Cilliers |
| tree_island.glb | [Island Tree 01](https://polyhaven.com/a/island_tree_01) (leaves reduced to quads per level, trunk and branches decimated: `tools/prepare_tree.py`; the Cape's trees) | Rob Tuytel, Rico Cilliers |
| boulder_karoo.glb | [Namaqualand Boulder 03](https://polyhaven.com/a/namaqualand_boulder_03) (with decimated BoulderMid and BoulderFar levels: `tools/prepare_boulder_lods.py`) | Dario Barresi, Jenelle van Heerden |
| pebble.glb | [Namaqualand Boulder 03](https://polyhaven.com/a/namaqualand_boulder_03) (decimated to 60 triangles and shrunk to 6 cm: `tools/prepare_pebble.py`; the stones strewn near the eye) | Dario Barresi, Jenelle van Heerden |
| grass_tuft.glb | [Grass Medium 02](https://polyhaven.com/a/grass_medium_02) (one tuft) | Rico Cilliers |
| shrub_rooibos.glb | [Wild Rooibos Bush](https://polyhaven.com/a/wild_rooibos_bush) (variant c, plus a decimated far version) | James Ray Cock, Jenelle van Heerden |
| rock_namaqua.glb | [Namaqualand Boulder 02](https://polyhaven.com/a/namaqualand_boulder_02) (decimated to 1.5k faces) | Greg Zaal, Rico Cilliers |
| aloe_quiver.glb | [Quiver Tree 02](https://polyhaven.com/a/quiver_tree_02) (decimated to 2.5k triangles, stands in for the pass's aloes) | Dario Barresi, Rico Cilliers |
| shrub_searsia.glb | [Searsia Lucida](https://polyhaven.com/a/searsia_lucida) (variant b: 14% of the leaves as 2x cards, wood decimated, plus a far version; the Cape's fynbos) | James Ray Cock, Jenelle van Heerden |
| rock_sandstone.glb | [Namaqualand Boulder 05](https://polyhaven.com/a/namaqualand_boulder_05) (decimated to 1.5k faces, tinted grey for the Cape's sandstone) | Jenelle van Heerden, Dario Barresi |

From [Sketchfab](https://sketchfab.com), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/),
reworked in Blender and exported to `assets/models/foliage/`:

- **Reed Plants Pack** by [Nicholas-3D](https://sketchfab.com/Nicholas-3D), from
  [Sketchfab](https://sketchfab.com/3d-models/bc77ea5218e44f2dbc23b2a4aef0c898). File: `restio.glb`, the
  Cape's restios: the five reeds stretched thin and gathered into a 12-stem clump (2.1k triangles) and a
  5-stem far version (0.9k), stems decimated, textures cut to 512/256.
- **Protea 3D** by [adammichaelwilson](https://sketchfab.com/adammichaelwilson), from
  [Sketchfab](https://sketchfab.com/3d-models/b2621d1c54bc44d68c3f1539777c0515). File: `protea_coastal.glb`,
  the coastal bush: the 853k-triangle scan (ground removed) rendered into a 1k atlas and rebuilt as
  leaf-clump cards (2.2k triangles, and a 0.5k far version), plus a 92-triangle knee-high mound of the same
  cards for the fynbos scrub.

Impostor atlases in `assets/scenery/` are 8 azimuth renders of tree_syringa.glb, tree_island.glb, shrub_rooibos.glb,
shrub_searsia.glb, restio.glb and protea_coastal.glb (the bush and the scrub mound).

## Map data

Place names and fuel stations (`assets/maps/*/places.json`, `tools/import_places.py`) and the road network
(`assets/maps/*/roads.json`, `tools/import_roads.py`), lakes, dams and rivers (`assets/maps/*/water.json`,
`tools/import_water.py`), the Swartberg and Oxford maps' OSM buildings, Swartberg's landuse and
waterways (`assets/maps/swartberg/buildings.json`, `assets/maps/oxford/buildings.json`, `landuse.json`; `tools/import_buildings.py`,
`tools/import_landuse.py`), via the
[Overpass API](https://overpass-api.de): © [OpenStreetMap](https://www.openstreetmap.org/copyright)
contributors, available under the [Open Database License (ODbL)](https://opendatacommons.org/licenses/odbl/).
The Tab map shows "© OpenStreetMap contributors" in its corner.

Building footprints (`assets/maps/swartberg/buildings.json` and `assets/maps/oxford/buildings.json`, those not in OpenStreetMap, and the Cape's, which
`tools/fetch_ms_buildings.py` and `tools/import_buildings.py` generate locally rather than commit):
[Microsoft Global ML Building Footprints](https://github.com/microsoft/GlobalMLBuildingFootprints),
© Microsoft, available under the [Open Database License (ODbL)](https://opendatacommons.org/licenses/odbl/).
Simplified, deduplicated against OSM's and classified by `tools/import_buildings.py`; the derived
buildings.json is offered under the same licence.

## Elevation data

- **Sani Pass** (`assets/maps/sani/`): Copernicus DEM GLO-30, resampled by `tools/import_dem.py`.
  Contains modified Copernicus DEM data (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH
  2014-2018, provided under COPERNICUS by the European Union and ESA; all rights reserved. Fetched from
  the public [AWS Open Data bucket](https://registry.opendata.aws/copernicus-dem/).
- **Cape Peninsula** (`assets/maps/cape/`): the same source and terms, four GLO-30 tiles (S34/S35,
  E018/E019); the seabed is made up from the distance to the shore by `tools/import_dem.py --sea`.
- **Prince Albert and the Swartberg Pass** (`assets/maps/swartberg/`): the same source and terms, 64 km
  round (-33.30, 21.92).
- **Prince Edward Islands** (`assets/maps/marion/`): the same source and terms, 64 km round (-46.78, 37.80),
  Marion and Prince Edward Island (tiles S47 E037/E038; the bucket has no S48 tile, open ocean); seabed as the
  Cape's. Its paths, tarns and the base's buildings are OpenStreetMap's (above).

- **Oxford** (`assets/maps/oxford/`): the same source and terms, 16 km round (51.752, -1.2577), tile N51 W002;
  the roofs and treetops taken off by `tools/import_dem.py --dtm` (GLO-30 is a surface model).

## Music

- **80s Synthwave** by atlasaudio, licensed under Creative Commons: `assets/audio/music/atlasaudio-80s-synthwave.mp3`,
  the title screen's music.

## Fonts

- **Cinzel** by Natanael Gama (The Cinzel Project Authors, [github.com/NDISCOVER/Cinzel](https://github.com/NDISCOVER/Cinzel)),
  via [Google Fonts](https://fonts.google.com/specimen/Cinzel), licensed under the
  [SIL Open Font License 1.1](assets/fonts/Cinzel-OFL.txt): `assets/fonts/Cinzel.ttf`, the cutscenes' titles.

## Software

Fetched at build time by CMake, not kept in this repository:

- [bgfx](https://github.com/bkaradzic/bgfx) (with bx and bimg) by Branimir Karadžić, via
  [bgfx.cmake](https://github.com/bkaradzic/bgfx.cmake): BSD 2-Clause.
- [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwé: MIT.
- [GLFW](https://www.glfw.org): zlib/libpng.
- [Dear ImGui](https://github.com/ocornut/imgui) by Omar Cornut and [ImPlot](https://github.com/epezent/implot) by
  Evan Pezent: MIT.
- [miniaudio](https://github.com/mackron/miniaudio) by David Reid: public domain or MIT-0.
- [cgltf](https://github.com/jkuhlmann/cgltf) by Johannes Kuhlmann (bundled with bgfx): MIT.
