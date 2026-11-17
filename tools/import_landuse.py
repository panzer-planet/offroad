# Writes assets/maps/<name>/landuse.json, the cultivated land and the water lines, from OpenStreetMap:
#   python3 -I tools/import_landuse.py swartberg
#
# From the map.json "roads" "streets" box's cached Overpass queries (fetched if missing):
#   .cache/osm/core_landuse.json  `way[landuse](box); out geom;`: farmland and meadow (irrigated lucerne),
#                                 orchards (olives where tagged trees=olive_trees), vineyards;
#   .cache/osm/core_water.json    `way[waterway](box); way[natural=water](box); out geom;`: the canals and ditches
#                                 (Prince Albert's leiwater furrows) and the streams and rivers, as lines.
# landuse.json, in the map's metres (tools/import_places.py's projection) to 0.1 m:
#   "kinds": [...], "areas": [[kind, x0, z0, x1, z1, ...], ...]   outer rings, kind indexes KINDS
#   "water": [[x0, z0, x1, z1, ...], ...]                         the water lines, Douglas-Peucker 2 m
# The game (world.cpp) rasterises both onto an 8 m grid: scenery and grass by landuse, trees along the water.
# Data (c) OpenStreetMap contributors, ODbL.
import json
import os
import sys
import urllib.parse
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from import_places import OVERPASS, ROOT, project  # noqa: E402
from import_roads import simplify  # noqa: E402

KINDS = ["farmland", "orchard", "olive", "vineyard"]
WATER = {"canal", "ditch", "stream", "river", "drain"}


def fetch(what, query):
	path = os.path.join(ROOT, ".cache", "osm", f"core_{what}.json")
	if not os.path.exists(path):
		request = urllib.request.Request(OVERPASS, urllib.parse.urlencode({"data": query}).encode(),
			headers={"User-Agent": "offroad-sim landuse (tools/import_landuse.py, one query per map)"})
		print("querying Overpass for", what)
		with urllib.request.urlopen(request, timeout=240) as response:
			data = response.read()
		with open(path, "wb") as f:
			f.write(data)
	with open(path, encoding="utf-8") as f:
		return json.load(f)["elements"]


def main():
	name = sys.argv[1]
	out_dir = os.path.join(ROOT, "assets", "maps", name)
	with open(os.path.join(out_dir, "map.json"), encoding="utf-8") as f:
		meta = json.load(f)
	lat0, lon0 = meta["lat"], meta["lon"]
	box = ",".join(f"{v:.4f}" for v in meta["roads"]["streets"])
	areas, water = [], []
	for e in fetch("landuse", f"[out:json][timeout:180];way[landuse]({box});out geom;"):
		tags = e.get("tags", {})
		use = tags.get("landuse")
		kind = "olive" if use == "orchard" and "olive" in tags.get("trees", "") else \
			"farmland" if use == "meadow" else use
		if kind in KINDS and e.get("geometry"):
			ring = [project(lat0, lon0, g["lat"], g["lon"]) for g in e["geometry"]]
			areas.append([KINDS.index(kind)] + [round(c, 1) for p in ring[:-1] for c in p])
	for e in fetch("water", f"[out:json][timeout:180];(way[waterway]({box});way[natural=water]({box}););out geom;"):
		if e.get("tags", {}).get("waterway") in WATER and e.get("geometry"):
			line = simplify([project(lat0, lon0, g["lat"], g["lon"]) for g in e["geometry"]], 2.0)
			water.append([round(c, 1) for p in line for c in p])
	path = os.path.join(out_dir, "landuse.json")
	with open(path, "w", encoding="utf-8") as f:
		f.write('{"kinds": ' + json.dumps(KINDS) + ',\n"areas": [\n' + ",\n".join(json.dumps(a, separators=(",", ":")) for a in areas)
			+ '],\n"water": [\n' + ",\n".join(json.dumps(w, separators=(",", ":")) for w in water) + "]}\n")
	print(f"{path}: {len(areas)} areas ({', '.join(f'{sum(a[0] == i for a in areas)} {k}' for i, k in enumerate(KINDS))}),"
		f" {len(water)} water lines, {os.path.getsize(path) // 1024} KB")


if __name__ == "__main__":
	main()
