# Writes assets/maps/<name>/water.json, the lakes, dams and rivers, from OpenStreetMap:
#   python3 -I tools/import_water.py swartberg
#
# From .cache/osm/<name>_inland_water.json, an Overpass `out geom` of the map's square:
#   (way[natural=water]; relation[natural=water]; way[landuse=reservoir]; way[waterway~"river|stream|canal|dam"]);
# water.json, in the map's metres (tools/import_places.py's projection) to 0.1 m:
#   "lakes": [[[x0, z0, x1, z1, ...], ...], ...]   each body's rings (outer and inner, inside by even-odd), Douglas-Peucker 1.5 m
#   "rivers": [[width, dry, x0, z0, x1, z1, ...], ...]   waterway=river lines in flow direction; dry 1 if intermittent or seasonal
# Lakes are natural=water (reservoirs, dams, lakes, ponds, vleis, lagoons, untagged) of 600 m2 or more; not wastewater,
# basins (mostly dry stormwater ponds), harbours (the sea), rivers' own areas (their banks run downhill: the lines carry
# them), canals, wetlands or pools. Streams and canals aren't kept (the cape's 1900 streams; furrows are landuse.json's).
# The game (world.cpp) gives each lake a level from the ground round its shore and carves its bed.
# Data (c) OpenStreetMap contributors, ODbL.
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from import_places import ROOT, project  # noqa: E402
from import_roads import simplify  # noqa: E402

SKIP = {"wastewater", "basin", "harbour", "river", "canal", "tidal_channel", "wetland", "pool", "stream", "drain",
	"lock", "fountain", "reflecting_pool", "water_hazard", "moat", "fish_pass"}
MIN_AREA = 600.0  # m2
WIDTH = {False: 8.0, True: 12.0}  # m, a river without a width tag: flowing, or a dry sandy bed (wider)


def area(ring):
	return 0.5 * (sum(ring[i][0] * ring[i + 1][1] - ring[i + 1][0] * ring[i][1] for i in range(len(ring) - 1)))


def join(lines):
	"""Member ways (lists of nodes) into closed rings, by their shared ends; unclosable pieces dropped."""
	lines = [list(l) for l in lines if len(l) > 1]
	rings = []
	while lines:
		ring = lines.pop()
		while ring[0] != ring[-1]:
			for i, l in enumerate(lines):
				if l[0] == ring[-1]:
					ring += l[1:]
				elif l[-1] == ring[-1]:
					ring += l[-2::-1]
				else:
					continue
				lines.pop(i)
				break
			else:
				break
		if ring[0] == ring[-1] and len(ring) > 3:
			rings.append(ring)
	return rings


def main():
	name = sys.argv[1]
	out_dir = os.path.join(ROOT, "assets", "maps", name)
	with open(os.path.join(out_dir, "map.json"), encoding="utf-8") as f:
		meta = json.load(f)
	lat0, lon0 = meta["lat"], meta["lon"]
	with open(os.path.join(ROOT, ".cache", "osm", f"{name}_inland_water.json"), encoding="utf-8") as f:
		elements = json.load(f)["elements"]

	def xz(geometry):
		return [project(lat0, lon0, g["lat"], g["lon"]) for g in geometry]

	lakes, rivers, small = [], [], 0
	for e in elements:
		tags = e.get("tags", {})
		if tags.get("waterway") == "river" and e["type"] == "way" and e.get("geometry"):
			dry = tags.get("intermittent") == "yes" or tags.get("seasonal") == "yes"
			try:
				width = float(tags.get("width", "").split()[0])
			except (ValueError, IndexError):
				width = WIDTH[dry]
			line = simplify(xz(e["geometry"]), 2.0)
			rivers.append([round(width, 1), int(dry)] + [round(c, 1) for p in line for c in p])
			continue
		if not (tags.get("natural") == "water" or tags.get("landuse") == "reservoir") or tags.get("water") in SKIP \
				or "waterway" in tags:
			continue
		if e["type"] == "way" and e.get("geometry"):
			rings = join([[(g["lat"], g["lon"]) for g in e["geometry"]]])
		elif e["type"] == "relation":
			rings = join([[(g["lat"], g["lon"]) for g in m["geometry"]] for m in e["members"]
				if m["type"] == "way" and m.get("geometry") and m.get("role") in ("outer", "inner")])
		else:
			continue
		rings = [[project(lat0, lon0, lat, lon) for lat, lon in r] for r in rings]
		# Outer rings add, inner ones (islands) take away: their areas have opposite signs only by luck, so by size.
		outer = max((abs(area(r)) for r in rings), default=0.0)
		if outer - sum(abs(area(r)) for r in rings if abs(area(r)) < outer) < MIN_AREA:
			small += 1
			continue
		# Simplified open (a closed ring's ends are one point: Douglas-Peucker would keep nothing), then closed again.
		lakes.append([[round(c, 1) for p in simplify(r[:-1], 1.5) + r[:1] for c in p] for r in rings])
	path = os.path.join(out_dir, "water.json")
	with open(path, "w", encoding="utf-8") as f:
		f.write('{"lakes": [\n' + ",\n".join(json.dumps(l, separators=(",", ":")) for l in lakes)
			+ '],\n"rivers": [\n' + ",\n".join(json.dumps(r, separators=(",", ":")) for r in rivers) + "]}\n")
	length = sum(math.hypot(r[i + 2] - r[i], r[i + 3] - r[i + 1]) for r in rivers for i in range(2, len(r) - 2, 2))
	print(f"{path}: {len(lakes)} lakes ({small} under {MIN_AREA:.0f} m2 left out), {len(rivers)} rivers "
		f"({sum(r[1] for r in rivers)} dry), {length / 1000:.0f} km, {os.path.getsize(path) // 1024} KB")


if __name__ == "__main__":
	main()
