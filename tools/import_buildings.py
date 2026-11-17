# Writes assets/maps/<name>/buildings.json, the map's buildings, from two footprint sources:
#   python3 -I tools/import_buildings.py swartberg [--fetch]
#   python3 -I tools/import_buildings.py cape     (no streets box: Microsoft's alone, ~1.2 M, see NOTES.md)
#
# - OpenStreetMap buildings in the map.json "roads" "streets" box: .cache/osm/<name>_buildings.json, an Overpass
#   `nwr[building](box); out geom;` (fetched only with --fetch), with their tags: type and name;
# - Microsoft's Global ML Building Footprints over the whole map: .cache/buildings/<name>_ms.geojsonl, one GeoJSON
#   polygon a line (cut from the dataset's quadkey CSVs; heights are -1, unknown, here). ODbL, see CREDITS.md.
# - and in its "tall" box (a city centre's towers), OSM's buildings tagged with a height or levels:
#   .cache/osm/<name>_tall.json, fetched only with --fetch, so the skyline stands (Microsoft's footprints have none).
# OSM wins where they overlap: a Microsoft footprint whose centre lies in an OSM one (or holds an OSM one's centre)
# is dropped. Footprints are simplified (Douglas-Peucker 0.3 m), counter-clockwise seen from above (+Y), in the
# map's metres (tools/import_places.py's projection), 0.1 m.
#
# buildings.json: {"kinds": [...], "buildings": [[kind, levels, name, x0, z0, x1, z1, ...], ...]}
#   kind indexes KINDS: house (plastered walls, a pitched iron roof), shop (the same, bigger, in town), shed
#   (corrugated iron all over), church (a steeple), tank (a round reservoir); levels 1-2 (OSM's, else 2 for some
#   of the big ones on Church Street, the main street; OSM's height / 3.5 m where that's more), at most 60 (the game
#   draws 7 and up as towers; map.json "buildings" "levels": an untagged house or shop's, default 1); name "" unless OSM has one.
# A Microsoft footprint gets its kind from where it stands: in a town (6+ buildings within 100 m) a house or, over
# 400 m2, a shop; out on a farm a house, or a shed when it is under 40 m2 or over 180 m2.
# Data (c) OpenStreetMap contributors, ODbL; Microsoft Global ML Building Footprints, ODbL.
import itertools
import json
import math
import os
import sys
import urllib.parse
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from import_places import OVERPASS, ROOT, project  # noqa: E402
from import_roads import simplify  # noqa: E402

KINDS = ["house", "shop", "shed", "church", "tank"]
SHEDS = {"shed", "barn", "farm_auxiliary", "industrial", "warehouse", "garage", "garages", "greenhouse", "stable",
	"cowshed", "hangar", "roof", "carport"}
SHOPS = {"retail", "commercial", "hotel", "office", "public", "school", "hospital", "civic", "supermarket"}


def fetch_osm(name, box, suffix="buildings", filters=""):
	path = os.path.join(ROOT, ".cache", "osm", f"{name}_{suffix}.json")
	if not os.path.exists(path):
		if "--fetch" not in sys.argv:
			print(f"{path} missing: Microsoft's footprints alone (--fetch queries Overpass for it)")
			return []
		bbox = ','.join(f'{v:.4f}' for v in box)
		query = f"[out:json][timeout:180];(" + "".join(f"nwr[building]{f}({bbox});" for f in (filters or [""])) + ");out geom;"
		request = urllib.request.Request(OVERPASS, urllib.parse.urlencode({"data": query}).encode(),
			headers={"User-Agent": "offroad-sim buildings (tools/import_buildings.py, one query per map)"})
		print("querying Overpass for the buildings")
		with urllib.request.urlopen(request, timeout=240) as response:
			data = response.read()
		with open(path, "wb") as f:
			f.write(data)
	with open(path, encoding="utf-8") as f:
		return json.load(f)["elements"]


def area(poly):
	"""Signed, + counter-clockwise seen from above: x is west, so the (x, z) plane is mirrored."""
	return -0.5 * sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1] for i in range(len(poly)))


def centre(poly):
	return sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)


def inside(p, poly):
	x, z = p
	hit = False
	for i in range(len(poly)):
		(ax, az), (bx, bz) = poly[i - 1], poly[i]
		if (az > z) != (bz > z) and x < ax + (z - az) * (bx - ax) / (bz - az):
			hit = not hit
	return hit


def footprint(lat0, lon0, latlons):
	"""Projected, unclosed, simplified, counter-clockwise; None if degenerate."""
	poly = [project(lat0, lon0, lat, lon) for lat, lon in latlons]
	if len(poly) > 1 and poly[0] == poly[-1]:
		poly.pop()
	if len(poly) < 3:
		return None
	# A ring in two halves, at the point furthest from the first (Douglas-Peucker wants distinct ends).
	k = max(range(len(poly)), key=lambda i: math.hypot(poly[i][0] - poly[0][0], poly[i][1] - poly[0][1]))
	poly = simplify(poly[:k + 1], 0.3)[:-1] + simplify(poly[k:] + [poly[0]], 0.3)[:-1]
	if len(poly) < 3 or abs(area(poly)) < 4.0:
		return None
	return poly if area(poly) > 0 else poly[::-1]


def main():
	name = sys.argv[1]
	out_dir = os.path.join(ROOT, "assets", "maps", name)
	with open(os.path.join(out_dir, "map.json"), encoding="utf-8") as f:
		meta = json.load(f)
	lat0, lon0, half = meta["lat"], meta["lon"], 0.5 * meta["size"]
	box = meta["roads"].get("streets")  # no streets box (the cape): Microsoft's footprints alone
	tall = meta.get("buildings", {}).get("tall")  # a city centre: OSM's buildings with a height, for the skyline
	storeys = meta.get("buildings", {}).get("levels", 1)  # an untagged house or shop's (England's terraces: 2)

	osm = []  # (kind, levels, name, poly)
	elements = fetch_osm(name, box) if box else []
	if tall:
		elements += fetch_osm(name, tall, "tall", ['["height"]', '["building:levels"]'])
	ids = set()
	for e in elements:
		if (e["type"], e["id"]) in ids:  # in both queries
			continue
		ids.add((e["type"], e["id"]))
		tags = e.get("tags", {})
		rings = [e.get("geometry")] if e["type"] == "way" else \
			[m["geometry"] for m in e.get("members", []) if m.get("role") == "outer" and "geometry" in m]
		for ring in rings:
			poly = ring and footprint(lat0, lon0, [(g["lat"], g["lon"]) for g in ring])
			if not poly:
				continue
			building = tags.get("building", "yes")
			kind = "church" if tags.get("amenity") == "place_of_worship" or building in ("church", "chapel", "cathedral") else \
				"tank" if tags.get("man_made") in ("storage_tank", "reservoir_covered", "silo") else \
				"shed" if building in SHEDS else \
				"shop" if building in SHOPS or "shop" in tags or tags.get("amenity") or tags.get("tourism") else "house"
			try:
				levels = int(float(tags.get("building:levels", "0")))
			except ValueError:
				levels = 0
			try:  # "92", "92 m": a storey ~3.5 m
				levels = max(levels, round(float(tags.get("height", "0").split()[0]) / 3.5))
			except (ValueError, IndexError):
				pass
			osm.append([kind, levels, tags.get("name", ""), poly])

	ms = []
	ms_path = os.path.join(ROOT, ".cache", "buildings", name + "_ms.geojsonl")
	if not os.path.exists(ms_path):  # Marion: Microsoft's dataset doesn't reach it, OSM has every building
		print(f"{ms_path} missing: OSM's footprints alone")
	with open(ms_path, encoding="utf-8") if os.path.exists(ms_path) else open(os.devnull) as f:
		for line in f:
			ring = json.loads(line)["geometry"]["coordinates"][0]
			poly = footprint(lat0, lon0, [(lat, lon) for lon, lat in ring])
			if poly and all(abs(c) < half for c in centre(poly)):
				ms.append(poly)
	# OSM first: a Microsoft footprint overlapping one goes (a 64 m grid of OSM footprints keeps this quick).
	grid = {}
	for b in osm:
		c = centre(b[3])
		grid.setdefault((int(c[0] // 64), int(c[1] // 64)), []).append(b[3])
	def overlaps(poly):
		c = centre(poly)
		gx, gz = int(c[0] // 64), int(c[1] // 64)
		return any(inside(c, o) or inside(centre(o), poly) for i in (-1, 0, 1) for j in (-1, 0, 1) for o in grid.get((gx + i, gz + j), []))
	ms = [p for p in ms if not overlaps(p)]

	# Town or farm, by how many buildings stand within 100 m.
	everything = [b[3] for b in osm] + ms
	cells = {}
	for p in everything:
		c = centre(p)
		cells.setdefault((int(c[0] // 100), int(c[1] // 100)), []).append(c)
	def in_town(c):
		"""More than 6 within 100 m (itself among them); stops at the 7th (a city's cells hold hundreds)."""
		gx, gz = int(c[0] // 100), int(c[1] // 100)
		near = (1 for i in (-1, 0, 1) for j in (-1, 0, 1) for o in cells.get((gx + i, gz + j), [])
			if (o[0] - c[0]) ** 2 + (o[1] - c[1]) ** 2 < 100 * 100)
		return sum(itertools.islice(near, 7)) > 6
	buildings, from_osm = osm, len(osm)
	for p in ms:
		a = area(p)
		town = in_town(centre(p))
		kind = ("shop" if a > 400 else "house") if town else "shed" if a < 40 or a > 180 else "house"
		buildings.append([kind, 0, "", p])

	# A few double-storey buildings on the main street: big ones within 30 m of Church Street, one in three.
	street = []
	if box and os.path.exists(os.path.join(ROOT, ".cache", "osm", name + "_streets.json")):
		with open(os.path.join(ROOT, ".cache", "osm", name + "_streets.json"), encoding="utf-8") as f:
			street = [project(lat0, lon0, g["lat"], g["lon"]) for e in json.load(f)["elements"]
				if e["type"] == "way" and e["tags"].get("name") in ("Church Street", "Kerkstraat") for g in e["geometry"]]
	for i, b in enumerate(buildings):
		if b[1] == 0 and b[0] in ("house", "shop") and area(b[3]) > 120 and i % 3 == 0:
			c = centre(b[3])
			if any(math.hypot(c[0] - x, c[1] - z) < 30 for x, z in street):
				b[1] = 2
		b[1] = min(max(b[1], storeys if b[0] in ("house", "shop") else 1), 60)

	buildings.sort(key=lambda b: (centre(b[3])[1], centre(b[3])[0]))
	path = os.path.join(out_dir, "buildings.json")
	with open(path, "w", encoding="utf-8") as f:
		f.write('{"kinds": ' + json.dumps(KINDS) + ',\n"buildings": [\n' + ",\n".join(
			json.dumps([KINDS.index(k), lv, nm] + [round(c, 1) for p in poly for c in p], ensure_ascii=False, separators=(",", ":"))
			for k, lv, nm, poly in buildings) + "]}\n")
	counts = {k: sum(b[0] == k for b in buildings) for k in KINDS}
	print(f"{path}: {len(buildings)} buildings ({from_osm} OSM, {len(ms)} Microsoft), {counts},"
		f" {sum(b[1] == 2 for b in buildings)} double-storey, {sum(b[1] >= 7 for b in buildings)} towers, {os.path.getsize(path) // 1024} KB")


if __name__ == "__main__":
	main()
