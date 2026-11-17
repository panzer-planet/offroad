# Writes assets/maps/<name>/roads.json, the road network, from OpenStreetMap:
#   python3 -I tools/import_roads.py cape [out.json]   (out.json in place of the map's roads.json: to compare)
#
# Which roads, per map in map.json "roads" (each key optional, the defaults here):
#   "classes": OSM highway classes kept with their _link roads (CLASSES: motorway, trunk, primary, secondary),
#              the rule that works anywhere on earth; "path" and "footway" here are kept as tracks;
#   "refs":    a regex; a way of any road class (ROADS: not tracks, residential or service) whose ref has a matching
#              token ("N2;M3" splits on ';') is kept too: "^[NMRP][0-9]" for South Africa's numbered routes, which
#              OSM often tags tertiary or unclassified (gravel P roads);
#   "include": refs, names ("Sani Pass", which has no ref) or "way/<OSM id>" (a gap no name covers) on top;
#   "streets": [south, west, north, east], a box (degrees) where every street and track is kept too (STREETS:
#              residential, living_street, unclassified, tertiary, service but driveways, track), whole even where
#              they run on out of it: a small town and its farms (Prince Albert and the Swartberg Pass). Untagged,
#              they are gravel (a Karoo town's side streets mostly are) and tracks are dirt whatever they say.
# One Overpass query per map, cached in .cache/roads/<name>.json (gitignored; delete it to fetch again, also
# after changing "roads"), and one for the streets box, cached in .cache/osm/<name>_streets.json (every highway way
# in it). The projection and the square are tools/import_places.py's.
#
# roads.json, positions in the map's metres to 0.1 m (OSM's own accuracy is a few metres, but whole metres zigzag
# the short segments of a bend by up to ~10 degrees, which the game's corner rounding would follow):
#   "nodes": [[x, z], ...]          graph nodes: junctions (shared by 2+ kept ways), dead ends, cuts at the map
#                                   edge and where the way's attributes change; an edge's a/b index this list
#   "ways": [[...], ...]            the attribute sets edges share, in the order of "wayFields": ref, name,
#                                   highway (OSM class), surface (paved|gravel|dirt), oneway, lanes (0 unknown),
#                                   maxspeed (km/h), bridge, tunnel, roundabout (0|1), layer (a bridge's
#                                   OSM layer, else 0: which of two crossing bridges is on top)
#   "edges": [[a, b, way, x, z, x, z, ...], ...]   the polyline between nodes a and b, without them (they
#                                   are the ends), Douglas-Peucker simplified to TOLERANCE; a oneway runs a -> b
#   "controls": [[kind, x, z, edge], ...]   kind indexes CONTROLS (stop, give_way, traffic_signals,
#                                   mini_roundabout): the junction controls on the kept roads
# Data (c) OpenStreetMap contributors, ODbL; see CREDITS.md.
import json
import math
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from import_places import EARTH_DEG, OVERPASS, ROOT, project  # noqa: E402

CLASSES = ["motorway", "trunk", "primary", "secondary"]
ROADS = {"motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "road"}  # and their _links
STREETS = ROADS | {"residential", "living_street", "service", "track"}  # inside "streets"
CONTROLS = ("stop", "give_way", "traffic_signals", "mini_roundabout")
# km/h when untagged: South African limits by class, town streets 60, gravel 80 at most, tracks 40, yards 30;
# ponytail: a main road through a town isn't told apart from the open road.
SPEED = {"motorway": 120, "trunk": 120, "primary": 100, "secondary": 100, "tertiary": 80, "residential": 60,
	"living_street": 20, "service": 30, "track": 40}
PAVED = {"asphalt", "paved", "concrete", "chipseal", "paving_stones", "sett", "concrete:plates", "cobblestone"}
GRAVEL = {"gravel", "fine_gravel", "compacted", "unpaved", "pebblestone"}
TOLERANCE = 1.0  # m, Douglas-Peucker: the game rounds each corner into an arc, so the points left must describe
# the bends (at 3 m a curve's chords cut it by up to 3 m, and so did the arcs); 1 m: +50 % points, +40 % file
MARGIN = 500.0  # m kept past the map's edge


def fetch(name, bbox, rule):
	path = os.path.join(ROOT, ".cache", "roads", name + ".json")
	if not os.path.exists(path):
		names = "|".join(re.escape(n) for n in rule["include"] if not n.startswith("way/"))
		ids = ",".join(n[4:] for n in rule["include"] if n.startswith("way/"))
		extra = (f'way[highway][name~"^({names})$"]({bbox});' if names else "") + (f"way(id:{ids});" if ids else "")
		extra += f"way[highway][ref]({bbox});" if rule["refs"] or rule["include"] else ""  # included refs too
		query = f"""[out:json][timeout:180];
(way[highway~"^({'|'.join(rule['classes'])})(_link)?$"]({bbox}); {extra})->.r;
.r out body geom;
node(w.r)[highway~"^({'|'.join(CONTROLS)})$"];
out;"""
		request = urllib.request.Request(OVERPASS, urllib.parse.urlencode({"data": query}).encode(),
			headers={"User-Agent": "offroad-sim road network (tools/import_roads.py, one query per map)"})
		for attempt in range(4):  # the public server answers 429/502/504 when busy: wait and ask again
			print("querying Overpass for", name)
			try:
				with urllib.request.urlopen(request, timeout=240) as response:
					data = response.read()
				break
			except urllib.error.HTTPError as error:
				if error.code not in (429, 502, 504) or attempt == 3:
					raise
				time.sleep(60)
		os.makedirs(os.path.dirname(path), exist_ok=True)
		with open(path, "wb") as f:
			f.write(data)
	with open(path, encoding="utf-8") as f:
		return json.load(f)["elements"]


def fetch_streets(name, box):
	"""Every highway way in the streets box, with its whole geometry."""
	path = os.path.join(ROOT, ".cache", "osm", name + "_streets.json")
	if not os.path.exists(path):
		query = f"[out:json][timeout:180];way[highway]({','.join(f'{v:.4f}' for v in box)});out geom;"
		request = urllib.request.Request(OVERPASS, urllib.parse.urlencode({"data": query}).encode(),
			headers={"User-Agent": "offroad-sim streets (tools/import_roads.py, one query per map)"})
		print("querying Overpass for the streets")
		with urllib.request.urlopen(request, timeout=240) as response:
			data = response.read()
		os.makedirs(os.path.dirname(path), exist_ok=True)
		with open(path, "wb") as f:
			f.write(data)
	with open(path, encoding="utf-8") as f:
		return [e | {"street": True} for e in json.load(f)["elements"]]


def kept(way, rule):
	tags = way["tags"]
	highway = tags.get("highway", "").removesuffix("_link")
	if way.get("street") and highway in STREETS:
		return tags.get("service") not in ("driveway", "parking_aisle", "drive-through")
	if highway not in ROADS and highway not in rule["classes"]:
		return False
	refs = [r.strip() for r in tags.get("ref", "").split(";")]
	include = rule["include"]
	return highway in rule["classes"] or any((rule["refs"] and re.match(rule["refs"], r)) or r in include for r in refs) \
		or tags.get("name") in include or f"way/{way['id']}" in include


def attributes(tags, street=False):
	# Footpaths (a map's "classes" may keep them: Marion has no roads, only the paths between its huts) are driven as tracks.
	highway = "track" if tags["highway"] in ("path", "footway") else tags["highway"]
	# Numbered routes are sealed unless tagged (SA P roads often aren't); streets as the header says.
	numbered = re.match(r"[NMRP][0-9]", tags.get("ref", ""))
	minor = street and not numbered and highway.removesuffix("_link") not in CLASSES
	surface = tags.get("surface", "gravel" if minor else "dirt" if highway == "track" else "asphalt")
	surface = "paved" if surface in PAVED else "gravel" if surface in GRAVEL else "dirt"
	surface = "dirt" if highway == "track" and surface != "paved" else surface
	speed = re.match(r"\s*(\d+)\s*(mph)?", tags.get("maxspeed", ""))
	maxspeed = round(int(speed[1]) * (1.609 if speed[2] else 1)) if speed else \
		min(80, SPEED.get(highway.removesuffix("_link"), 80)) if surface != "paved" else SPEED.get(highway.removesuffix("_link"), 60)
	lanes = re.match(r"\s*(\d+)", tags.get("lanes", ""))
	roundabout = tags.get("junction") in ("roundabout", "circular")
	oneway = tags.get("oneway", "")
	bridge = tags.get("bridge", "no") != "no"
	layer = re.match(r"\s*(-?\d+)", tags.get("layer", "")) if bridge else None  # elsewhere it would only split edges
	return {"ref": tags.get("ref", ""), "name": tags.get("name", ""), "highway": highway, "surface": surface,
		"oneway": int(oneway in ("yes", "1", "true", "-1") or (highway == "motorway" and oneway != "no") or roundabout),
		"lanes": int(lanes[1]) if lanes else 0, "maxspeed": maxspeed,
		"bridge": int(bridge), "tunnel": int(tags.get("tunnel", "no") != "no"),
		"roundabout": int(roundabout), "layer": int(layer[1]) if layer else 0}


def simplify(points, tolerance):
	"""Douglas-Peucker on [(x, z)], ends kept. A loop's ends coincide: with no chord to measure from, the distance
	is to the end (to a zero-length chord every point measured 0 and a loop lost all its points)."""
	keep = [False] * len(points)
	keep[0] = keep[-1] = True
	stack = [(0, len(points) - 1)]
	while stack:
		i, j = stack.pop()
		(ax, az), (bx, bz) = points[i], points[j]
		length = math.hypot(bx - ax, bz - az)
		far, best = tolerance, -1
		for k in range(i + 1, j):
			d = abs((bx - ax) * (az - points[k][1]) - (ax - points[k][0]) * (bz - az)) / length if length > 1e-6 \
				else math.hypot(points[k][0] - ax, points[k][1] - az)
			if d > far:
				far, best = d, k
		if best >= 0:
			keep[best] = True
			stack += [(i, best), (best, j)]
	return [p for p, k in zip(points, keep) if k]


def count(runs):
	"""OSM node -> how often kept runs use it, an end counting 2 (always a graph node)."""
	uses = {}
	for _, run in runs:
		for n, _, _ in run[1:-1]:
			uses[n] = uses.get(n, 0) + 1
		for n, _, _ in (run[0], run[-1]):
			uses[n] = uses.get(n, 0) + 2
	return uses


def merge(runs, uses):
	"""Joins runs meeting end to end at a node nothing else uses, with the same attributes (OSM splits ways
	on tags not kept here), so the graph has fewer, longer edges."""
	alive = [True] * len(runs)
	at = {}  # OSM node -> the runs ending there
	for i, (_, run) in enumerate(runs):
		for n in (run[0][0], run[-1][0]):
			at.setdefault(n, []).append(i)
	for i in range(len(runs)):
		while alive[i]:
			attrs, run = runs[i]
			n = run[-1][0]
			others = [j for j in at[n] if j != i and alive[j]]
			if uses[n] != 4 or run[0][0] == n or len(others) != 1 or runs[others[0]][0] != attrs:
				break
			j = others[0]
			other = runs[j][1] if runs[j][1][0][0] == n else None if attrs["oneway"] else runs[j][1][::-1]
			if not other or other[0][0] != n:
				break
			runs[i] = (attrs, run + other[1:])
			alive[j] = False
			at[other[-1][0]] = [i if k == j else k for k in at[other[-1][0]]]
	return [r for r, a in zip(runs, alive) if a]


def build(elements, lat0, lon0, size, rule):
	"""The graph: nodes (graph node ids -> xz), ways (attribute lists), edges, controls."""
	half = 0.5 * size + MARGIN
	runs = []  # (attributes, [(osm id, x, z)]) inside the square, ways cut where they leave it
	for e in elements:
		if e["type"] != "way" or not kept(e, rule):
			continue
		attrs = attributes(e["tags"], e.get("street", False))
		points = [(n, *project(lat0, lon0, g["lat"], g["lon"])) for n, g in zip(e["nodes"], e["geometry"])]
		points = [p for k, p in enumerate(points) if k == 0 or p[0] != points[k - 1][0]]  # a node repeated: once
		if e["tags"].get("oneway") == "-1":
			points.reverse()
		run = []
		for p in points + [None]:
			if p and abs(p[1]) <= half and abs(p[2]) <= half:
				run.append(p)
			else:
				if len(run) > 1:
					runs.append((attrs, run))
				run = []
	runs = merge(runs, count(runs))
	uses = count(runs)
	index, nodes, ways, way_index, edges, edge_of = {}, [], [], {}, [], {}

	def node(n, x, z):
		if n not in index:
			index[n] = len(nodes)
			nodes.append([round(x, 1), round(z, 1)])
		return index[n]

	for attrs, run in runs:
		key = json.dumps(attrs, sort_keys=True)
		if key not in way_index:
			way_index[key] = len(ways)
			ways.append(list(attrs.values()))
		start = 0
		for i in range(1, len(run)):
			if uses[run[i][0]] >= 2:
				line = simplify([(x, z) for _, x, z in run[start:i + 1]], TOLERANCE)
				flat = [round(c, 1) for p in line[1:-1] for c in p]  # the ends are the nodes
				a, b = node(*run[start]), node(*run[i])
				if a != b or flat:  # a loop keeps its points; with none (a ring within 1 m) it is no road
					for n, _, _ in run[start:i + 1]:
						edge_of.setdefault(n, len(edges))
					edges.append([a, b, way_index[key]] + flat)
				start = i
	controls = []
	for e in elements:  # the edge each control node lies on
		if e["type"] == "node" and e["id"] in edge_of and e["tags"].get("highway") in CONTROLS:
			x, z = project(lat0, lon0, e["lat"], e["lon"])
			controls.append([CONTROLS.index(e["tags"]["highway"]), round(x, 1), round(z, 1), edge_of[e["id"]]])
	return nodes, ways, edges, controls


def main():
	name = sys.argv[1]
	out_dir = os.path.join(ROOT, "assets", "maps", name)
	with open(os.path.join(out_dir, "map.json"), encoding="utf-8") as f:
		meta = json.load(f)
	lat0, lon0, size = meta["lat"], meta["lon"], meta["size"]
	rule = {"classes": CLASSES, "refs": None, "include": []} | meta.get("roads", {})
	half_lat = (0.5 * size + MARGIN) / EARTH_DEG
	half_lon = (0.5 * size + MARGIN) / (EARTH_DEG * math.cos(math.radians(lat0)))
	bbox = f"{lat0 - half_lat:.5f},{lon0 - half_lon:.5f},{lat0 + half_lat:.5f},{lon0 + half_lon:.5f}"
	elements = fetch(name, bbox, rule)
	if "streets" in rule:  # and the streets box's ways, each once (both queries have the main roads there)
		seen = {e["id"] for e in elements if e["type"] == "way"}
		elements += [e for e in fetch_streets(name, rule["streets"]) if e["type"] != "way" or e["id"] not in seen]
	nodes, ways, edges, controls = build(elements, lat0, lon0, size, rule)
	path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(out_dir, "roads.json")
	with open(path, "w", encoding="utf-8") as f:
		f.write('{"wayFields": ' + json.dumps(list(attributes({"highway": ""}))) + ',\n"nodes": '
			+ json.dumps(nodes, separators=(",", ":")) + ',\n"ways": [\n'
			+ ",\n".join(json.dumps(w, ensure_ascii=False, separators=(",", ":")) for w in ways) + '],\n"edges": [\n'
			+ ",\n".join(json.dumps(e, separators=(",", ":")) for e in edges) + '],\n"controls": '
			+ json.dumps(controls, separators=(",", ":")) + "}\n")
	refs = sorted({r for w in ways for r in w[0].split(";") if r}, key=lambda r: (r[0], int(re.sub(r"\D", "", r) or 0)))
	points = sum(len(e) // 2 for e in edges)  # 3 + 2n numbers: n + 2 points
	print(f"{path}: {len(nodes)} nodes, {len(edges)} edges ({points} points), {len(ways)} ways, {len(controls)} controls,"
		f" {os.path.getsize(path) // 1024} KB; refs: {' '.join(refs)}")


if __name__ == "__main__":
	main()
