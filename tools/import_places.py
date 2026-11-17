# Writes assets/maps/<name>/places.json, the Tab map's and minimap's labels, from OpenStreetMap:
#   python3 -I tools/import_places.py cape
#
# One Overpass query per map for its square (map.json centre + size), cached in .cache/places/<name>.json
# (gitignored; delete it to fetch again). Keeps the "major" places only: cities and towns, the suburbs and
# villages in KEEP, peaks by height (and KEEP), capes, bays and islands; and every fuel station (kind "fuel",
# rank 3: gameplay points, "Brand Name" or "Fuel"). Each label is {name, kind, rank, x, z[, ele]} in the map's metres (the projection of tools/import_dem.py: +Z north,
# +X west, equirectangular about the centre). rank 0 shows on the whole map, higher ranks as you zoom in.
# Data (c) OpenStreetMap contributors, ODbL; see CREDITS.md.
import json
import math
import os
import sys
import urllib.parse
import urllib.request

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
EARTH_DEG = 111320.0  # m per degree of latitude, as import_dem.py
OVERPASS = "https://overpass-api.de/api/interpreter"

# Per map: name -> rank for the places that make the cut by hand (suburbs, villages, the famous peaks,
# bays drawn as areas), and names to leave out. A name in neither falls to the automatic rules below.
KEEP = {
	"cape": {
		"Cape Town": 0, "Table Bay": 0, "False Bay": 0, "Cape Point": 0, "Table Mountain": 0, "Stellenbosch": 0,
		"Somerset West": 1, "Simon's Town": 1, "Muizenberg": 1, "Hout Bay": 1, "Fish Hoek": 1, "Gordon's Bay": 1,
		"Strand": 1, "Robben Island": 1, "Khayelitsha": 1, "Mitchells Plain": 1, "Durbanville": 1,
		"Hottentots Holland": 1, "Cape of Good Hope": 2, "Kommetjie": 2, "Noordhoek": 2, "Constantia": 2,
		"Sea Point": 2, "Bloubergstrand": 2, "Milnerton": 2, "Kuils River": 2, "Wynberg": 2, "Pringle Bay": 2,
		"Seal Island": 2, "Devil's Peak": 2, "Lion's Head": 2, "Constantiaberg": 2, "Somerset Sneeukop": 2,
		"Simonsberg": 2, "Helderberg Dome": 2, "Kogelberg": 3, "Chapman's Peak": 3, "Muizenberg Peak": 3,
		"Noordhoek Peak": 3, "Signal Hill": 3, "Swartkop": 3, "Elsies Peak": 3, "Tygerberg": 3,
		"Twelve Apostles": 3, "Smitswinkel Bay": 3, "Chapman's Bay": 3, "Buffels Bay": 3, "Duiker Island": 3,
		"Llandudno": 3, "Clifton": 3, "Bakoven": 3, "Glencairn": 3, "Tokai": 3, "Claremont": 3,
		"Rondebosch": 3, "Newlands": 3, "Observatory": 3, "Macassar": 3, "Ocean View": 3, "Miller's Point": 3,
		"Sir Lowry's Pass": 3, "Rooiels": 3,
	},
	"marion": {
		"Marion Island": 0, "Prince Edward Island": 0, "Marion Base": 0, "Mascarin Peak": 1, "Jan Smuts Peak": 2,
		"Van Zinderen Bakker Peak": 2, "Cape Davis": 2, "Cape Crozier": 2, "Cape Hooker": 2, "Transvaal Cove": 2,
		"Ship's Cove": 3, "Storm Petrel Bay": 3, "Triegaardt Bay": 3, "Mixed Pickle Cove": 3, "Fur Seal Bay": 3,
		"Sickle Cove": 3, "Swartkop Cove": 3, "Rook's Bay": 3, "Good Hope Bay": 3, "Crawford Bay": 3,
		"Archway Bay": 3, "Macaroni Bay": 3, "Mc Nish Bay": 3, "Boot Rock": 3, "Ship Rock": 3, "Ross Rocks": 3,
	},
	"oxford": {
		"Oxford": 0, "Headington": 1, "Cowley": 1, "Summertown": 1, "Botley": 1, "Kidlington": 1, "Iffley": 2,
		"Jericho": 2, "Marston": 2, "Wolvercote": 2, "Blackbird Leys": 2, "Littlemore": 2, "Kennington": 2,
		"Shotover Hill": 2, "Wytham Hill": 2, "Boars Hill": 2, "Cumnor": 2, "Yarnton": 2, "Rose Hill": 3,
		"Barton": 3, "Risinghurst": 3, "Wood Farm": 3, "Cutteslowe": 3, "Wytham": 3, "Binsey": 3, "Godstow": 3,
		"Osney Island": 3, "Elsfield": 3, "Horspath": 3, "Garsington": 3, "Sandford-on-Thames": 3, "Radley": 3,
		"North Hinksey": 3, "South Hinksey": 3, "Farmoor": 3, "Eynsham": 3, "Islip": 3, "Beckley": 3,
	},
	"sani": {"Sani Pass": 0, "Hodgson's Peaks": 1, "Sani Flats": 2, "Sandleni Pass": 2, "Kotisephola Pass": 2},
	"swartberg": {
		"Prince Albert": 0, "Swartberg Pass": 0, "Die Top": 1, "Gamkaskloof": 1, "Oudtshoorn": 1, "Calitzdorp": 1,
		"Matjiesrivier": 2, "Ou Tol": 2, "Gamkapoort": 2, "Oukloofberge": 2, "Bothashoek": 3, "De Hoek": 3,
		"Luiperdnek": 3, "Bushman's Nek": 3, "Platberg": 3, "Waterkop": 3,
	},
}
# Labels OSM has no node for in the cached query, by hand (degrees): Gamkaskloof (Die Hel) where the Otto du
# Plessis Road ends in it; the Swartberg Pass's own name on its northern switchbacks, the saddle being Die Top.
EXTRA = {
	"swartberg": [("Gamkaskloof", "area", -33.3626, 21.6304), ("Swartberg Pass", "pass", -33.3216, 22.0431)],
}
# OSM's names, as the label should read (typos, the beacon, Afrikaans where the English is the usual one).
RENAME = {
	"Table Mountain (Maclear's beacon)": "Table Mountain", "Somerset-Sneeukop": "Somerset Sneeukop",
	"Hottenots Holland Berge": "Hottentots Holland", "Smitswinkelbaai": "Smitswinkel Bay",
	"Kotisephola": "Kotisephola Pass", "Hodgson's Peak North": "Hodgson's Peaks",
	"Hodgson's Peak South": "Hodgson's Peaks",  # twin summits 600 m apart: one label
}
RENAME_IN = {"swartberg": {"Swartberg Pass": "Die Top"}}  # per map: the pass's summit saddle
PEAKS = {"cape": 0, "sani": 12, "swartberg": 10}  # the highest this many peaks with an ele tag make it without KEEP


def project(lat0, lon0, lat, lon):
	"""(x, z) in the map's metres; the formula import_dem.py uses for the spawn."""
	return -(lon - lon0) * EARTH_DEG * math.cos(math.radians(lat0)), (lat - lat0) * EARTH_DEG


def fetch(name, south, west, north, east):
	path = os.path.join(ROOT, ".cache", "places", name + ".json")
	if not os.path.exists(path):
		bbox = f"{south:.5f},{west:.5f},{north:.5f},{east:.5f}"
		query = f"""[out:json][timeout:120];
(
  node[place~"^(city|town|village|suburb|hamlet|locality)$"][name]({bbox});
  node[mountain_pass=yes][name]({bbox});
  nwr[amenity=fuel]({bbox});
  nwr[natural~"^(peak|cape|bay|mountain_range|ridge)$"][name]({bbox});
  nwr[place~"^(island|islet)$"][name]({bbox});
);
out center tags;"""
		request = urllib.request.Request(OVERPASS, urllib.parse.urlencode({"data": query}).encode(),
			headers={"User-Agent": "offroad-sim map labels (tools/import_places.py, one query per map)"})
		print("querying Overpass for", name)
		with urllib.request.urlopen(request, timeout=180) as response:
			data = response.read()
		os.makedirs(os.path.dirname(path), exist_ok=True)
		with open(path, "wb") as f:
			f.write(data)
	with open(path, encoding="utf-8") as f:
		return json.load(f)["elements"]


def elevation(tags):
	try:
		return float(tags.get("ele", "").split()[0].replace(",", "."))
	except (ValueError, IndexError):
		return None


def main():
	name = sys.argv[1]
	out_dir = os.path.join(ROOT, "assets", "maps", name)
	with open(os.path.join(out_dir, "map.json"), encoding="utf-8") as f:
		meta = json.load(f)
	lat0, lon0, size = meta["lat"], meta["lon"], meta["size"]
	half_lat = 0.5 * size / EARTH_DEG
	half_lon = 0.5 * size / (EARTH_DEG * math.cos(math.radians(lat0)))
	elements = fetch(name, lat0 - half_lat, lon0 - half_lon, lat0 + half_lat, lon0 + half_lon)

	keep = KEEP.get(name, {})
	peaks = sorted((e for e in elements if e["tags"].get("natural") == "peak" and elevation(e["tags"])),
		key=lambda e: -elevation(e["tags"]))
	top_peaks = [id(e) for e in peaks[:PEAKS.get(name, 0)]]
	places, fuel = {}, []
	for e in elements:
		tags = e["tags"]
		lat, lon = (e["lat"], e["lon"]) if "lat" in e else (e["center"]["lat"], e["center"]["lon"])
		x, z = project(lat0, lon0, lat, lon)
		if abs(x) > 0.5 * size or abs(z) > 0.5 * size:
			continue
		if tags.get("amenity") == "fuel":  # all of them, "Engen Simon's Town" from brand + name
			brand, own = tags.get("brand", ""), tags.get("name", "")
			label = own if brand.lower() in own.lower() else f"{brand} {own}".strip()
			fuel.append({"name": label or "Fuel", "kind": "fuel", "rank": 3, "x": round(x), "z": round(z)})
			continue
		label = RENAME.get(tags.get("name:en") or tags["name"], tags.get("name:en") or tags["name"])
		label = RENAME_IN.get(name, {}).get(label, label)
		natural, place = tags.get("natural"), tags.get("place")
		kind = {"peak": "peak", "cape": "cape", "bay": "bay"}.get(natural) or \
			{"city": "town", "town": "town", "island": "island", "islet": "island", "locality": "area"}.get(place) or \
			("area" if natural in ("mountain_range", "ridge") else "town")
		kind = "pass" if label.endswith(" Pass") or tags.get("mountain_pass") or natural == "saddle" else kind
		if label in keep:
			rank = keep[label]
		elif place in ("city", "town"):
			rank = 0 if place == "city" else 2
		elif id(e) in top_peaks:
			rank = 1 if top_peaks.index(id(e)) < 4 else 2
		else:
			continue
		# A name can come twice (a node and an area, two summits): a node over an area's centre, then the higher.
		new = {"name": label, "kind": kind, "rank": rank, "x": round(x), "z": round(z), "node": e["type"] == "node"}
		if kind == "peak" and elevation(tags):
			new["ele"] = round(elevation(tags))
		old = places.get((label, kind))
		if not old or (new["node"], new.get("ele", 0)) > (old["node"], old.get("ele", 0)):
			places[(label, kind)] = new
	for label, kind, lat, lon in EXTRA.get(name, []):
		x, z = project(lat0, lon0, lat, lon)
		places[(label, kind)] = {"name": label, "kind": kind, "rank": keep.get(label, 2), "x": round(x), "z": round(z), "node": True}
	towns = {label for label, kind in places if kind == "town"}
	places = {key: p for key, p in places.items() if not (key[1] == "bay" and key[0] in towns)}  # Hout Bay: once
	result = sorted(places.values(), key=lambda p: (p["rank"], -p.get("ele", 0), p["name"]))
	for p in result:
		del p["node"]
	result += sorted(fuel, key=lambda p: (p["z"], p["x"]))
	with open(os.path.join(out_dir, "places.json"), "w", encoding="utf-8") as f:
		f.write("[\n" + ",\n".join(json.dumps(p, ensure_ascii=False) for p in result) + "\n]\n")
	print(f"{out_dir}/places.json: {len(result) - len(fuel)} places, {len(fuel)} fuel stations, missing from KEEP:",
		sorted(set(keep) - {p["name"] for p in places.values()}) or "none")


if __name__ == "__main__":
	main()
