# Writes .cache/buildings/<name>_ms.geojsonl, Microsoft's building footprints over a map, for import_buildings.py:
#   python3 -I tools/fetch_ms_buildings.py cape
#
# Microsoft's Global ML Building Footprints come as gzipped GeoJSON-lines files, one or more per level-9 Bing tile
# (quadkey), listed in dataset-links.csv. This takes every file whose tile touches the map's square (map.json centre +
# size, as import_places.py), keeps the footprints whose first corner lies in the square, and writes them one a line
# as the dataset has them. The cape: 4 tiles (7 files, ~120 MB to download), 1.2 M footprints. ODbL, see CREDITS.md.
import concurrent.futures
import csv
import gzip
import io
import json
import math
import os
import sys
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from import_places import EARTH_DEG, ROOT  # noqa: E402

LINKS = "https://minedbuildings.z5.web.core.windows.net/global-buildings/dataset-links.csv"
LEVEL = 9  # the dataset's quadkey level


def tile(lat, lon):
	"""Bing tile (x, y) at LEVEL holding the point (Web Mercator)."""
	n = 1 << LEVEL
	s = math.sin(math.radians(lat))
	x = int((lon + 180.0) / 360.0 * n)
	y = int((0.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)) * n)
	return min(max(x, 0), n - 1), min(max(y, 0), n - 1)


def quadkey(x, y):
	return "".join(str((x >> i & 1) + 2 * (y >> i & 1)) for i in range(LEVEL - 1, -1, -1))


def get(url):
	request = urllib.request.Request(url, headers={"User-Agent": "offroad-sim buildings (tools/fetch_ms_buildings.py)"})
	with urllib.request.urlopen(request, timeout=300) as response:
		return response.read()


def main():
	name = sys.argv[1]
	with open(os.path.join(ROOT, "assets", "maps", name, "map.json"), encoding="utf-8") as f:
		meta = json.load(f)
	lat0, lon0, size = meta["lat"], meta["lon"], meta["size"]
	half_lat = 0.5 * size / EARTH_DEG
	half_lon = 0.5 * size / (EARTH_DEG * math.cos(math.radians(lat0)))
	south, north, west, east = lat0 - half_lat, lat0 + half_lat, lon0 - half_lon, lon0 + half_lon

	x0, y0 = tile(north, west)
	x1, y1 = tile(south, east)
	keys = {quadkey(x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)}
	rows = [r for r in csv.DictReader(io.StringIO(get(LINKS).decode())) if r["QuadKey"].zfill(LEVEL) in keys]
	if not rows:
		sys.exit(f"no footprint files for {name}'s {len(keys)} tiles")
	print(f"{name}: {len(rows)} files over {len(keys)} tiles")

	def footprints(row):
		kept = []
		for line in gzip.decompress(get(row["Url"])).decode().splitlines():
			if line:
				lon, lat = json.loads(line)["geometry"]["coordinates"][0][0]
				if south <= lat <= north and west <= lon <= east:
					kept.append(line)
		print(f"  {row['Location']} {row['QuadKey']} ({row['Size']}): {len(kept)}")
		return kept

	path = os.path.join(ROOT, ".cache", "buildings", name + "_ms.geojsonl")
	os.makedirs(os.path.dirname(path), exist_ok=True)
	count = 0
	with concurrent.futures.ThreadPoolExecutor(8) as pool, open(path + ".part", "w", newline="\n", encoding="utf-8") as f:
		for kept in pool.map(footprints, rows):
			f.writelines(line + "\n" for line in kept)
			count += len(kept)
	os.replace(path + ".part", path)
	print(f"{path}: {count} footprints, {os.path.getsize(path) // (1 << 20)} MB")


if __name__ == "__main__":
	main()
