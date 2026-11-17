# Builds assets/maps/<name>/ (height.r16 + map.json) from Copernicus GLO-30 elevation data:
#   tools/.venv/bin/python -I tools/import_dem.py sani -29.5856 29.2871 16 --spawn -29.5856 29.2871 90
#
# Setup once: uv venv --python /usr/bin/python3 tools/.venv && uv pip install --python tools/.venv/bin/python numpy tifffile imagecodecs
#
# Fetches the 1 degree COG tiles covering the square from the public bucket into .cache/dem/ (gitignored,
# ~40 MB each), crops a square of the nearest power of two metres around (lat, lon), resamples it
# bilinearly onto a 32 m metric grid (local equirectangular: +Z north, +X west, see NOTES.md) and writes
# uint16 heights above the crop's minimum. Spawn defaults to the map centre, heading 0 = north.
# --sea: GLO-30 has the sea flat at 0 m; it gets a seabed from the distance to land (a ~1:30 beach shelf,
# then steeper, down to a cap) and map.json says "seaLevel": 0.
#   tools/.venv/bin/python -I tools/import_dem.py cape -34.07 18.65 64 --sea --rainfall winter --spawn -34.30 18.45 180
# --dtm: GLO-30 is a surface model (roofs and treetops): a city's blocks stand up as hills. A grey opening (min then
# max over 5 x 5 samples, 160 m) takes off anything narrower, a 3 x 3 box blur its steps; woods wider than that stay.
#   tools/.venv/bin/python -I tools/import_dem.py oxford 51.752 -1.2577 16 --dtm --rainfall even --spawn 51.7519 -1.2575 90
# Contains modified Copernicus DEM data (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH
# 2014-2018, provided under COPERNICUS by the European Union and ESA; see CREDITS.md.
import argparse
import json
import math
import os
import urllib.request

import numpy as np
import tifffile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CACHE = os.path.join(ROOT, ".cache", "dem")
BUCKET = "https://copernicus-dem-30m.s3.amazonaws.com"
SPACING = 32.0           # m between samples; sits on the level-5 LOD node grid
EARTH_DEG = 111320.0     # m per degree of latitude

parser = argparse.ArgumentParser()
parser.add_argument("name")
parser.add_argument("lat", type=float)
parser.add_argument("lon", type=float)
parser.add_argument("size_km", type=float)
parser.add_argument("--spawn", nargs=3, type=float, metavar=("LAT", "LON", "HEADING"))
parser.add_argument("--sea", action="store_true")
parser.add_argument("--dtm", action="store_true")
parser.add_argument("--rainfall", choices=["summer", "winter", "even"], help="map.json \"rainfall\": the grass's season curve")
args = parser.parse_args()

size = 64 * 2 ** math.ceil(math.log2(args.size_km * 1000.0 / 64.0))  # 16 km -> 16384 m
n = int(size / SPACING) + 1
cos_lat = math.cos(math.radians(args.lat))
half_lat = 0.5 * size / EARTH_DEG
half_lon = 0.5 * size / (EARTH_DEG * cos_lat)


def tile_name(lat_floor, lon_floor):
	ns = "N" if lat_floor >= 0 else "S"
	ew = "E" if lon_floor >= 0 else "W"
	return f"Copernicus_DSM_COG_10_{ns}{abs(lat_floor):02d}_00_{ew}{abs(lon_floor):03d}_00_DEM"


def load_tile(lat_floor, lon_floor):
	name = tile_name(lat_floor, lon_floor)
	path = os.path.join(CACHE, name + ".tif")
	if not os.path.exists(path):
		os.makedirs(CACHE, exist_ok=True)
		print("fetching", name)
		try:
			urllib.request.urlretrieve(f"{BUCKET}/{name}/{name}.tif", path)
		except urllib.error.HTTPError as e:
			if e.code != 404:
				raise
			print("  no such tile (open ocean)")
			return None
	with tifffile.TiffFile(path) as tif:
		page = tif.pages[0]
		# Tie point is the tile's north-west corner; pixel scale is degrees per sample (1 arcsec here,
		# coarser in longitude above 50 degrees).
		tie = page.tags["ModelTiepointTag"].value
		scale = page.tags["ModelPixelScaleTag"].value
		return page.asarray().astype(np.float32), tie[3], tie[4], scale[0], scale[1]


# Metric grid, row 0 at the south edge (z = -size/2), column 0 at the east edge (x = -size/2 since +X is west).
# Heights are gathered tile by tile with bilinear lookups.
zs = -0.5 * size + SPACING * np.arange(n)
xs = -0.5 * size + SPACING * np.arange(n)
lat = args.lat + zs[:, None] / EARTH_DEG + 0 * xs[None, :]
lon = args.lon - xs[None, :] / (EARTH_DEG * cos_lat) + 0 * zs[:, None]
heights = np.full((n, n), np.nan, dtype=np.float32)
for lat_floor in range(math.floor(args.lat - half_lat), math.floor(args.lat + half_lat) + 1):
	for lon_floor in range(math.floor(args.lon - half_lon), math.floor(args.lon + half_lon) + 1):
		tile = load_tile(lat_floor, lon_floor)
		if tile is None:
			continue
		data, lon0, lat0, dlon, dlat = tile
		rows, cols = data.shape
		r = (lat0 - lat) / dlat
		c = (lon - lon0) / dlon
		# A sample past the last row/column too: tiles' sample grids leave a one-sample gap between them.
		inside = (r >= 0) & (r <= rows) & (c >= 0) & (c <= cols)
		r0 = np.clip(np.floor(r).astype(int), 0, rows - 2)
		c0 = np.clip(np.floor(c).astype(int), 0, cols - 2)
		fr = np.clip(r - r0, 0, 1)
		fc = np.clip(c - c0, 0, 1)
		h = (data[r0, c0] * (1 - fr) * (1 - fc) + data[r0, c0 + 1] * (1 - fr) * fc
			+ data[r0 + 1, c0] * fr * (1 - fc) + data[r0 + 1, c0 + 1] * fr * fc)
		heights = np.where(inside & np.isnan(heights), h, heights)
if args.sea:
	heights = np.nan_to_num(heights, nan=0.0)  # a tile the bucket doesn't have is open ocean (Marion's south)
if np.isnan(heights).any():
	raise SystemExit("gaps in the DEM coverage")

def window(a, k, op):
	"""op (np.minimum / np.maximum / np.add) over a k x k window, edges repeated."""
	p, out = np.pad(a, k // 2, mode="edge"), None
	for dz in range(k):
		for dx in range(k):
			s = p[dz:dz + n, dx:dx + n]
			out = s.copy() if out is None else op(out, s)
	return out


if args.dtm:
	heights = (window(window(window(heights, 5, np.minimum), 5, np.maximum), 3, np.add) / 9.0).astype(np.float32)

if args.sea:
	# Sea is what GLO-30 leaves at ~0 (land in the Cape is a few m up even on the beach). Distance to land
	# by a chamfer dilation (1, sqrt 2 per step, in cells), only as far as the depth cap needs.
	# ponytail: depth from distance alone, no bathymetry; False Bay's real 30-80 m comes from GEBCO if it matters.
	sea = heights <= 0.5
	dist = np.where(sea, np.inf, 0.0)
	for _ in range(16):
		padded = np.pad(dist, 1, constant_values=np.inf)  # nothing comes in across the map edge
		for dz, dx in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
			dist = np.minimum(dist, padded[1 + dz:1 + dz + n, 1 + dx:1 + dx + n] + math.hypot(dz, dx))
	d = np.minimum(dist, 16.0) * SPACING  # m from the shore; past 16 cells the cap holds anyway
	# 1:30 for the first 150 m (5 m deep: the wading shelf), then 1:10 to 30 m (guesses, verify per beach).
	depth = np.minimum(np.where(d < 150.0, d / 30.0, 5.0 + (d - 150.0) / 10.0), 30.0)
	heights = np.where(sea, -depth, heights).astype(np.float32)
offset = float(math.floor(heights.min()))
scale = math.ceil((float(heights.max()) - offset) / 65535.0 * 100.0) / 100.0  # a round number of cm
encoded = np.round((heights - offset) / scale).astype("<u2")

spawn = args.spawn or [args.lat, args.lon, 0.0]
spawn_x = -(spawn[1] - args.lon) * EARTH_DEG * cos_lat
spawn_z = (spawn[0] - args.lat) * EARTH_DEG

out = os.path.join(ROOT, "assets", "maps", args.name)
os.makedirs(out, exist_ok=True)
encoded.tofile(os.path.join(out, "height.r16"))
with open(os.path.join(out, "map.json"), "w", encoding="utf-8") as f:
	json.dump({
		"name": args.name,
		"lat": args.lat, "lon": args.lon,
		"size": size, "spacing": SPACING, "samples": n,
		"heightOffset": offset, "heightScale": scale,
		"spawn": [round(spawn_x, 1) or 0.0, round(spawn_z, 1) or 0.0], "heading": spawn[2],
		**({"seaLevel": 0.0} if args.sea else {}),
		**({"rainfall": args.rainfall} if args.rainfall else {}),
		"attribution": "Contains modified Copernicus DEM data (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH 2014-2018, provided under COPERNICUS by the European Union and ESA",
	}, f, indent=1)
print(f"{out}: {n} x {n} samples at {SPACING:g} m ({size} m), heights {offset:.0f} .. {heights.max():.0f} m, "
	f"spawn ({spawn_x:.0f}, {spawn_z:.0f}) at {heights[int(round((spawn_z + 0.5 * size) / SPACING)), int(round((spawn_x + 0.5 * size) / SPACING))]:.0f} m")
