# Writes assets/textures/buildings/<material>_detail.jpg and _normal.jpg, the buildings' materials, from Poly Haven
# (CC0, see CREDITS.md):
#   blender --background --factory-startup --python tools/prepare_building_textures.py
#
# Each is a 1k download taken down to 512 px. The detail is the colour map as a ratio to its own mean brightness in
# linear light without its broad blotches, mostly desaturated (a third of its own colour kept), halved so 1 is 128: fs_lit multiplies the
# building's palette colour by twice it, so a red brick wall stays the palette's red with this brick's joints and
# speckle, and far off (its last mip) it is the palette colour alone. The normal map is Poly Haven's OpenGL one
# (+Y up the texture). The layer order is render.cpp's kBuildingMaterials, each texture's size
# on the building (m) fs_lit's; the sizes divide the floating origin's 1024 m step, so the pattern doesn't jump with it.
import bpy
import json
import numpy as np
import os
import urllib.request

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(ROOT, "assets", "textures", "buildings")
SIZE = 512
CHROMA = 0.35  # how much of the texture's own colour the detail keeps
BLUR = 24.0    # px: the broad blotches taken out are this size and up
# material: Poly Haven asset (its real size, m; drawn at fs_lit's size)
MATERIALS = {
	"brick": "red_brick_03",          # 1.0 m, drawn 1 m
	"plaster": "white_stucco",        # 2.0 m, drawn 2 m
	"block": "t_concrete_wall_002",   # 3.0 m, drawn 2 m
	"tile": "grey_roof_tiles",        # 3.0 m, drawn 2 m
	"iron": "corrugated_iron",        # 1.12 m, drawn 1 m
}


def get(url):
	request = urllib.request.Request(url, headers={"User-Agent": "offroad-sim building textures (tools/prepare_building_textures.py)"})
	with urllib.request.urlopen(request, timeout=120) as response:
		return response.read()


def fetch(asset, kind, cache):
	"""The asset's 1k jpg of one map (Diffuse, nor_gl), cached in .cache/polyhaven; the files API names the URL."""
	path = os.path.join(cache, f"{asset}_{kind}_1k.jpg")
	if not os.path.exists(path):
		url = json.loads(get(f"https://api.polyhaven.com/files/{asset}"))[kind]["1k"]["jpg"]["url"]
		with open(path, "wb") as f:
			f.write(get(url))
	return path


def load(path):
	"""The image at SIZE x SIZE as floats (rows bottom up, RGB), its bytes as stored (no colour transform)."""
	image = bpy.data.images.load(path)
	image.colorspace_settings.name = "Non-Color"
	image.scale(SIZE, SIZE)
	pixels = np.array(image.pixels[:], np.float32).reshape(SIZE, SIZE, 4)[:, :, :3]
	bpy.data.images.remove(image)
	return pixels


def save(pixels, path):
	image = bpy.data.images.new(os.path.basename(path), SIZE, SIZE)
	image.colorspace_settings.name = "Non-Color"
	rgba = np.ones((SIZE, SIZE, 4), np.float32)
	rgba[:, :, :3] = np.clip(pixels, 0.0, 1.0)
	image.pixels = rgba.ravel()
	image.filepath_raw = path
	image.file_format = "JPEG"
	bpy.context.scene.render.image_settings.quality = 92
	image.save(quality=92)
	bpy.data.images.remove(image)


def main():
	cache = os.path.join(ROOT, ".cache", "polyhaven")
	os.makedirs(cache, exist_ok=True)
	os.makedirs(OUT, exist_ok=True)
	for name, asset in MATERIALS.items():
		diff = load(fetch(asset, "Diffuse", cache))
		normal = load(fetch(asset, "nor_gl", cache))
		linear = np.where(diff <= 0.04045, diff / 12.92, ((diff + 0.055) / 1.055) ** 2.4)
		# Without its broad blotches (brightness divided by a 24 px blur of itself, wrapped: the textures tile), which
		# repeated as a checkerboard over a flat roof; fs_lit's mottle, which doesn't repeat, does that job.
		luma = linear @ np.array([0.2126, 0.7152, 0.0722], np.float32)
		f = np.fft.fftfreq(SIZE)
		gauss = np.exp(-2.0 * (np.pi * BLUR) ** 2 * (f[:, None] ** 2 + f[None, :] ** 2))
		broad = np.real(np.fft.ifft2(np.fft.fft2(luma) * gauss))
		linear = linear * (float(luma.mean()) / np.maximum(broad, 1e-4))[:, :, None]
		luma = linear @ np.array([0.2126, 0.7152, 0.0722], np.float32)
		ratio = linear / max(float(luma.mean()), 1e-4)
		grey = (luma / max(float(luma.mean()), 1e-4))[:, :, None]
		detail = grey + CHROMA * (ratio - grey)
		save(0.5 * detail, os.path.join(OUT, f"{name}_detail.jpg"))
		save(normal, os.path.join(OUT, f"{name}_normal.jpg"))
		print(f"{name}: {asset}, detail {float(detail.min()):.2f}..{float(detail.max()):.2f} (clipped at 2)")


main()
