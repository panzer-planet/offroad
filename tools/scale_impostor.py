# Darkens an impostor atlas in linear light, alpha untouched, so its level matches the mesh levels' brightness
# (measured per kind, see tools/prepare_tree.py's IMPOSTOR_GAIN):
#   blender --background --factory-startup --python tools/scale_impostor.py -- assets/scenery/restio_impostor.png 0.19
import bpy
import numpy as np
import os
import sys

path, gain = os.path.abspath(sys.argv[sys.argv.index("--") + 1]), float(sys.argv[sys.argv.index("--") + 2])
img = bpy.data.images.load(path)
px = np.empty(len(img.pixels), np.float32)
img.pixels.foreach_get(px)
px = px.reshape(-1, 4)
rgb = px[:, :3]
lin = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4) * gain
px[:, :3] = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * np.power(np.maximum(lin, 1e-9), 1.0 / 2.4) - 0.055)
img.pixels.foreach_set(px.ravel())
img.filepath_raw = path
img.file_format = "PNG"
img.save()
print("scaled", path, gain)
