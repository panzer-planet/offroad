# Writes assets/models/foliage/pebble.glb (node Pebble): the Karoo boulder (Poly Haven's Namaqualand Boulder 03, CC0,
# see CREDITS.md) cut down to a stone for scattering in thousands near the eye (biome.json "pebbles"):
#   blender --background --factory-startup --python tools/prepare_pebble.py
#
# Decimated to ~TRIANGLES and scaled to HEIGHT tall, its base on the origin; the boulder's textures go along.
import bpy
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets", "models", "foliage", "boulder_karoo.glb")
OUTPUT = os.path.join(ROOT, "assets", "models", "foliage", "pebble.glb")
TRIANGLES = 60
HEIGHT = 0.06  # m: the biome's scale makes 4-10 cm stones of it

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=SOURCE)
o = next(m for m in bpy.context.scene.objects if m.type == 'MESH')
o.name = o.data.name = "Pebble"
bpy.context.view_layer.objects.active = o
o.select_set(True)
bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
m = o.modifiers.new("trim", 'DECIMATE')
m.ratio = TRIANGLES / len(o.data.polygons)
m.use_collapse_triangulate = True
bpy.ops.object.modifier_apply(modifier=m.name)

# Its base on the origin, HEIGHT tall (glTF's +Y is Blender's +Z).
zs = [v.co.z for v in o.data.vertices]
xs = [v.co.x for v in o.data.vertices]
ys = [v.co.y for v in o.data.vertices]
k = HEIGHT / (max(zs) - min(zs))
for v in o.data.vertices:
	v.co.x = (v.co.x - 0.5 * (min(xs) + max(xs))) * k
	v.co.y = (v.co.y - 0.5 * (min(ys) + max(ys))) * k
	v.co.z = (v.co.z - min(zs)) * k
o.location = (0.0, 0.0, 0.0)
o.data.polygons.foreach_set("use_smooth", [True] * len(o.data.polygons))

bpy.ops.export_scene.gltf(filepath=OUTPUT, export_format='GLB', use_selection=True, export_yup=True,
	export_apply=True, export_image_format='AUTO', export_materials='EXPORT')
print("wrote", OUTPUT, round(os.path.getsize(OUTPUT) / 1e6, 2), "MB,", len(o.data.polygons), "triangles")
