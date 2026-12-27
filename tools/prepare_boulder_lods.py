# Adds the Karoo boulder's lower levels to assets/models/foliage/boulder_karoo.glb (Poly Haven's Namaqualand Boulder 03,
# CC0, see CREDITS.md), beside its full node Boulder: BoulderMid and BoulderFar, decimated copies in the same place, for
# the thousands strewn along and beside the mountain roads (biome.json "lods"):
#   blender --background --factory-startup --python tools/prepare_boulder_lods.py
#
# Rerunnable: levels already in the file are rebuilt from Boulder. The collider stays Boulder's (scenery.cpp, lods[0]).
import bpy
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
PATH = os.path.join(ROOT, "assets", "models", "foliage", "boulder_karoo.glb")
LEVELS = {"BoulderMid": 300, "BoulderFar": 80}  # triangles

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=PATH)
for o in [o for o in bpy.context.scene.objects if o.name in LEVELS]:
	bpy.data.objects.remove(o)
full = bpy.context.scene.objects["Boulder"]
built = [full]
for name, triangles in LEVELS.items():
	o = full.copy()
	o.data = full.data.copy()
	o.name = o.data.name = name
	bpy.context.scene.collection.objects.link(o)
	m = o.modifiers.new("trim", 'DECIMATE')
	m.ratio = triangles / len(o.data.polygons)
	m.use_collapse_triangulate = True
	bpy.context.view_layer.objects.active = o
	bpy.ops.object.modifier_apply(modifier=m.name)
	built.append(o)

for o in bpy.context.scene.objects:
	o.select_set(o in built)
bpy.ops.export_scene.gltf(filepath=PATH, export_format='GLB', use_selection=True, export_yup=True,
	export_apply=True, export_image_format='AUTO', export_materials='EXPORT')
for o in built:
	print(o.name, len(o.data.polygons), "triangles")
print("wrote", PATH, round(os.path.getsize(PATH) / 1e6, 2), "MB")
