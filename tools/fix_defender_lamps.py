# Gives the lamps in assets/models/defender110.glb their lenses, in place:
#   blender --background --factory-startup --python tools/fix_defender_lamps.py
#
# The source covers every lamp in clear glass (prepare_defender_model.py's Lamp_Clear), opaque here, so the lamps'
# colours, a small bulb inside each, never showed: the rear lamps were white domes, and the headlamps' covers hid the
# lenses (Main_Headlights) the game lights (model.cpp modelSetLamps). Each cover takes its lamp's material, by where its
# faces are (the photos of a 110 Puma: front sidelight and indicator clear; rear the big stop/tail lamp red, the small
# indicator amber, the one higher up red), and the reflector strips under the rear lamps, Lamp_Red as the bulbs are,
# become Reflector_Red, so they don't light with them. Run once; a second run finds nothing left to move.
import bpy
import bmesh
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
PATH = os.path.join(ROOT, "assets", "models", "defender110.glb")

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=PATH)
body = bpy.data.objects["Body"]
mats = body.data.materials
names = [m.name for m in mats]
if "Reflector_Red" not in names:
	reflector = mats["Lamp_Red"].copy()
	reflector.name = "Reflector_Red"
	mats.append(reflector)
	names.append("Reflector_Red")
index = {n: names.index(n) for n in ("Lamp_Clear", "Lamp_Red", "Lamp_Amber", "Main_Headlights", "Reflector_Red")}

# Each lamp's box, across (|x|), up and along (glTF's frame: +y up, +z forward; Blender's is z up, -y forward), m.
LENSES = [
	("Main_Headlights", "Lamp_Clear", (0.45, 0.70), (-0.42, -0.24), (1.90, 2.10)),  # the 7" headlamps' covers
	("Lamp_Red", "Lamp_Clear", (0.58, 0.72), (-0.50, -0.36), (-2.30, -2.10)),  # the stop/tail lamps
	("Lamp_Amber", "Lamp_Clear", (0.72, 0.84), (-0.48, -0.38), (-2.30, -2.10)),  # the rear indicators
	("Lamp_Red", "Lamp_Clear", (0.72, 0.84), (-0.15, -0.05), (-2.30, -2.10)),  # the lamps higher up
	("Reflector_Red", "Lamp_Red", (0.70, 0.86), (-0.54, -0.48), (-2.30, -2.10)),  # the strips under them
]
bm = bmesh.new()
bm.from_mesh(body.data)
moved = {}
for f in bm.faces:
	c = f.calc_center_median()
	across, up, along = abs(c.x), c.z, -c.y
	for to, frm, (x0, x1), (y0, y1), (z0, z1) in LENSES:
		if f.material_index == index[frm] and x0 < across < x1 and y0 < up < y1 and z0 < along < z1:
			f.material_index = index[to]
			moved[(frm, to)] = moved.get((frm, to), 0) + 1
			break
bm.to_mesh(body.data)
bm.free()
if not moved:
	raise SystemExit("no lamp faces to move: already done?")
for (frm, to), n in sorted(moved.items()):
	print("lamps: %d faces %s -> %s" % (n, frm, to))

for o in bpy.context.scene.objects:
	o.select_set(True)
bpy.ops.export_scene.gltf(filepath=PATH, export_format='GLB', use_selection=False, export_yup=True,
	export_apply=True, export_image_format='AUTO', export_materials='EXPORT')
print("wrote", PATH, round(os.path.getsize(PATH) / 1e6, 1), "MB")
