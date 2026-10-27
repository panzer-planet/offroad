# Mends the door-mounted spare in assets/models/defender110.glb, in place:
#   blender --background --factory-startup --python tools/fix_defender_spare.py
#
# prepare_defender_model.py left the spare on the Body and cut it down with the body's collapse ratio (~8 %), which
# tore holes in its tyre. Its source isn't to hand (Sketchfab), and the model has been refined by hand since (the
# chassis and suspension nodes), so this works on the built model: the Body's tyre and rim faces (only the spare's
# use them there) and the chrome within its radius (the nuts) go, and a copy of Wheel_RL (whole, 9000 triangles)
# takes their place, turned to face the rear and scaled to the spare's size. Run once; a second run finds no spare.
import bpy
import bmesh
import mathutils
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
PATH = os.path.join(ROOT, "assets", "models", "defender110.glb")
ROAD_RADIUS = 0.403  # the Wheel_* meshes' tyre radius (prepare_defender_model.py TYRE_RADIUS)

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=PATH)
scene = bpy.context.scene
body = bpy.data.objects["Body"]
names = [m.name for m in body.data.materials]

# The spare: the Body's tyre faces' box (Blender's frame: +Z up, +Y the rear).
bm = bmesh.new()
bm.from_mesh(body.data)
tyre = [f for f in bm.faces if names[f.material_index] == "Tyre"]
if not tyre:
	raise SystemExit("no spare tyre on the Body: already mended?")
lo = mathutils.Vector([min(v.co[k] for f in tyre for v in f.verts) for k in range(3)])
hi = mathutils.Vector([max(v.co[k] for f in tyre for v in f.verts) for k in range(3)])
centre, radius = (lo + hi) / 2, (hi.z - lo.z) / 2
gone = [f for f in bm.faces if names[f.material_index] in ("Tyre", "Rim")
	or (names[f.material_index] == "Chrome" and (f.calc_center_median() - centre).length < radius + 0.02)]
bmesh.ops.delete(bm, geom=gone, context='FACES')
bm.to_mesh(body.data)
bm.free()
print("spare at", tuple(round(c, 3) for c in centre), "radius %.3f: %d faces off the Body" % (radius, len(gone)))

# A road wheel in its place: its axle (+X, its outer face on the left) turned to +Y, the outer face to the rear.
wheel = bpy.data.objects["Wheel_RL"]
spare = wheel.copy()
spare.data = wheel.data.copy()
scene.collection.objects.link(spare)
spare.data.transform(mathutils.Matrix.Translation(centre) @ mathutils.Matrix.Rotation(1.5707963, 4, 'Z')
	@ mathutils.Matrix.Scale(radius / ROAD_RADIUS, 4))
spare.matrix_world = body.matrix_world
for o in scene.objects:
	o.select_set(o in (body, spare))
with bpy.context.temp_override(active_object=body, selected_editable_objects=[body, spare], selected_objects=[body, spare]):
	bpy.ops.object.join()

for o in scene.objects:
	o.select_set(True)
bpy.ops.export_scene.gltf(filepath=PATH, export_format='GLB', use_selection=False, export_yup=True,
	export_apply=True, export_image_format='AUTO', export_materials='EXPORT')
print("wrote", PATH, round(os.path.getsize(PATH) / 1e6, 1), "MB; Body", len(body.data.polygons), "faces")
