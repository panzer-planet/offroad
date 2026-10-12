# Rebuilds assets/models/landcruiser70.glb from the Sketchfab download (see CREDITS.md):
#   /Applications/Blender.app/Contents/MacOS/Blender --background --python tools/prepare_landcruiser_model.py
#
# The source is a single-cab 79 series (the "76" in its title notwithstanding) with its wheels as
# WHEEL_LF/RF/LR/RR, already facing -Y with left at +X. This scales it to the real 5.22 m length,
# merges the body by material, trims it to ~150k triangles, names the headlamp lens Main_Headlights
# and puts it in the game's frame (as prepare_defender_model.py): origin at the physics body centre,
# BODY_HEIGHT above ground and FRONT_AXLE behind the front axle; each Wheel_* node at its hub, its
# mesh scaled to the physics tyre radius. The model's own wheelbase and track are kept (they're a
# little short and narrow for a real 79): vehicles/landcruiser70/vehicle.json uses what this prints.
import bmesh
import bpy
import mathutils
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets/models/landcruiser79_source.glb")
OUTPUT = os.path.join(ROOT, "assets/models/landcruiser70.glb")
LENGTH, TYRE_RADIUS, BODY_HEIGHT, FRONT_AXLE = 5.22, 0.445, 1.20, 1.60
TARGET_TRIANGLES = 150000

scene = bpy.context.scene  # run with --background: a fresh startup scene, cleared below
for o in list(scene.objects):
	bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.import_scene.gltf(filepath=SOURCE)

def under(o, name):
	while o is not None and not o.name.startswith(name):
		o = o.parent
	return o


meshes = [o for o in scene.objects if o.type == 'MESH' and under(o, "Sketchfab_model")]  # not strays exported with it
corner_of = {}  # mesh -> wheel corner, from the WHEEL_* empty it hangs under
for o in meshes:
	p = o.parent
	while p is not None:
		if p.name.startswith("WHEEL_"):
			corner_of[o] = {"LF": "FL", "RF": "FR", "LR": "RL", "RR": "RR"}[p.name[6:8]]
		p = p.parent
for o in meshes:  # bake transforms into the meshes and drop the empty hierarchy
	if o.data.users > 1:
		o.data = o.data.copy()
	o.data.transform(o.matrix_world)
	o.parent = None
	o.matrix_world = mathutils.Matrix.Identity(4)
for o in [o for o in scene.objects if o not in meshes]:
	bpy.data.objects.remove(o, do_unlink=True)

for o in meshes:  # the headlamp lens ("NOOR", light): the game finds the lamps by this material
	for slot in o.material_slots:
		if slot.material and slot.material.name.startswith("Material_1437"):
			slot.material.name = "Main_Headlights"


def join(objs, name):
	for o in scene.objects:
		o.select_set(o in objs)
	bpy.context.view_layer.objects.active = objs[0]
	bpy.ops.object.join()
	objs[0].name = objs[0].data.name = name
	return objs[0]


def bounds(objs):
	vs = [v.co for o in objs for v in o.data.vertices]
	return (mathutils.Vector([min(v[i] for v in vs) for i in range(3)]), mathutils.Vector([max(v[i] for v in vs) for i in range(3)]))


def triangles(o):
	return sum(len(p.vertices) - 2 for p in o.data.polygons)


wheels = {c: join([o for o in meshes if corner_of.get(o) == c], "Wheel_" + c) for c in ("FL", "FR", "RL", "RR")}
body = join([o for o in meshes if o not in corner_of], "Body")

# Scale to the real length (the source was imported at an arbitrary size).
lo, hi = bounds([body] + list(wheels.values()))
scale = mathutils.Matrix.Scale(LENGTH / (hi.y - lo.y), 4)
for o in [body] + list(wheels.values()):
	o.data.transform(scale)

# Trim: the body by a collapse decimate to what's left of the budget after the wheels.
bpy.ops.object.select_all(action='DESELECT')
for o in wheels.values():
	if triangles(o) > 8000:
		m = o.modifiers.new("trim", 'DECIMATE')
		m.ratio = 8000 / triangles(o)
		with bpy.context.temp_override(object=o, active_object=o):
			bpy.ops.object.modifier_apply(modifier=m.name)
left = TARGET_TRIANGLES - sum(triangles(o) for o in wheels.values())
if triangles(body) > left:
	m = body.modifiers.new("trim", 'DECIMATE')
	m.ratio = left / triangles(body)
	m.use_collapse_triangulate = True
	with bpy.context.temp_override(object=body, active_object=body):
		bpy.ops.object.modifier_apply(modifier=m.name)


def centre(o):
	lo, hi = bounds([o])
	return (lo + hi) / 2


hubs = {c: centre(w) for c, w in wheels.items()}
ground = min(v.co.z for w in wheels.values() for v in w.data.vertices)
front_y = (hubs["FL"].y + hubs["FR"].y) / 2  # forward is -Y
origin = mathutils.Vector((0.0, front_y + FRONT_AXLE, ground + BODY_HEIGHT))
body.data.transform(mathutils.Matrix.Translation(-origin))
for c, w in wheels.items():
	hub = hubs[c]
	zs = [v.co.z for v in w.data.vertices]
	w.data.transform(mathutils.Matrix.Scale(TYRE_RADIUS / ((max(zs) - min(zs)) / 2), 4) @ mathutils.Matrix.Translation(-hub))
	w.location = hub - origin
	w.location.z = TYRE_RADIUS - BODY_HEIGHT  # hub height on the ground at the physics tyre radius

objs = [body] + list(wheels.values())
for o in scene.objects:
	o.select_set(o in objs)
with bpy.context.temp_override(scene=scene, active_object=body, selected_objects=objs):
	bpy.ops.export_scene.gltf(filepath=OUTPUT, export_format='GLB', use_selection=True, export_yup=True,
		export_apply=True, export_image_format='JPEG', export_jpeg_quality=85, export_materials='EXPORT')

# What vehicle.json needs (game frame: +Z forward, +Y up, +X left, origin at the body centre).
lo, hi = bounds([body])
print("wrote", OUTPUT, round(os.path.getsize(OUTPUT) / 1e6, 1), "MB,", sum(triangles(o) for o in objs), "triangles")
print("wheelbase %.3f  track %.3f  tyre radius %.3f  body centre %.2f above ground, %.2f behind the front axle" % (
	hubs["RL"].y - hubs["FL"].y, hubs["FL"].x - hubs["FR"].x, TYRE_RADIUS, BODY_HEIGHT, FRONT_AXLE))
print("body box (game frame): x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f" % (lo.x, hi.x, lo.z, hi.z, -hi.y, -lo.y))
