# Rebuilds assets/models/defender110.glb from the Sketchfab download (see CREDITS.md):
#   blender --background --python tools/prepare_defender_model.py
#
# The source models axles in pairs and sits on 305 mm tyres at a 1.62 m track (a modded truck).
# This splits the wheels per corner, scales the truck so the wheelbase is the Puma's 2.794 m, and
# puts it in the game's frame: +Z forward, +Y up, +X left, origin at the physics body centre
# (1.25 m above ground, 1.52 m behind the front axle). Each Wheel_* node sits at its physics hub;
# its mesh is scaled to the physics tyre radius and drawn 5.6 cm outboard so it fills the arches.
import bmesh
import bpy
import mathutils
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets/models/1996_land_rover_defender_110.glb")
OUTPUT = os.path.join(ROOT, "assets/models/defender110.glb")
WHEELBASE, TRACK_HALF, TYRE_RADIUS, BODY_HEIGHT, FRONT_AXLE = 2.794, 0.743, 0.403, 1.25, 1.52

scene = bpy.context.scene  # run with --background: a fresh startup scene, cleared below
for o in list(scene.objects):
	bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.import_scene.gltf(filepath=SOURCE)

meshes = [o for o in scene.objects if o.type == 'MESH']
for o in meshes:  # bake transforms into the meshes and drop the empty hierarchy
	if o.data.users > 1:
		o.data = o.data.copy()
	o.data.transform(o.matrix_world)
	o.parent = None
	o.matrix_world = mathutils.Matrix.Identity(4)
for o in [o for o in scene.objects if o.type != 'MESH']:
	bpy.data.objects.remove(o, do_unlink=True)


def split_by_y(obj, left_name, right_name):
	"""The source has one object per axle pair: split it into +Y (left) and -Y (right) halves."""
	left = obj.copy()
	left.data = obj.data.copy()
	scene.collection.objects.link(left)
	for o, keep_left in ((obj, False), (left, True)):
		bm = bmesh.new()
		bm.from_mesh(o.data)
		bmesh.ops.delete(bm, geom=[f for f in bm.faces if (f.calc_center_median().y > 0) != keep_left], context='FACES')
		bm.to_mesh(o.data)
		bm.free()
	left.name, obj.name = left_name, right_name


def join(objs, name):
	with bpy.context.temp_override(active_object=objs[0], selected_editable_objects=objs, selected_objects=objs):
		bpy.ops.object.join()
	objs[0].name = objs[0].data.name = name
	return objs[0]


def centre(o):
	vs = [v.co for v in o.data.vertices]
	return mathutils.Vector([(min(v[i] for v in vs) + max(v[i] for v in vs)) / 2 for i in range(3)])


for src, stem in (("Tyre_low.001_Tire_0", "TyreF"), ("Tyre_low.003_Tire_0", "TyreR"),
		("Tyre_low.005_Alloy_0", "AlloyF"), ("Tyre_low.006_Alloy_0", "AlloyR")):
	split_by_y(scene.objects[src], stem + "_L", stem + "_R")
wheels = {corner: join([scene.objects[f"Tyre{corner[0]}_{side}"], scene.objects[f"Alloy{corner[0]}_{side}"]], "Wheel_" + corner)
	for corner, side in (("FL", "L"), ("FR", "R"), ("RL", "L"), ("RR", "R"))}
body = join([o for o in scene.objects if o.type == 'MESH' and not o.name.startswith("Wheel_")], "Body")

# Source: +X forward, +Y left, +Z up. Rotate so forward is -Y (glTF export turns that into +Z), scale to the
# real wheelbase measured between the axle hubs.
front, rear = centre(wheels["FL"]).x, centre(wheels["RL"]).x
to_game = mathutils.Matrix.Rotation(-1.5707963, 4, 'Z') @ mathutils.Matrix.Scale(WHEELBASE / (front - rear), 4)
for o in [body] + list(wheels.values()):
	o.data.transform(to_game)

hubs = {c: centre(w) for c, w in wheels.items()}
ground = min(v.co.z for w in wheels.values() for v in w.data.vertices)
origin = mathutils.Vector((0.0, (hubs["FL"].y + hubs["FR"].y) / 2 + FRONT_AXLE, ground + BODY_HEIGHT))
body.data.transform(mathutils.Matrix.Translation(-origin))
for c, w in wheels.items():
	hub = hubs[c]
	zs = [v.co.z for v in w.data.vertices]
	side = 1.0 if hub.x > 0 else -1.0
	outboard = abs(hub.x) - TRACK_HALF
	w.data.transform(mathutils.Matrix.Translation((side * outboard, 0, 0))
		@ mathutils.Matrix.Scale(TYRE_RADIUS / ((max(zs) - min(zs)) / 2), 4) @ mathutils.Matrix.Translation(-hub))
	w.location = (side * TRACK_HALF, hub.y - origin.y, hub.z - origin.z)

objs = [body] + list(wheels.values())
for o in scene.objects:
	o.select_set(o in objs)
with bpy.context.temp_override(scene=scene, active_object=body, selected_objects=objs):
	bpy.ops.export_scene.gltf(filepath=OUTPUT, export_format='GLB', use_selection=True, export_yup=True,
		export_apply=True, export_image_format='JPEG', export_jpeg_quality=85, export_materials='EXPORT')
print("wrote", OUTPUT, round(os.path.getsize(OUTPUT) / 1e6, 1), "MB")
