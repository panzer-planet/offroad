# Rebuilds assets/models/landcruiser70.glb from the Sketchfab download (see CREDITS.md):
#   /Applications/Blender.app/Contents/MacOS/Blender --background --python tools/prepare_landcruiser_model.py
#
# The source is a single-cab 79 series (the "76" in its title notwithstanding) with its wheels as
# WHEEL_LF/RF/LR/RR, already facing -Y with left at +X. This scales it to the real 5.22 m length,
# merges the body by material, trims it to ~150k triangles, names the headlamp lens Main_Headlights
# and puts it in the game's frame (as prepare_defender_model.py): origin at the physics body centre,
# BODY_HEIGHT above ground and FRONT_AXLE behind the front axle; each Wheel_* node at its hub, its
# mesh scaled to TYRE_RADIUS. The model's own wheelbase (3.027) and track (1.482) come out of this; then
# tools/fix_landcruiser_geometry.py puts on the real truck's (Toyota SA spec sheet: 265/70R16, wheelbase 3180,
# treads 1555 / 1460) by binary surgery on the glb: run it right after this script, as the last step:
#   python tools/fix_landcruiser_geometry.py assets/models/landcruiser70.glb assets/models/landcruiser70.glb
# It expects the 0.445 m wheels and 1.20 / 1.60 frame below; vehicle.json carries its numbers, not what this prints.
# (Untested since the source lives on the Mac: the fix was applied to the glb this wrote, on Windows.)
import bmesh
import bpy
import mathutils
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets/models/landcruiser79_source.glb")
OUTPUT = os.path.join(ROOT, "assets/models/landcruiser70.glb")
LENGTH, TYRE_RADIUS, BODY_HEIGHT, FRONT_AXLE = 5.22, 0.445, 1.20, 1.60  # fix_landcruiser_geometry.py's input: keep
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

def srgb(hex_colour):
	c = [int(hex_colour[i:i + 2], 16) / 255 for i in (0, 2, 4)]
	return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c] + [1.0]


def material(name, colour, metallic=0.0, roughness=0.5):
	m = bpy.data.materials.new(name)
	m.use_nodes = True
	bsdf = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
	bsdf.inputs["Base Color"].default_value = srgb(colour)
	bsdf.inputs["Metallic"].default_value = metallic
	bsdf.inputs["Roughness"].default_value = roughness
	return m


# About half the source's materials are glTF's default flat grey with no texture: these are what
# they are on the truck. The textured ones (seats, tyres, glass, gauges, bull bar...) are kept.
M = {
	"paint": material("Paint", "e8e2cf", roughness=0.3),  # French Vanilla (Toyota 058), the SA bakkie white
	"lettering": material("Lettering", "1a1a1a", roughness=0.35),  # TOYOTA and 4WD on the tailgate
	"chrome": material("Chrome", "e6e6e6", metallic=1.0, roughness=0.12),
	"silver": material("Silver", "b4b4b4", metallic=1.0, roughness=0.3),
	"galvanised": material("Galvanised", "a4a8aa", metallic=1.0, roughness=0.5),
	"trim": material("Trim_Black", "1c1c1c", roughness=0.75),
	"gloss_black": material("Black", "141414", roughness=0.4),
	"interior": material("Interior", "3a3836", roughness=0.8),
	"under": material("Underbody", "3a3632", metallic=0.5, roughness=0.7),
	"lens": material("Main_Headlights", "dce0e6", roughness=0.05),  # the game finds the lamps by this name
	"amber": material("Lamp_Amber", "f08a14", roughness=0.1),
	"red": material("Lamp_Red", "a8100c", roughness=0.1),
	"reflector": material("Lamp_Reflector", "c8c8c8", metallic=1.0, roughness=0.25),
	"rim": material("Rim", "c8cacc", metallic=1.0, roughness=0.35),  # the six-spoke alloys (a flat white texture)
}
SOURCE_MATERIAL = {
	"body": "paint", "TOYOTA": "lettering", "carpaint": "lettering", "chrome": "chrome", "chormes": "chrome",
	"Material_1437": "lens", "HEADLIGHT_ORANGE": "amber", "Material_1466": "red", "S6BAT_FRONT": "reflector",
	"s6bat_5lfy": "reflector", "material": "interior", "Material_14": "gloss_black", "Material_26": "gloss_black",
	"Material_205": "gloss_black", "Material_207": "gloss_black", "Material_362": "gloss_black",
	"Material_1566": "trim", "vehicle_generic_detail2": "trim", "iT_mattmetal__PAINT_4": "galvanised",
	"vehicle_generic_434tyrewallblack": "rim",
}
BY_OBJECT = {  # "chrome" is most of the brightwork; on a 79 only the badges are chrome
	"chrome001_": "trim", "handle001_": "trim", "window_b_metal_molding_": "trim", "windows_chrome001_": "trim",
	"air_intake_2_": "trim", "anth_part2_": "trim", "door_step_": "trim", "hatch_": "trim", "trailer_bolt_": "trim",
	"footstep_b_": "galvanised", "Object012_": "silver", "CHROME_002_": "silver", "Tube_": "under",
	"BRAKE_": "red",
}
for o in meshes:
	for slot in o.material_slots:
		if not slot.material:
			continue
		key = next((k for p, k in BY_OBJECT.items() if o.name.startswith(p)), None)
		key = key or SOURCE_MATERIAL.get(slot.material.name.split(".")[0])
		if key:
			slot.material = M[key]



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
