# Rebuilds assets/models/corolla.glb from the Sketchfab download (see CREDITS.md):
#   /Applications/Blender.app/Contents/MacOS/Blender --background --python tools/prepare_corolla_model.py
#
# The source is a BeamNG mod export of the E100 Corolla sedan (CorollaDX_* parts), already 4.27 m long and
# facing -Y with left at +X. It carries every optional part on top of each other (TRD/flat/"retard"
# bumpers, *_alt trim, skirts, spoiler, mudflaps, a 2GR swap, 4WS arms...), no tyres and no textures:
# BeamNG paints it in game. This keeps one stock sedan (KEEP below: stock bumpers, grille and lamps,
# black trim, closed antenna; of the engine bay only the stock engine, seen from below), paints it a
# solid maroon with flat-colour trim, glass and lamps, builds the wheels (a lathed 175/65R14 tyre with
# a generated tread texture, a steel rim and the stock hubcap) and puts it in the
# game's frame as prepare_landcruiser_model.py does: origin at the physics body centre, BODY_HEIGHT above
# ground and FRONT_AXLE behind the front axle; each Wheel_* node at its hub, its mesh at the physics tyre
# radius. The glass is cut out as on the LC79 (a mask material whose alpha is under the cutoff), the
# headlamp lens is Main_Headlights. The wheelbase is the model's own (2.42 m, the real car's 2.465);
# vehicles/corolla/vehicle.json uses what this prints.
import bmesh
import bpy
import math
import mathutils
import numpy as np
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets/models/corolla_source.glb")
OUTPUT = os.path.join(ROOT, "assets/models/corolla.glb")
TYRE_RADIUS, TYRE_WIDTH, RIM_RADIUS = 0.29, 0.175, 0.178  # 175/65R14
TRACK_HALF = 0.715  # the tyres' centre planes, in the arches of a body 1.63 m wide (the real AE101: 1.685, 1.46 track)
BODY_HEIGHT, FRONT_AXLE = 0.70, 1.20
TARGET_TRIANGLES = 150000

# The parts of a stock sedan (BeamNG part names); everything else (alternates, engines, brakes and hubs
# hidden by the wheels, the stray tree) is dropped.
KEEP = {"body", "body2", "hood", "trunk", "trunkmid", "fender_L", "fender_R", "bumper_F", "bumper_R",
	"grille", "logo_F_grille", "radsupport", "radiator", "headlightframe_L", "headlightframe_R",
	"headlightglass_L", "headlightglass_R", "foglight_L", "foglight_R", "fenderplastic_L", "fenderplastic_R",
	"taillight_L", "taillight_R", "chmsl", "lettering_DX", "lettering_trunk", "antenna_close", "exhausttip",
	"windshield", "backlight", "mirror_L", "mirror_R",
	*(f"{p}_{c}" for p in ("door", "doorglass", "doorplastic") for c in ("FL", "FR", "RL", "RR")),
	"basedoorpanel_FL", "basedoorpanel_FR", "steer", "needle_speedo", "needle_tacho", "console5",
	"engine", "engbaycrap", "lowerarm_F", "strut_F", "halfshaft_F", "subframe_R", "trailingarm_R", "lowerarm_R", "upperarm_R",
	"tierod_R", "swaybar_R", "coilover_R"}


def srgb(hex_colour):
	c = [int(hex_colour[i:i + 2], 16) / 255 for i in (0, 2, 4)]
	return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c] + [1.0]


def material(name, colour, metallic=0.0, roughness=0.5, image=None, cutout=False):
	m = bpy.data.materials.new(name)
	m.use_nodes = True
	bsdf = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
	bsdf.inputs["Base Color"].default_value = srgb(colour)
	bsdf.inputs["Metallic"].default_value = metallic
	bsdf.inputs["Roughness"].default_value = roughness
	if image:
		tex = m.node_tree.nodes.new('ShaderNodeTexImage')
		tex.image = image
		m.node_tree.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
		if cutout:  # Math "Round" on the alpha exports as glTF MASK, cutoff 0.5
			rnd = m.node_tree.nodes.new('ShaderNodeMath')
			rnd.operation = 'ROUND'
			m.node_tree.links.new(tex.outputs["Alpha"], rnd.inputs[0])
			m.node_tree.links.new(rnd.outputs[0], bsdf.inputs["Alpha"])
	return m


def image(name, rgba):
	"""A generated texture from an (h, w, 4) array of 0..1, row 0 at the bottom."""
	h, w = rgba.shape[:2]
	img = bpy.data.images.new(name, w, h, alpha=True)
	img.pixels.foreach_set(rgba.astype(np.float32).ravel())
	img.pack()
	return img


# The tyre's cross-section, (x, r) from the outer bead over the tread to the inner one, the outer face at +X.
w, r_in = TYRE_WIDTH / 2, RIM_RADIUS + 0.004
tyre_profile = [(0.072, r_in), (0.081, 0.198), (0.0865, 0.218), (w, 0.240), (0.086, 0.258), (0.080, 0.272),
	(0.072, 0.282), (0.064, 0.2875), (0.054, TYRE_RADIUS - 0.0005), (0.03, TYRE_RADIUS), (0.0, TYRE_RADIUS)]
tyre_profile += [(-x, r) for x, r in reversed(tyre_profile[:-1])]  # mirrored across the tread
lengths = np.cumsum([0] + [math.dist(a, b) for a, b in zip(tyre_profile, tyre_profile[1:])])
tread_v = lengths / lengths[-1]  # each profile point's texture v

# The tyre's texture: u round the tyre, v across its profile (sidewall, tread, sidewall). Three
# circumferential grooves and slanted sipes on the tread, plain rubber with a raised rim line on the walls.
TREAD_V = (tread_v[7], tread_v[-8])  # the tread, between the shoulders at x = +-0.064
u =np.linspace(0, 1, 1024, endpoint=False)[None, :]
v = (np.arange(256)[:, None] + 0.5) / 256
grey = np.full((256, 1024), 0.055)
across = (v - TREAD_V[0]) / (TREAD_V[1] - TREAD_V[0])  # 0..1 over the tread
on_tread = (across > 0.03) & (across < 0.97)
blocks = (u * 64 + np.where(across < 0.5, 1.0, -1.0) * across * 1.4) % 1.0  # 64 tread pitches, chevroned
grey = np.where(on_tread, 0.075, grey)
grey = np.where(on_tread & (blocks < 0.10), 0.025, grey)  # sipes
for g in (0.22, 0.5, 0.78):
	grey = np.where(np.abs(across - g) < 0.035, 0.02, grey)  # grooves
grey = np.where(np.abs(np.abs(v - 0.5) - 0.42) < 0.008, 0.09, grey)  # the rim protector line
grey = grey * (1.0 + 0.08 * np.sin(u * 900 + v * 37) * np.sin(v * 211))  # a little rubber mottling
tyre_image = image("Tyre", np.dstack([grey, grey, grey, np.ones_like(grey)]))

M = {  # the source's material (BeamNG name, suffix stripped) -> ours
	"paint": material("Paint", "5a0f1c", roughness=0.3),  # maroon, a 90s solid red
	"trim": material("Trim_Black", "1c1c1c", roughness=0.75),
	"gloss_black": material("Black", "141414", roughness=0.4),
	"chrome": material("Chrome", "e6e6e6", metallic=1.0, roughness=0.12),
	"silver": material("Silver", "b4b4b4", metallic=1.0, roughness=0.3),
	"interior": material("Interior", "2a2a2c", roughness=0.8),
	"cloth": material("Seat_Cloth", "36363a", roughness=0.95),
	"carpet": material("Carpet", "1e1e20", roughness=1.0),
	"under": material("Underbody", "232323", metallic=0.3, roughness=0.7),
	"lens": material("Main_Headlights", "dce0e6", roughness=0.05),  # the game finds the lamps by this name
	"amber": material("Lamp_Amber", "f08a14", roughness=0.1),
	"red": material("Lamp_Red", "a8100c", roughness=0.1),
	"garnish": material("Garnish", "4a0606", roughness=0.1),  # the smoked red panel between the tail lamps
	"clear": material("Lamp_Clear", "e8e8e8", roughness=0.05),
	"reflector": material("Lamp_Reflector", "c8c8c8", metallic=1.0, roughness=0.25),
	"glass": material("Glass", "000000", roughness=0.05, cutout=True,  # cut out, as the LC79's
		image=image("Glass", np.dstack([np.zeros((8, 8, 3)), np.full((8, 8), 0.25)]))),
	"hubcap": material("Hubcap", "b8bcc0", metallic=0.7, roughness=0.3),
	"rim": material("Rim", "3a3c3e", metallic=0.5, roughness=0.5),
	"tyre": material("Tyre", "ffffff", roughness=0.9, image=tyre_image),
}
SOURCE_MATERIAL = {
	"CorollaDX": "paint", "CorollaDX_doorshut": "paint", "CorollaDX_nodamage": "trim", "CorollaDX_black": "gloss_black",
	"CorollaDX_dinghyblack": "gloss_black", "CorollaDX_chrome": "chrome", "CorollaDX_badge": "chrome",
	"CorollaDX_silver": "silver", "CorollaDX_body": "interior", "CorollaDX_dark": "interior",
	"CorollaDX_plastic": "interior", "CorollaDX_plastic_detailed": "interior", "CorollaDX_misc": "gloss_black",
	"CorollaDX_misc_light": "interior", "CorollaDX_detail": "gloss_black", "CorollaDX_detail_light": "clear",
	"CorollaDX_lether": "cloth", "CorollaDX_velur": "cloth", "CorollaDX_floor": "carpet", "CorollaDX_mats": "carpet",
	"CorollaDX_undercarriage": "under", "CorollaDX_engine": "under", "pessima": "under",
	"CorollaDX_headlight": "lens", "CorollaDX_highbeam": "lens", "CorollaDX_signal_FL": "amber",
	"CorollaDX_signal_FR": "amber", "CorollaDX_signal_L": "amber", "CorollaDX_signal_R": "amber",
	"CorollaDX_taillight": "red", "CorollaDX_chmsl": "red", "CorollaDX_reverselight": "clear",
	"CorollaDX_lights": "reflector", "CorollaDX_glass": "glass", "CorollaDX_wheel": "hubcap",
	"YotaDigiClock": "gloss_black",
}

scene = bpy.context.scene  # run with --background: a fresh startup scene, cleared below
for o in list(scene.objects):
	bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.import_scene.gltf(filepath=SOURCE)


def part(o):
	"""The BeamNG part a mesh belongs to: its parent node, less the CorollaDX_ prefix."""
	return o.parent.name.removeprefix("CorollaDX_") if o.parent else ""


body_parts = [o for o in scene.objects if o.type == 'MESH' and part(o) in KEEP]
hubcap = next(o for o in scene.objects if o.type == 'MESH' and part(o) == "hubcap")
discs = {part(o)[-2:]: o for o in scene.objects if o.type == 'MESH' and part(o) in ("brakedisc_" + c for c in ("FL", "FR", "RL", "RR"))}
kept = body_parts + [hubcap] + list(discs.values())
for o in kept:  # bake transforms into the meshes and drop the hierarchy
	if o.data.users > 1:
		o.data = o.data.copy()
	for slot in o.material_slots if o not in discs.values() else []:
		name = slot.material.name.split(".")[0]
		if name.startswith("CorollaDX_dashboard_"):  # the warning lamps
			name = "CorollaDX_detail"
		slot.material = M["garnish" if (part(o), name) == ("trunkmid", "CorollaDX_lights") else SOURCE_MATERIAL[name]]
	o.data.transform(o.matrix_world)
	o.parent = None
	o.matrix_world = mathutils.Matrix.Identity(4)
for o in [o for o in scene.objects if o not in kept]:
	bpy.data.objects.remove(o, do_unlink=True)


def bounds(objs):
	vs = [v.co for o in objs for v in o.data.vertices]
	return (mathutils.Vector([min(v[i] for v in vs) for i in range(3)]), mathutils.Vector([max(v[i] for v in vs) for i in range(3)]))


hubs = {c: (bounds([o])[0] + bounds([o])[1]) / 2 for c, o in discs.items()}  # the brake discs' centres
for o in discs.values():  # hidden by the wheels
	bpy.data.objects.remove(o, do_unlink=True)


def join(objs, name):
	with bpy.context.temp_override(active_object=objs[0], selected_editable_objects=objs, selected_objects=objs):
		bpy.ops.object.join()
	objs[0].name = objs[0].data.name = name
	return objs[0]


def triangles(o):
	return sum(len(p.vertices) - 2 for p in o.data.polygons)


body = join(body_parts, "Body")  # one primitive per material in the export


def lathe(bm, profile, mat_index, segments, v_of=None):
	"""Revolve (x, r) points about the X axis; v_of gives each profile point's texture v (else no UVs)."""
	uv = bm.loops.layers.uv.verify()
	rings = [[bm.verts.new((x, r * math.cos(a), r * math.sin(a))) for x, r in profile]
		for a in (2 * math.pi * i / segments for i in range(segments))]
	for i in range(segments):
		a, b = rings[i], rings[(i + 1) % segments]
		for j in range(len(profile) - 1):
			f = bm.faces.new((a[j], a[j + 1], b[j + 1], b[j]))
			f.material_index = mat_index
			if v_of is not None:
				for loop, (k, jj) in zip(f.loops, ((i, j), (i, j + 1), (i + 1, j + 1), (i + 1, j))):
					loop[uv].uv = (k / segments, v_of[jj])


# The wheel, outer face at +X (the left side; the right wheels are mirrored), axle along X.
rim_profile = [(0.074, 0.188), (0.077, 0.185), (0.075, RIM_RADIUS), (0.06, RIM_RADIUS - 0.006), (-0.06, RIM_RADIUS - 0.006),
	(-0.075, RIM_RADIUS), (-0.077, 0.185), (-0.074, 0.188)]
disc_profile = [(0.02, RIM_RADIUS - 0.006), (0.03, 0.12), (0.03, 0.0)]  # the mounting dish behind the hubcap
bm = bmesh.new()
lathe(bm, tyre_profile, 0, 72, tread_v)
lathe(bm, rim_profile, 1, 48)
lathe(bm, disc_profile, 1, 24)
bmesh.ops.remove_doubles(bm, verts=[v for v in bm.verts if abs(v.co.y) < 1e-6 and abs(v.co.z) < 1e-6], dist=1e-5)
wheel_mesh = bpy.data.meshes.new("Wheel")
bm.to_mesh(wheel_mesh)
bm.free()
for m in (M["tyre"], M["rim"]):
	wheel_mesh.materials.append(m)
wheel = bpy.data.objects.new("Wheel", wheel_mesh)
scene.collection.objects.link(wheel)
with bpy.context.temp_override(active_object=wheel, selected_editable_objects=[wheel], selected_objects=[wheel], object=wheel):
	bpy.ops.object.shade_smooth_by_angle(angle=math.radians(50))
# The stock hubcap, modelled at the origin for BeamNG to place; its dome faces +X. Set into the rim lip.
lo_x = min(v.co.x for v in hubcap.data.vertices)
hubcap.data.transform(mathutils.Matrix.Translation((0.072 - lo_x, 0, 0)))
wheel = join([wheel, hubcap], "Wheel")

ground = min(h.z for h in hubs.values()) - TYRE_RADIUS  # the source sits a touch nose up: keep its pitch
origin = mathutils.Vector((0.0, (hubs["FL"].y + hubs["FR"].y) / 2 + FRONT_AXLE, ground + BODY_HEIGHT))  # forward is -Y
body.data.transform(mathutils.Matrix.Translation(-origin))
wheels = {}
for c in ("FL", "FR", "RL", "RR"):
	o = wheel.copy()
	o.data = wheel.data.copy()
	scene.collection.objects.link(o)
	if c[1] == "R":  # mirror to put the hubcap outboard on the right
		o.data.transform(mathutils.Matrix.Scale(-1, 4, (1, 0, 0)))
		o.data.flip_normals()
	o.name = o.data.name = "Wheel_" + c
	o.location = (TRACK_HALF if c[1] == "L" else -TRACK_HALF, hubs[c].y - origin.y, TYRE_RADIUS - BODY_HEIGHT)
	wheels[c] = o
bpy.data.objects.remove(wheel, do_unlink=True)

if triangles(body) > TARGET_TRIANGLES - sum(triangles(o) for o in wheels.values()):
	raise SystemExit("over the triangle budget: decimate here")  # it isn't: 85k

objs = [body] + list(wheels.values())
for o in scene.objects:
	o.select_set(o in objs)
with bpy.context.temp_override(scene=scene, active_object=body, selected_objects=objs):
	bpy.ops.export_scene.gltf(filepath=OUTPUT, export_format='GLB', use_selection=True, export_yup=True,
		export_apply=True, export_image_format='JPEG', export_jpeg_quality=85, export_materials='EXPORT')


# What vehicle.json needs (game frame: +Z forward, +Y up, +X left, origin at the body centre).
lo, hi = bounds([body])
mirrors = [v.co.x for v in body.data.vertices if v.co.z + origin.z < 0.8]  # below the mirrors
print("wrote", OUTPUT, round(os.path.getsize(OUTPUT) / 1e6, 1), "MB,", sum(triangles(o) for o in objs), "triangles")
print("wheelbase %.3f  track %.3f  tyre radius %.3f width %.3f  body centre %.2f above ground, %.2f behind the front axle" % (
	hubs["RL"].y - hubs["FL"].y, 2 * TRACK_HALF, TYRE_RADIUS, TYRE_WIDTH, BODY_HEIGHT, FRONT_AXLE))
print("body box (game frame): x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f;  width below the mirrors %.3f" % (
	lo.x, hi.x, lo.z, hi.z, -hi.y, -lo.y, max(mirrors) - min(mirrors)))
