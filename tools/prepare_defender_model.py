# Rebuilds assets/models/defender110.glb from the Sketchfab download (see CREDITS.md):
#   /Applications/Blender.app/Contents/MacOS/Blender --background --python tools/prepare_defender_model.py
#
# The source is a 2011 Defender 110 Station Wagon, the 2.4 TDCi Puma (power bulge, stock bumper and grille, no
# snorkel), 1.28 M triangles of flat untextured materials, lying with -Y up and its nose at -Z. This turns it
# upright facing -Y with left at +X, scales it to the Puma's 2.794 m wheelbase, splits the wheels per corner
# (the source joins some tyres across corners; the door-mounted spare stays on the body), paints it Stornoway
# Grey metallic with flat-colour trim, glass and lamps, trims it to ~150k triangles (the cabin and chassis
# hardest, small parts like the badges not at all) and puts it in the game's frame: +Z forward, +Y up, +X
# left, origin at the physics body centre (BODY_HEIGHT above ground, FRONT_AXLE behind the front axle). Each
# Wheel_* node sits at its physics hub, its mesh scaled to the physics tyre radius and moved to the physics
# track. The glass is cut out as on the LC79 (a mask material whose alpha is under the cutoff); the round
# headlamp lenses are Main_Headlights. The high-mounted stop lamp in the rear window is cut out.
# The built model has been refined since (the chassis and suspension nodes by hand; the spare and the window glass,
# which this decimation tore, by tools/fix_defender_spare.py and tools/fix_defender_glass.py): rerunning this from the
# source throws those away.
import bmesh
import bpy
import mathutils
import numpy as np
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets/models/defender110_puma_source.glb")
OUTPUT = os.path.join(ROOT, "assets/models/defender110.glb")
WHEELBASE, TRACK_HALF, TYRE_RADIUS, BODY_HEIGHT, FRONT_AXLE = 2.794, 0.743, 0.403, 1.25, 1.52
TARGET_TRIANGLES, WHEEL_TRIANGLES = 150000, 9000


def srgb(hex_colour):
	c = [int(hex_colour[i:i + 2], 16) / 255 for i in (0, 2, 4)]
	return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c] + [1.0]


def image(name, rgba):
	"""A generated texture from an (h, w, 4) array of 0..1."""
	h, w = rgba.shape[:2]
	img = bpy.data.images.new(name, w, h, alpha=True)
	img.pixels.foreach_set(rgba.astype(np.float32).ravel())
	img.pack()
	return img


def material(name, colour, metallic=0.0, roughness=0.5, cutout=False):
	m = bpy.data.materials.new(name)
	m.use_nodes = True
	nodes, links = m.node_tree.nodes, m.node_tree.links
	bsdf = next(n for n in nodes if n.type == 'BSDF_PRINCIPLED')
	bsdf.inputs["Base Color"].default_value = srgb(colour)
	bsdf.inputs["Metallic"].default_value = metallic
	bsdf.inputs["Roughness"].default_value = roughness
	if metallic > 0:  # the game's untextured metal-rough texel is non-metal: carry it in a flat image (factors export as 1)
		tex, sep = nodes.new('ShaderNodeTexImage'), nodes.new('ShaderNodeSeparateColor')
		tex.image = image(name + "_MR", np.tile([0.0, roughness, metallic, 1.0], (4, 4, 1)))
		tex.image.colorspace_settings.name = 'Non-Color'
		links.new(tex.outputs["Color"], sep.inputs["Color"])
		links.new(sep.outputs["Green"], bsdf.inputs["Roughness"])
		links.new(sep.outputs["Blue"], bsdf.inputs["Metallic"])
	if cutout:  # Math "Round" on the alpha exports as glTF MASK, cutoff 0.5: an alpha of 0.25 cuts it all out
		tex, rnd = nodes.new('ShaderNodeTexImage'), nodes.new('ShaderNodeMath')
		tex.image = image(name, np.dstack([np.zeros((8, 8, 3)), np.full((8, 8), 0.25)]))
		rnd.operation = 'ROUND'
		links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
		links.new(tex.outputs["Alpha"], rnd.inputs[0])
		links.new(rnd.outputs[0], bsdf.inputs["Alpha"])
	return m


M = {
	"paint": material("Paint", "707174", metallic=0.6, roughness=0.3),  # Stornoway Grey metallic (LRC 1AE), measured off photos in sun
	"roof": material("Roof", "ecece6", roughness=0.65),  # a matte white contrast roof
	"trim": material("Trim_Black", "1c1c1c", roughness=0.75),
	"gloss_black": material("Black", "141414", roughness=0.4),
	"chrome": material("Chrome", "e6e6e6", metallic=1.0, roughness=0.12),
	"silver": material("Silver", "a8abae", metallic=1.0, roughness=0.35),
	"interior": material("Interior", "2a2a2c", roughness=0.85),
	"under": material("Underbody", "232323", metallic=0.3, roughness=0.7),
	"lens": material("Main_Headlights", "dce0e6", roughness=0.05),  # the game finds the lamps by this name
	"clear": material("Lamp_Clear", "e8e8e8", roughness=0.05),
	"amber": material("Lamp_Amber", "f08a14", roughness=0.1),
	"red": material("Lamp_Red", "a8100c", roughness=0.1),
	"glass": material("Glass", "000000", roughness=0.05, cutout=True),
	"alpine": material("Alpine_Glass", "18241f", roughness=0.05),  # the alpine lights: tinted, not cut out (through
	# them the eye went straight out of the other side, the ground shining through the roof)
	"badge_green": material("Badge_Green", "0e4a2a", roughness=0.2),  # the Land Rover oval
	"badge": material("Badge", "c8c8c8", metallic=1.0, roughness=0.2),
	"plate": material("Plate", "f2f2f2", roughness=0.4),
	"plate_text": material("Plate_Text", "101010", roughness=0.5),
	"plate_yellow": material("Plate_Yellow", "e8b818", roughness=0.4),
	"rim": material("Rim", "b4b7ba", metallic=1.0, roughness=0.35),  # silver 16" alloys
	"tyre": material("Tyre", "1e1e1e", roughness=0.9),
}
SOURCE_MATERIAL = {
	"carpaint": "paint", "black": "trim", "chrome": "chrome", "mirror": "chrome", "mattemetal": "silver",
	"interior": "interior", "brakedisk": "under", "windowglass": "glass", "clearglass": "clear", "darkglass": "red",
	"orangeglass": "amber", "redglass": "red", "green": "badge_green", "gold": "badge", "Material__1": "plate",
	"Material__2": "plate_text", "Material__3": "plate", "Material__4": "plate_yellow", "material": "rim", "tire": "tyre",
}
BY_OBJECT = {"Object_49": "lens"}  # the two round 7" lenses (the source's clear glass covers every lamp)

scene = bpy.context.scene  # run with --background: a fresh startup scene, cleared below
for o in list(scene.objects):
	bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.import_scene.gltf(filepath=SOURCE)

# Upright, facing -Y: source (x, y, z) -> (x, z, -y), a rotation, so left stays left.
upright = mathutils.Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))
meshes = [o for o in scene.objects if o.type == 'MESH']
for o in meshes:  # bake transforms into the meshes, map the materials and drop the empty hierarchy
	if o.data.users > 1:
		o.data = o.data.copy()
	o.data.transform(upright @ o.matrix_world)
	o.parent = None
	o.matrix_world = mathutils.Matrix.Identity(4)
	for slot in o.material_slots:
		slot.material = M[BY_OBJECT.get(o.name.split(".")[0]) or SOURCE_MATERIAL[slot.material.name.split(".")[0]]]
for o in [o for o in scene.objects if o not in meshes]:
	bpy.data.objects.remove(o, do_unlink=True)


def bounds(objs):
	vs = [v.co for o in objs for v in o.data.vertices]
	return (mathutils.Vector([min(v[i] for v in vs) for i in range(3)]), mathutils.Vector([max(v[i] for v in vs) for i in range(3)]))


def triangles(o):
	return sum(len(p.vertices) - 2 for p in o.data.polygons)


def join(objs, name):
	with bpy.context.temp_override(active_object=objs[0], selected_editable_objects=objs, selected_objects=objs):
		bpy.ops.object.join()
	objs[0].name = objs[0].data.name = name
	return objs[0]


def islands(bm):
	"""The mesh's connected pieces, as lists of faces."""
	seen, out = set(), []
	for f in bm.faces:
		if f.index in seen:
			continue
		seen.add(f.index)
		stack, piece = [f], []
		while stack:
			g = stack.pop()
			piece.append(g)
			for h in (h for e in g.edges for h in e.link_faces if h.index not in seen):
				seen.add(h.index)
				stack.append(h)
		out.append(piece)
	return out


# The alpine lights: the glass's pieces wholly above the side windows' tops (1.75 m up), tinted, not cut out
# (through them the eye went straight out of the other side, the ground shining through the roof); their boxes,
# a little grown, say what frames them.
alpine = []
for o in [o for o in meshes if o.data.materials[0] == M["glass"]]:
	o.data.materials.append(M["alpine"])
	bm = bmesh.new()
	bm.from_mesh(o.data)
	for piece in islands(bm):
		vs = [v.co for f in piece for v in f.verts]
		if min(v.z for v in vs) >= 1.75 and min(abs(v.x) for v in vs) > 0.5:  # along the roof's sides
			alpine.append((mathutils.Vector([min(v[k] for v in vs) - 0.03 for k in range(3)]),
				mathutils.Vector([max(v[k] for v in vs) + 0.03 for k in range(3)])))
			for f in piece:
				f.material_index = 1
	bm.to_mesh(o.data)
	bm.free()


# The contrast roof: the roof skin, its gutters and seams are the paint's pieces wholly above the side windows'
# tops (the windscreen frame and rear door reach higher but start lower). The alpine lights' black is their own
# gasket in the trim (kept whole below); paint pieces round them stay white (black, trimmed with the body, they
# shredded into slivers).
for o in [o for o in meshes if o.data.materials[0] == M["paint"]]:
	o.data.materials.append(M["roof"])
	bm = bmesh.new()
	bm.from_mesh(o.data)
	for piece in islands(bm):
		if min(v.co.z for f in piece for v in f.verts) >= 1.75:
			for f in piece:
				f.material_index = 1
	bm.to_mesh(o.data)
	bm.free()


def is_tyre(o):
	"""One whole tyre: as tall as it is long (or wide, the spare), and narrow the other way."""
	lo, hi = bounds([o])
	thin, a, b = sorted(hi - lo)
	return o.data.materials[0] == M["tyre"] and thin < 0.3 and abs(a - b) < 0.02 and a > 0.6


# The hubs: the centres of the whole tyres; the spare is the one up high.
centres = [sum(bounds([o]), mathutils.Vector()) / 2 for o in meshes if is_tyre(o)]
spare = max(centres, key=lambda c: c.z)
hubs = {("F" if c.y < 0 else "R") + ("L" if c.x > 0 else "R"): c for c in centres if c is not spare}
assert len(hubs) == 4, hubs

# Each wheel's parts: every face of the tyres, rims, brake discs and wheel nuts within a tyre's radius of a hub
# (the spare's stay on the body).
WHEEL_MATERIALS = {M["tyre"], M["rim"], M["under"], M["chrome"]}
parts = {c: [] for c in hubs}
for o in [o for o in meshes if o.data.materials[0] in WHEEL_MATERIALS]:
	bm = bmesh.new()
	bm.from_mesh(o.data)
	corner_of = {}
	for f in bm.faces:
		p = f.calc_center_median()
		c = min(hubs, key=lambda c: (p - hubs[c]).length)
		if (p - hubs[c]).length < 0.42 and (p - spare).length > 0.42:
			corner_of[f.index] = c
	if not corner_of:
		bm.free()
		continue
	for c in set(corner_of.values()):
		w = o.copy()
		w.data = o.data.copy()
		scene.collection.objects.link(w)
		wb = bm.copy()
		bmesh.ops.delete(wb, geom=[f for f in wb.faces if corner_of.get(f.index) != c], context='FACES')
		wb.to_mesh(w.data)
		wb.free()
		parts[c].append(w)
	bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.index in corner_of], context='FACES')
	bm.to_mesh(o.data)
	bm.free()
	if not o.data.polygons:
		meshes.remove(o)
		bpy.data.objects.remove(o, do_unlink=True)
wheels = {c: join(parts[c], "Wheel_" + c) for c in ("FL", "FR", "RL", "RR")}
body_parts = list(meshes)
# The alpine lights' black gaskets (the trim's faces within their glass's box, grown) as parts of their own, left whole:
# trimmed with the rest of the black trim, the thin rings broke into shards floating over the roof.
for o in [o for o in body_parts if o.data.materials[0] == M["trim"]]:
	near = [p.index for p in o.data.polygons if any(all(lo[k] - 0.05 <= o.data.vertices[v].co[k] <= hi[k] + 0.05
		for v in p.vertices for k in range(3)) for lo, hi in alpine)]
	if not near:
		continue
	gasket = o.copy()
	gasket.data = o.data.copy()
	gasket.name = "Gasket"
	scene.collection.objects.link(gasket)
	for obj, drop in ((gasket, set(range(len(o.data.polygons))) - set(near)), (o, set(near))):
		bm = bmesh.new()
		bm.from_mesh(obj.data)
		bm.faces.ensure_lookup_table()
		bmesh.ops.delete(bm, geom=[bm.faces[i] for i in drop], context='FACES')
		bm.to_mesh(obj.data)
		bm.free()
	body_parts.append(gasket)

# Scale to the Puma's wheelbase (the source was normalised to a 4.6 m longest side).
scale = mathutils.Matrix.Scale(WHEELBASE / ((hubs["RL"].y + hubs["RR"].y - hubs["FL"].y - hubs["FR"].y) / 2), 4)
for o in body_parts + list(wheels.values()):
	o.data.transform(scale)
hubs = {c: scale @ h for c, h in hubs.items()}


def decimate(o, ratio):
	if ratio < 1:
		m = o.modifiers.new("trim", 'DECIMATE')
		m.ratio = ratio
		m.use_collapse_triangulate = True
		with bpy.context.temp_override(object=o, active_object=o):
			bpy.ops.object.modifier_apply(modifier=m.name)


# Trim: each wheel to WHEEL_TRIANGLES, then the body's parts by one collapse ratio that fits the rest of the budget,
# a third of it for the cabin and chassis; parts under 1500 triangles (badges, lamps, plates) and the gaskets are left
# alone.
for o in wheels.values():
	decimate(o, WHEEL_TRIANGLES / triangles(o))
left = TARGET_TRIANGLES - sum(triangles(o) for o in wheels.values())
weight = {o: 0 if triangles(o) < 1500 or o.name.startswith("Gasket") else 1 / 3 if o.data.materials[0] in (M["interior"], M["under"]) else 1 for o in body_parts}
fixed = sum(triangles(o) for o in body_parts if not weight[o])
k = (left - fixed) / sum(triangles(o) * weight[o] for o in body_parts)
for o in body_parts:
	if weight[o]:
		decimate(o, k * weight[o])
body = join(body_parts, "Body")
for o in [body] + list(wheels.values()):  # the source's normals smear over the trimmed panels' long triangles
	with bpy.context.temp_override(object=o, active_object=o):
		bpy.ops.mesh.customdata_custom_splitnormals_clear()
	o.data.polygons.foreach_set("use_smooth", [True] * len(o.data.polygons))
	o.data.set_sharp_from_angle(angle=0.6)

ground = sum(h.z for h in hubs.values()) / 4 - TYRE_RADIUS  # the physics hubs sit a tyre radius up
origin = mathutils.Vector((0.0, (hubs["FL"].y + hubs["FR"].y) / 2 + FRONT_AXLE, ground + BODY_HEIGHT))  # forward is -Y
body.data.transform(mathutils.Matrix.Translation(-origin))
# No high-mounted stop lamp: the source's red lens up in the rear door's window, with its chrome reflector and bulb
# (those materials' faces centred in its box; the game's frame on Blender's axes, the rear +Y). The user's call.
STOP_LAMP = ((-0.11, 0.11), (2.13, 2.19), (0.49, 0.61))
bm = bmesh.new()
bm.from_mesh(body.data)
names = [m.name for m in body.data.materials]
bmesh.ops.delete(bm, geom=[f for f in bm.faces if names[f.material_index] in ("Lamp_Red", "Chrome", "Lamp_Clear")
	and all(lo <= c <= hi for c, (lo, hi) in zip(f.calc_center_median(), STOP_LAMP))], context='FACES')
bm.to_mesh(body.data)
bm.free()
radius = {}
for c, w in wheels.items():
	hub = hubs[c]
	radius[c] = (bounds([w])[1].z - bounds([w])[0].z) / 2
	w.data.transform(mathutils.Matrix.Scale(TYRE_RADIUS / radius[c], 4) @ mathutils.Matrix.Translation(-hub))
	w.location = (TRACK_HALF if hub.x > 0 else -TRACK_HALF, hub.y - origin.y, TYRE_RADIUS - BODY_HEIGHT)

objs = [body] + list(wheels.values())
for o in scene.objects:
	o.select_set(o in objs)
with bpy.context.temp_override(scene=scene, active_object=body, selected_objects=objs):
	bpy.ops.export_scene.gltf(filepath=OUTPUT, export_format='GLB', use_selection=True, export_yup=True,
		export_apply=True, export_image_format='AUTO', export_materials='EXPORT')

lo, hi = bounds([body])
print("wrote", OUTPUT, round(os.path.getsize(OUTPUT) / 1e6, 1), "MB,", sum(triangles(o) for o in objs), "triangles")
print("source track %.3f, tyre radius %.3f;  body box (game frame): x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f" % (
	hubs["FL"].x - hubs["FR"].x, radius["FL"], lo.x, hi.x, lo.z, hi.z, -hi.y, -lo.y))
