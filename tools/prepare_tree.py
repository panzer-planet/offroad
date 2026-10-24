# Writes assets/models/foliage/<out>.glb (nodes Tree and TreeFar) and assets/scenery/<out>_impostor.png, a scenery tree,
# from a Poly Haven scan (CC0, see CREDITS.md):
#   blender --background --factory-startup --python tools/prepare_tree.py -- island_tree_01 tree_island
#
# The scan is a million-odd triangles with every leaf its own 24-triangle mesh. Each leaf becomes one quad on its
# own cell of the leaf atlas (the cell's alpha is the shape), and a level keeps a share of the leaves, each grown
# so the crown's cover holds: Tree 22 %, TreeFar 6 %. The trunk and branches are decimated. The impostor atlas is
# 8 views of the Tree level, 256 px each side by side, the camera going round from -Y anticlockwise in 45 degree
# steps (vs_impostor), flat-lit by a white world. The printed size and base go in the map's biome.json.
import bpy
import bmesh
import json
import math
import numpy as np
import os
import random
import sys
import urllib.request

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
asset, out = sys.argv[sys.argv.index("--") + 1:][:2]
CACHE = os.path.join(ROOT, ".cache", "tree", asset)
# level: (share of leaves kept, trunk triangles, branch triangles)
LEVELS = {"Tree": (0.22, 1200, 3500), "TreeFar": (0.06, 500, 800)}
CROWN = 1.0      # a kept leaf grows by sqrt(1 / share) times this, since leaves overlap in the scan
VIEW = 256
# fs_impostor lit the white-world atlas 3.3 x brighter than fs_foliage lit the mesh levels (one tree at noon, mean leaf
# colour in linear light, island_tree_01), and not in proportion: 0.29 left it 1.6 x. The atlas is darkened by this
# so the levels agree (re-measure after changing the tint or the shaders: B/C shots in tools/ctl.py, one tree, High vs Low).
IMPOSTOR_GAIN = 0.18

def download(rel, url):
	dst = os.path.join(CACHE, rel)
	if not os.path.exists(dst):
		os.makedirs(os.path.dirname(dst), exist_ok=True)
		req = urllib.request.Request(url, headers={"User-Agent": "offroad-tools"})
		with open(dst, "wb") as f:
			f.write(urllib.request.urlopen(req).read())
	return dst

api = urllib.request.Request("https://api.polyhaven.com/files/" + asset, headers={"User-Agent": "offroad-tools"})
files = json.load(urllib.request.urlopen(api))
gltf = files["gltf"]["1k"]["gltf"]
path = download(asset + ".gltf", gltf["url"])
for rel, f in gltf["include"].items():
	download(rel, f["url"])
alpha_path = download("textures/leaves_alpha.png", files["leaves_alpha"]["1k"]["png"]["url"])

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=path)
src = next(o for o in bpy.data.objects if o.type == "MESH")
src_mesh = src.data
mats = list(src_mesh.materials)
leaf_index = next(i for i, m in enumerate(mats) if "leaves" in m.name)

def colour_image(material):
	return next(n.image for n in material.node_tree.nodes if n.type == "TEX_IMAGE")

def simple_material(name, image, alpha=False):
	m = bpy.data.materials.new(name)
	m.use_nodes = True
	tree = m.node_tree
	bsdf = next(n for n in tree.nodes if n.type == "BSDF_PRINCIPLED")
	tex = tree.nodes.new("ShaderNodeTexImage")
	tex.image = image
	tree.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
	if alpha:
		tree.links.new(tex.outputs["Alpha"], bsdf.inputs["Alpha"])
	bsdf.inputs["Metallic"].default_value = 0.0
	bsdf.inputs["Roughness"].default_value = 0.6
	return m

# The leaf atlas with the scan's separate alpha as its alpha.
diff, mask = colour_image(mats[leaf_index]), bpy.data.images.load(alpha_path)
w, h = diff.size
rgba = np.empty(w * h * 4, np.float32)
diff.pixels.foreach_get(rgba)
alpha = np.empty(w * h * 4, np.float32)
mask.pixels.foreach_get(alpha)
rgba[3::4] = alpha[0::4]
leaf_image = bpy.data.images.new("leaves", w, h, alpha=True)
leaf_image.pixels.foreach_set(rgba)
leaf_image.pack()
leaf_image.file_format = "PNG"
materials = [simple_material(m.name, leaf_image if i == leaf_index else colour_image(m), i == leaf_index) for i, m in enumerate(mats)]
materials[leaf_index].blend_method = "BLEND" if hasattr(materials[leaf_index], "blend_method") else None

# Each leaf island to a quad on its UV cell: positions are an affine fit of the island's vertices to their UVs.
bm = bmesh.new()
bm.from_mesh(src.data)
uv_layer = bm.loops.layers.uv.active
seen, leaves = set(), []
faces = [f for f in bm.faces if f.material_index == leaf_index]
leaf_faces = {f.index for f in faces}
for f in faces:
	if f.index in seen:
		continue
	stack, island = [f], []
	seen.add(f.index)
	while stack:
		g = stack.pop()
		island.append(g)
		for e in g.edges:
			for n in e.link_faces:
				if n.index in leaf_faces and n.index not in seen:
					seen.add(n.index)
					stack.append(n)
	pos, uv = [], []
	for g in island:
		for l in g.loops:
			pos.append(tuple(l.vert.co))
			uv.append(tuple(l[uv_layer].uv))
	pos, uv = np.array(pos), np.array(uv)
	a = np.c_[uv, np.ones(len(uv))]
	m = np.linalg.lstsq(a, pos, rcond=None)[0]
	lo, hi = uv.min(0), uv.max(0)
	corners = [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])]
	leaves.append([(np.array([u, v, 1.0]) @ m, (u, v)) for u, v in corners])
print("leaves", len(leaves))

def leaf_mesh(share, name):
	rnd = random.Random(7)
	grow = CROWN * math.sqrt(1.0 / share)
	verts, uvs, tris = [], [], []
	for corners in leaves:
		if rnd.random() >= share:
			continue
		centre = sum(c[0] for c in corners) / 4.0
		base = len(verts)
		for p, uv in corners:
			verts.append(tuple(centre + (p - centre) * grow))
			uvs.append(uv)
		tris += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
	mesh = bpy.data.meshes.new(name)
	mesh.from_pydata(verts, [], tris)
	layer = mesh.uv_layers.new(name="UVMap")
	for poly in mesh.polygons:
		for li in poly.loop_indices:
			layer.data[li].uv = uvs[mesh.loops[li].vertex_index]
	mesh.materials.append(materials[leaf_index])
	return mesh

def solid_mesh(material_index, triangles, name):
	copy = bmesh.new()
	copy.from_mesh(src_mesh)
	drop = [f for f in copy.faces if f.material_index != material_index]
	bmesh.ops.delete(copy, geom=drop, context="FACES")
	mesh = bpy.data.meshes.new(name)
	copy.to_mesh(mesh)
	copy.free()
	mesh.materials.clear()
	mesh.materials.append(materials[material_index])
	for p in mesh.polygons:
		p.material_index = 0
	obj = bpy.data.objects.new(name, mesh)
	bpy.context.scene.collection.objects.link(obj)
	mod = obj.modifiers.new("d", "DECIMATE")
	mod.ratio = min(1.0, triangles / max(1, len(mesh.polygons)))
	bpy.context.view_layer.objects.active = obj
	bpy.ops.object.modifier_apply(modifier="d")
	return obj

bpy.data.objects.remove(src)
built = {}
for name, (share, trunk_tris, branch_tris) in LEVELS.items():
	parts = []
	for i, m in enumerate(mats):
		if i != leaf_index:
			parts.append(solid_mesh(i, trunk_tris if "branches" not in m.name else branch_tris, name + "_" + m.name))
	leaf_obj = bpy.data.objects.new(name + "_leaves", leaf_mesh(share, name + "_leaves"))
	bpy.context.scene.collection.objects.link(leaf_obj)
	for o in bpy.context.selected_objects:
		o.select_set(False)
	for o in parts + [leaf_obj]:
		o.select_set(True)
	bpy.context.view_layer.objects.active = leaf_obj
	bpy.ops.object.join()
	joined = bpy.context.view_layer.objects.active
	joined.name = name
	built[name] = joined
	print(name, "triangles", sum(len(p.vertices) - 2 for p in joined.data.polygons))

for o in bpy.data.objects:
	o.select_set(o.name in built)
glb = os.path.join(ROOT, "assets", "models", "foliage", out + ".glb")
bpy.ops.export_scene.gltf(filepath=glb, export_format="GLB", use_selection=True, export_apply=True, export_image_format="AUTO",
	export_materials="EXPORT", export_yup=True)

# The impostor atlas: the Tree level, 8 views.
tree = built["Tree"]
box = [tree.matrix_world @ v.co for v in tree.data.vertices]
xs, ys, zs = [b.x for b in box], [b.y for b in box], [b.z for b in box]
reach = max(max(abs(v) for v in xs), max(abs(v) for v in ys))
size = max(2.0 * reach, max(zs) - min(zs)) * 1.06
base = min(zs) - 0.03 * size
centre = base + size / 2.0
print("height", max(zs) - min(zs), "impostorSize", round(size, 3), "impostorBase", round(base, 3))
for name, o in built.items():
	o.hide_render = name != "Tree"
scene = bpy.context.scene
scene.render.engine = "BLENDER_EEVEE"
scene.render.film_transparent = True
scene.render.resolution_x = scene.render.resolution_y = VIEW
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGBA"
scene.view_settings.view_transform = "Standard"
world = bpy.data.worlds.new("w")
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (1, 1, 1, 1)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.9
scene.world = world
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
cam.data.type = "ORTHO"
cam.data.ortho_scale = size
cam.data.clip_end = 100.0
scene.collection.objects.link(cam)
scene.camera = cam
atlas = np.zeros((VIEW, VIEW * 8, 4), np.float32)
tmp = os.path.join(CACHE, "view.png")
for i in range(8):
	a = math.radians(45.0 * i)
	cam.location = (30.0 * math.sin(a), -30.0 * math.cos(a), centre)
	cam.rotation_euler = (math.pi / 2.0, 0.0, a)
	scene.render.filepath = tmp
	bpy.ops.render.render(write_still=True)
	img = bpy.data.images.load(tmp, check_existing=False)
	px = np.empty(VIEW * VIEW * 4, np.float32)
	img.pixels.foreach_get(px)
	atlas[:, i * VIEW:(i + 1) * VIEW] = px.reshape(VIEW, VIEW, 4)
	bpy.data.images.remove(img)
def to_linear(v):
	return np.where(v <= 0.04045, v / 12.92, ((v + 0.055) / 1.055) ** 2.4)

def to_srgb(v):
	return np.where(v <= 0.0031308, v * 12.92, 1.055 * np.power(np.maximum(v, 1e-9), 1.0 / 2.4) - 0.055)

atlas[..., :3] = to_srgb(to_linear(atlas[..., :3]) * IMPOSTOR_GAIN)
final = bpy.data.images.new("atlas", VIEW * 8, VIEW, alpha=True)
final.pixels.foreach_set(atlas.ravel())
final.filepath_raw = os.path.join(ROOT, "assets", "scenery", out + "_impostor.png")
final.file_format = "PNG"
final.save()
print("wrote", glb, final.filepath_raw)
