# Rebuilds the window glass in assets/models/defender110.glb, in place:
#   blender --background --factory-startup --python tools/fix_defender_glass.py
#
# prepare_defender_model.py's decimation tore the thin glass (two sheets ~1 cm apart, as the source modelled it) into
# shards with holes between, so the cab showed through untinted in a mottle (fs_glass). A Defender's windows are flat, so
# each becomes one flat pane again: the Glass faces grouped by facing (within 25 degrees, either side), each group split
# into panes by touching (pieces within 6 cm); a pane takes its own facing and its outline (the convex hull of its outer
# sheet's vertices in its plane), laid at that sheet and fanned into triangles. Panes thinner than 2 cm (the sheets'
# edges seen side on) go. Run once, after
# fix_defender_spare.py, on a model whose glass is still the torn sheets (a second run only rebuilds its own panes).
import bpy
import bmesh
import math
import mathutils
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
PATH = os.path.join(ROOT, "assets", "models", "defender110.glb")
FACING, TOUCH, THIN = math.cos(math.radians(25.0)), 0.06, 0.02

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=PATH)
body = bpy.data.objects["Body"]
glass = [i for i, m in enumerate(body.data.materials) if m.name == "Glass"][0]
bm = bmesh.new()
bm.from_mesh(body.data)
bm.faces.ensure_lookup_table()
faces = [f for f in bm.faces if f.material_index == glass and f.calc_area() > 1e-9]
centre = sum((v.co for v in bm.verts), mathutils.Vector()) / len(bm.verts)  # the body's middle, to tell outward

# By facing: each face joins the first group whose summed normal is within FACING of its own, either way round.
groups = []  # [summed normal, faces]
for f in sorted(faces, key=lambda f: -f.calc_area()):
	n = f.normal
	for g in groups:
		if abs(g[0].normalized().dot(n)) > FACING:
			g[0] += n * f.calc_area() * (1.0 if g[0].dot(n) >= 0.0 else -1.0)
			g[1].append(f)
			break
	else:
		groups.append([n * f.calc_area(), [f]])

panes = []  # (outward normal, faces)
for total, members in groups:
	# By touching: union-find over the faces whose vertices lie within TOUCH of each other (a coarse grid finds them).
	parent = list(range(len(members)))
	def root(i):
		while parent[i] != i:
			parent[i] = parent[parent[i]]
			i = parent[i]
		return i
	cell = {}
	for i, f in enumerate(members):
		for v in f.verts:
			key = tuple(int(math.floor(c / TOUCH)) for c in v.co)
			for dx in (-1, 0, 1):
				for dy in (-1, 0, 1):
					for dz in (-1, 0, 1):
						for j in cell.get((key[0] + dx, key[1] + dy, key[2] + dz), ()):
							parent[root(i)] = root(j)
			cell.setdefault(key, []).append(i)
	clusters = {}
	for i in range(len(members)):
		clusters.setdefault(root(i), []).append(members[i])
	for cluster in clusters.values():
		# Its own facing, not the group's: the group pairs the left and right sides, whose tumblehome (~6 degrees in at
		# the top) cancels in the sum, and a pane laid upright stands its top ~4 cm out of the door.
		n = sum((f.normal * f.calc_area() * (1.0 if f.normal.dot(total) >= 0.0 else -1.0) for f in cluster),
			mathutils.Vector()).normalized()
		mid = sum((f.calc_center_median() for f in cluster), mathutils.Vector()) / len(cluster)
		panes.append((n if n.dot(mid - centre) >= 0.0 else -n, cluster))

def hull(points):  # Andrew's monotone chain, counter-clockwise
	points = sorted(set(points))
	if len(points) < 3:
		return points
	def cross(o, a, b):
		return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
	lower, upper = [], []
	for p in points:
		while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
			lower.pop()
		lower.append(p)
	for p in reversed(points):
		while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
			upper.pop()
		upper.append(p)
	return lower[:-1] + upper[:-1]

uv = bm.loops.layers.uv.active
made = 0
for n, cluster in panes:
	u = n.orthogonal().normalized()
	w = n.cross(u)
	verts = {v for f in cluster for v in f.verts}
	out = max(v.co.dot(n) for v in verts)  # the outer sheet
	# Its outline from its sheets alone: the edge strips round them (pulled in by touching) would square off a sloped
	# corner, or, as a cluster of edges, stand a pane out of the body on their slant.
	verts = {v for v in verts if v.co.dot(n) > out - 0.015}
	outline = hull([(round(v.co.dot(u), 5), round(v.co.dot(w), 5)) for v in verts])
	if len(outline) < 3:
		continue
	us, ws = [p[0] for p in outline], [p[1] for p in outline]
	if min(max(us) - min(us), max(ws) - min(ws)) < THIN:
		continue
	ring = [bm.verts.new(n * out + u * a + w * b) for a, b in outline]
	middle = bm.verts.new(n * out + u * (sum(us) / len(us)) + w * (sum(ws) / len(ws)))
	for k in range(len(ring)):
		f = bm.faces.new((middle, ring[k], ring[(k + 1) % len(ring)]))
		f.material_index = glass
		f.smooth = False
		if uv:
			for loop in f.loops:
				loop[uv].uv = (0.5, 0.5)
		made += 1
bmesh.ops.delete(bm, geom=faces, context='FACES')
bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context='VERTS')
bm.normal_update()
bm.to_mesh(body.data)
bm.free()
print("glass: %d faces in %d groups by facing -> %d panes, %d triangles" % (len(faces), len(groups), len(panes), made))

for o in bpy.context.scene.objects:
	o.select_set(True)
bpy.ops.export_scene.gltf(filepath=PATH, export_format='GLB', use_selection=False, export_yup=True,
	export_apply=True, export_image_format='AUTO', export_materials='EXPORT')
print("wrote", PATH, round(os.path.getsize(PATH) / 1e6, 1), "MB")
