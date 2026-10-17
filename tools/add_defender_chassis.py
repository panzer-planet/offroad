# Gives assets/models/defender110.glb a proper underside, after tools/prepare_defender_model.py has made it:
#   python tools/add_defender_chassis.py assets/models/defender110.glb assets/models/defender110.glb
#
# The source model's underside is a flat slab with stub axles, a blob of a diff, a thin prop shaft and a Y-shaped
# tow frame. This drops those (connected pieces of Trim_Black/Silver lying all but wholly in a few boxes) and adds, built
# here from boxes, tubes, spheres and helices in the game's frame (+Z forward, +Y up, +X left, origin at the body
# centre 1.25 m up):
#   - on the Body: a ladder frame (two boxed rails kicked up over each axle, crossmembers, outriggers, the rear
#     crossmember under the tow ball), coil turrets and hangers, bump stops, link brackets, the engine with its
#     sump, bell housing, gearbox and transfer box, the fuel tank behind the rear axle, a floor plate under the
#     footwells;
#   - nodes Axle_Front and Axle_Rear, meshes in the axle's frame (origin at the housing centre at hub height):
#     the tube, an offset diff (Rover front, Salisbury rear, both to the right as the LT230's outputs are),
#     swivel balls and hubs, brake discs, spring seats and the link brackets;
#   - unit-length link meshes along +Z from 0 to 1 with real cross-sections, nodes Coil, Damper, Link_Bar,
#     Radius_Arm and Prop_Shaft, which the game stretches between an anchor on an axle and one on the body each
#     frame (src/chassis.cpp: the anchor table there matches the brackets here).
# The glb is edited in its binary: nothing of the body is re-exported, so its normals, materials and names stay
# as the game relies on them. Three materials are added (Chassis, Casting, Spring). Refuses a glb that already
# has Axle_Front, so it can't be applied twice. Pure Python, no Blender.
import json
import math
import struct
import sys

# The sim's axle frames at rest (src/sim.cpp: rideY = tyre radius - the corner's tyre squash - body centre height;
# the model's hubs sit 2 cm higher, which nothing sees as the wheels are drawn from the sim too).
FRONT_Z, REAR_Z = 1.52, 1.52 - 2.794
FRONT_Y, REAR_Y = -0.868, -0.866
COIL_X = 0.46         # the coils; the sim's coilSpacing is 1 m, but the exhaust runs at x 0.51 over the rear axle
COIL_TOP = -0.60      # body y of the chassis spring seats (the coil's lower seat is 0.055 up the axle frame)
RAIL_X, RAIL_W, RAIL_D = 0.34, 0.10, 0.16
# Rail centre line (z, y): kicked up over the axles to clear the tube (top -0.70 at full bump) and the bump stop;
# the floor slab is at -0.70 between the arches, the rear floor at -0.65.
RAIL_LINE = [(-2.12, -0.74), (-1.72, -0.74), (-1.52, -0.60), (-1.03, -0.60), (-0.86, -0.80), (0.95, -0.80), (1.15, -0.60), (2.00, -0.60)]

# Old pieces to drop (game frame boxes a piece must lie in, see below; Trim_Black and Silver only): the rear axle with
# its diff, tubes, brackets and backing plates; the front tube and plates; the prop shaft; the tow frame (which
# needs some width, so the tow ball's little brackets at the same place stay).
DROP_BOXES = [((-0.78, 0.78), (-1.01, -0.64), (-1.44, -1.15), 0.0), ((-0.78, 0.78), (-1.01, -0.64), (1.35, 1.62), 0.0),
	((-0.1, 0.1), (-0.9, -0.5), (-1.2, 1.6), 0.0), ((-0.45, 0.45), (-0.87, -0.48), (-2.21, -1.48), 0.15)]
DROP_MATERIALS = {"Trim_Black", "Silver"}

NEW_MATERIALS = {  # name: base colour (linear), roughness, metallic
	"Chassis": ([0.040, 0.040, 0.042, 1.0], 0.80, 0.10),  # painted steel, a shade off the trim's black so the frame reads
	"Casting": ([0.180, 0.185, 0.190, 1.0], 0.70, 0.50),  # alloy castings: gearbox, transfer box, diffs
	"Spring": ([0.085, 0.085, 0.090, 1.0], 0.50, 0.50),   # the coils, dampers and prop shafts: dark steel
}


# ---- geometry: a Part collects triangles per material in one frame ----------------------------------------------
class Part:
	def __init__(self):
		self.prims = {}  # material name -> [positions, normals, indices]

	def _prim(self, material):
		return self.prims.setdefault(material, [[], [], []])

	def tri(self, material, a, b, c, flip=False):
		"""A flat triangle, counter-clockwise seen from outside (glTF's front face)."""
		pos, nrm, idx = self._prim(material)
		if flip:
			b, c = c, b
		n = normalize(cross(sub(b, a), sub(c, a)))
		base = len(pos)
		pos.extend([a, b, c])
		nrm.extend([n, n, n])
		idx.extend([base, base + 1, base + 2])

	def quad(self, material, a, b, c, d, flip=False):
		self.tri(material, a, b, c, flip)
		self.tri(material, a, c, d, flip)

	def box(self, material, lo, hi):
		x0, y0, z0 = lo
		x1, y1, z1 = hi
		p = lambda i: ((x1 if i & 1 else x0), (y1 if i & 2 else y0), (z1 if i & 4 else z0))
		for face in [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]:
			self.quad(material, *[p(i) for i in face])

	def ring_sweep(self, material, rings, normals, closed=True, cap_start=True, cap_end=True):
		"""Smooth-shaded skin over consecutive rings of points (each a list of (x, y, z)), with per-point normals;
		closed rings join last to first. Flat caps at the ends. Winding: the rings go counter-clockwise seen from
		the end the sweep goes towards."""
		pos, nrm, idx = self._prim(material)
		base = len(pos)
		n = len(rings[0])
		for ring, ns in zip(rings, normals):
			pos.extend(ring)
			nrm.extend(ns)
		m = n if closed else n - 1
		for r in range(len(rings) - 1):
			for k in range(m):
				a, b = base + r * n + k, base + r * n + (k + 1) % n
				c, d = base + (r + 1) * n + (k + 1) % n, base + (r + 1) * n + k
				idx.extend([a, b, c, a, c, d])
		if closed and cap_start:
			self.fan(material, rings[0], flip=True)
		if closed and cap_end:
			self.fan(material, rings[-1])

	def fan(self, material, ring, flip=False):
		centre = tuple(sum(p[i] for p in ring) / len(ring) for i in range(3))
		for k in range(len(ring)):
			self.tri(material, centre, ring[k], ring[(k + 1) % len(ring)], flip)

	def cylinder(self, material, a, b, ra, rb=None, segments=16, caps=True):
		"""From a to b, radius ra at a (rb at b: a frustum), smooth round the side."""
		rb = ra if rb is None else rb
		axis = normalize(sub(b, a))
		u, v = basis(axis)
		rings, normals = [], []
		slope = (ra - rb) / max(dist(a, b), 1e-6)
		for centre, r in ((a, ra), (b, rb)):
			ring, ns = [], []
			for k in range(segments):
				t = 2 * math.pi * k / segments
				radial = add(scale(u, math.cos(t)), scale(v, math.sin(t)))
				ring.append(add(centre, scale(radial, r)))
				ns.append(normalize(add(radial, scale(axis, slope))))
			rings.append(ring)
			normals.append(ns)
		self.ring_sweep(material, rings, normals, cap_start=caps, cap_end=caps)

	def sphere(self, material, centre, r, segments=12, rings=8):
		rs, ns = [], []
		for i in range(rings + 1):
			phi = math.pi * i / rings
			ring, n = [], []
			for k in range(segments):
				t = 2 * math.pi * k / segments
				d = (math.sin(phi) * math.cos(t), math.cos(phi), math.sin(phi) * math.sin(t))
				ring.append(add(centre, scale(d, r)))
				n.append(d)
			rs.append(ring)
			ns.append(n)
		self.ring_sweep(material, rs, ns, cap_start=False, cap_end=False)

	def tube(self, material, path, r, segments=8, caps=True):
		"""A round tube along a polyline, rings in parallel-transported frames."""
		rings, normals = [], []
		u = v = None
		for i, p in enumerate(path):
			t0 = sub(p, path[i - 1]) if i > 0 else (0.0, 0.0, 0.0)
			t1 = sub(path[i + 1], p) if i + 1 < len(path) else (0.0, 0.0, 0.0)
			tangent = normalize(add(normalize(t0) if i > 0 else (0.0, 0.0, 0.0), normalize(t1) if i + 1 < len(path) else (0.0, 0.0, 0.0)))
			if u is None:
				u, v = basis(tangent)
			else:
				u = normalize(sub(u, scale(tangent, dot(u, tangent))))
				v = cross(tangent, u)
			ring, ns = [], []
			for k in range(segments):
				a = 2 * math.pi * k / segments
				radial = add(scale(u, math.cos(a)), scale(v, math.sin(a)))
				ring.append(add(p, scale(radial, r)))
				ns.append(radial)
			rings.append(ring)
			normals.append(ns)
		self.ring_sweep(material, rings, normals, cap_start=caps, cap_end=caps)

	def rail(self, material, x, line, w, d):
		"""A boxed rail along the (z, y) centre line at x, w wide and d deep, mitred at the kinks, flat shaded."""
		stations = []
		for i, (z, y) in enumerate(line):
			# Segment normals in the (z, y) plane (pointing +y when the rail runs +z), averaged and stretched at a
			# kink so the section stays d deep across the mitre.
			ns = []
			for j in (i - 1, i):
				if 0 <= j < len(line) - 1:
					dz, dy = line[j + 1][0] - line[j][0], line[j + 1][1] - line[j][1]
					l = math.hypot(dz, dy)
					ns.append((-dy / l, dz / l))
			nz, ny = sum(n[0] for n in ns) / len(ns), sum(n[1] for n in ns) / len(ns)
			l = math.hypot(nz, ny)
			nz, ny = nz / l, ny / l
			k = 1.0 / max(nz * ns[0][0] + ny * ns[0][1], 0.5)  # 1 / cos(half the kink)
			corners = [(x + sx * w / 2, y + sy * ny * d / 2 * k, z + sy * nz * d / 2 * k) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
			stations.append(corners)
		for i in range(len(stations) - 1):
			for k in range(4):
				a, b = stations[i][k], stations[i][(k + 1) % 4]
				c, d_ = stations[i + 1][(k + 1) % 4], stations[i + 1][k]
				self.quad(material, a, b, c, d_)
		self.fan(material, stations[0], flip=True)
		self.fan(material, stations[-1], flip=False)

	def helix(self, material, r, wire, turns, length, per_turn=20, wire_segments=6):
		"""A coil along +z from 0 to length, radius r, wire radius wire."""
		path = []
		n = int(turns * per_turn)
		for i in range(n + 1):
			t = 2 * math.pi * turns * i / n
			path.append((r * math.cos(t), r * math.sin(t), length * i / n))
		self.tube(material, path, wire, wire_segments)

	def triangles(self):
		return sum(len(p[2]) // 3 for p in self.prims.values())


def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def scale(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def dist(a, b): return math.sqrt(dot(sub(a, b), sub(a, b)))


def normalize(a):
	l = math.sqrt(dot(a, a))
	return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 1.0)


def basis(axis):
	"""Two unit vectors across the axis, u x v = axis."""
	helper = (1.0, 0.0, 0.0) if abs(axis[0]) < 0.9 else (0.0, 1.0, 0.0)
	u = normalize(cross(helper, axis))
	return u, cross(axis, u)


# ---- the parts ----------------------------------------------------------------------------------------------------
def build_body_parts():
	"""Static parts in the body frame, added to the Body mesh."""
	p = Part()
	C, K, T = "Chassis", "Casting", "Trim_Black"
	inner, outer = RAIL_X - RAIL_W / 2, RAIL_X + RAIL_W / 2
	for s in (1.0, -1.0):
		p.rail(C, s * RAIL_X, RAIL_LINE, RAIL_W, RAIL_D)
	# Crossmembers: front (between the rail ends behind the bumper), gearbox (a tube under the rails), the A-frame
	# one ahead of the rear axle (high in the rails, the prop shaft passes under it) and at the back none: the source's
	# black rear panel (y -0.70..-0.58, its lower corners chamfered) is the crossmember, the rail ends tucked under it, and
	# the tow hitch hangs on a vertical drop plate below its middle (a box under the panel read as a second, low bar).
	p.box(C, (-inner, -0.68, 1.90), (inner, -0.52, 1.98))
	p.cylinder(C, (-inner, -0.85, 0.06), (inner, -0.85, 0.06), 0.035, segments=10)
	p.box(C, (-inner, -0.78, -0.86), (inner, -0.72, -0.76))
	p.box(T, (-0.12, -0.88, -2.19), (0.12, -0.68, -2.16))
	# Outriggers to the sills (A-post and B-post stations) and the rear body's corners.
	for s in (1.0, -1.0):
		p.box(C, (min(s * outer, s * 0.78), -0.80, 0.80), (max(s * outer, s * 0.78), -0.71, 0.88))
		p.box(C, (min(s * outer, s * 0.78), -0.80, -0.84), (max(s * outer, s * 0.78), -0.71, -0.76))
		p.box(C, (min(s * outer, s * 0.66), -0.78, -1.99), (max(s * outer, s * 0.66), -0.70, -1.91))
	# Footwell floor plates either side of the gearbox, closing the gap in the source's floor between the slab and
	# the engine bay (the cabin floor above is the interior's).
	for s in (1.0, -1.0):
		p.box(T, (min(s * 0.22, s * 0.80), -0.705, 0.45), (max(s * 0.22, s * 0.80), -0.695, 1.05))
	for axle_z in (FRONT_Z, REAR_Z):
		front = axle_z > 0
		for s in (1.0, -1.0):
			x = s * COIL_X
			# Spring turret (front, tall) or hanger cup (rear) on a plate off the rail's outer face; the coil's top
			# seat is the cup's floor at COIL_TOP.
			p.cylinder(C, (x, COIL_TOP, axle_z), (x, -0.46 if front else -0.52, axle_z), 0.08)
			p.box(C, (min(s * outer, s * (COIL_X - 0.02)), -0.66, axle_z - 0.06), (max(s * outer, s * (COIL_X - 0.02)), -0.52, axle_z + 0.06))
			# Bump stop under the rail, over the tube.
			p.box(T, (min(s * (inner + 0.01), s * (outer - 0.01)), -0.71, axle_z - 0.04), (max(s * (inner + 0.01), s * (outer - 0.01)), -0.68, axle_z + 0.04))
		# Link brackets under the rails: the radius arms' (front) and trailing links' (rear) chassis ends.
		z = 0.51 if front else -0.45
		for s in (1.0, -1.0):
			p.box(C, (min(s * 0.30, s * 0.44), -0.95, z - 0.05), (max(s * 0.30, s * 0.44), -0.88, z + 0.05))
	# Panhard rod's chassis bracket under the right rail ahead of the front axle.
	p.box(C, (-0.40, -0.76, 1.68), (-0.29, -0.68, 1.76))
	# Rear dampers' upper brackets on the rails' inner faces at the kick.
	for s in (1.0, -1.0):
		p.box(C, (min(s * 0.22, s * 0.29), -0.74, -1.06), (max(s * 0.22, s * 0.29), -0.66, -0.98))
	# Engine (block and sump, the sump to the left of the front prop shaft and behind the axle), bell housing,
	# gearbox, transfer box with its two output flanges on the right.
	p.box(C, (-0.19, -0.55, 1.30), (0.25, -0.10, 1.85))
	p.box(C, (0.0, -0.80, 1.10), (0.24, -0.55, 1.42))
	p.cylinder(K, (0.03, -0.52, 1.30), (0.03, -0.55, 1.00), 0.22, 0.17, segments=16)
	p.box(K, (-0.14, -0.72, 0.45), (0.20, -0.40, 1.00))
	p.box(K, (-0.28, -0.90, 0.25), (0.10, -0.50, 0.62))
	p.cylinder(K, (-0.22, -0.70, 0.62), (-0.22, -0.70, 0.66), 0.05, segments=12)
	p.cylinder(K, (-0.22, -0.70, 0.21), (-0.22, -0.70, 0.25), 0.05, segments=12)
	# Fuel tank between the rails behind the rear axle (the 110's), under the rear floor.
	p.box(T, (-0.28, -0.85, -2.05), (0.28, -0.67, -1.62))
	return p


def build_axle(front):
	"""An axle in its own frame: x along the tube, origin at the housing centre at hub height."""
	p = Part()
	C, K, S = "Chassis", "Casting", "Silver"
	p.cylinder(C, (-0.66, 0.0, 0.0), (0.66, 0.0, 0.0), 0.042, segments=14, caps=False)
	for s in (1.0, -1.0):
		x = s * COIL_X
		p.cylinder(C, (x, 0.02, 0.0), (x, 0.055, 0.0), 0.07, segments=14)  # spring seat
		p.box(C, (min(s * 0.33, s * 0.47), -0.10, -0.05), (max(s * 0.33, s * 0.47), 0.0, 0.05))  # link bracket
		if front:
			p.sphere(C, (s * 0.56, 0.0, 0.0), 0.08)  # swivel ball
			p.cylinder(C, (s * 0.56, 0.0, 0.0), (s * 0.70, 0.0, 0.0), 0.06, segments=12)
		else:
			p.cylinder(C, (s * 0.60, 0.0, 0.0), (s * 0.70, 0.0, 0.0), 0.06, segments=12)
		p.cylinder(S, (s * 0.62, 0.0, 0.0), (s * 0.64, 0.0, 0.0), 0.11, segments=20)  # brake disc
	dx = -0.17  # the diffs sit to the right, where the LT230 puts its outputs
	if front:
		# Rover diff: the banjo about z, its nose rearward to the pinion flange.
		p.cylinder(K, (dx, 0.0, 0.12), (dx, 0.0, -0.06), 0.14, segments=18)
		p.cylinder(K, (dx, 0.0, -0.06), (dx, 0.0, -0.24), 0.08, 0.055, segments=14)
		p.cylinder(S, (dx, 0.0, -0.24), (dx, 0.0, -0.27), 0.06, segments=14)
		p.cylinder(C, (-0.56, -0.09, -0.12), (0.56, -0.09, -0.12), 0.014, segments=8)  # track rod
		p.box(C, (0.36, -0.02, 0.04), (0.46, 0.08, 0.14))  # Panhard rod bracket, left
	else:
		# Salisbury: a bigger banjo with a stepped rear cover, nose forward.
		p.cylinder(K, (dx, 0.0, 0.06), (dx, 0.0, -0.12), 0.15, segments=18)
		p.cylinder(K, (dx, 0.0, -0.12), (dx, 0.0, -0.16), 0.13, segments=18)
		p.cylinder(K, (dx, 0.0, 0.06), (dx, 0.0, 0.24), 0.085, 0.055, segments=14)
		p.cylinder(S, (dx, 0.0, 0.24), (dx, 0.0, 0.27), 0.06, segments=14)
		p.box(C, (0.08, 0.04, -0.05), (0.22, 0.14, 0.05))  # A-frame ball joint bracket, left of the diff
		p.sphere(C, (0.15, 0.15, 0.0), 0.03, 8, 6)
		for s in (1.0, -1.0):
			p.box(C, (min(s * 0.24, s * 0.32), -0.06, 0.05), (max(s * 0.24, s * 0.32), 0.04, 0.14))  # damper bracket
	return p


def build_links():
	"""Unit meshes along +z from 0 to 1: name -> Part."""
	links = {}
	coil = Part()
	coil.helix("Spring", 0.052, 0.0075, 6, 1.0)
	links["Coil"] = coil
	damper = Part()
	damper.cylinder("Chassis", (0.0, 0.0, 0.0), (0.0, 0.0, 0.6), 0.026, segments=12)
	damper.cylinder("Spring", (0.0, 0.0, 0.6), (0.0, 0.0, 1.0), 0.011, segments=8)
	links["Damper"] = damper
	bar = Part()
	bar.cylinder("Chassis", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.018, segments=10)
	links["Link_Bar"] = bar
	arm = Part()
	arm.cylinder("Chassis", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.028, segments=10)
	links["Radius_Arm"] = arm
	prop = Part()
	prop.cylinder("Spring", (0.0, 0.0, 0.1), (0.0, 0.0, 0.9), 0.03, segments=12)
	prop.cylinder("Chassis", (0.0, 0.0, 0.0), (0.0, 0.0, 0.1), 0.045, segments=12)
	prop.cylinder("Chassis", (0.0, 0.0, 0.9), (0.0, 0.0, 1.0), 0.045, segments=12)
	links["Prop_Shaft"] = prop
	return links


# ---- glb surgery --------------------------------------------------------------------------------------------------
def main(src, dst):
	data = bytearray(open(src, "rb").read())
	assert data[:4] == b"glTF" and struct.unpack("<I", data[4:8])[0] == 2, "not a glb"
	json_len = struct.unpack("<I", data[12:16])[0]
	j = json.loads(data[20:20 + json_len])
	assert struct.unpack("<4s", data[24 + json_len:28 + json_len])[0] == b"BIN\0", "the BIN chunk isn't second"
	bin_start = 28 + json_len
	bin_len = struct.unpack("<I", data[20 + json_len:24 + json_len])[0]
	binary = bytearray(data[bin_start:bin_start + bin_len])
	if any(n.get("name") == "Axle_Front" for n in j["nodes"]):
		sys.exit(f"{src} already has the chassis (node Axle_Front)")
	materials = {m["name"]: i for i, m in enumerate(j["materials"])}
	body_mesh = next(n["mesh"] for n in j["nodes"] if n.get("name") == "Body")
	mesh = j["meshes"][body_mesh]

	def view(acc):
		bv = j["bufferViews"][acc["bufferView"]]
		return bv.get("byteOffset", 0) + acc.get("byteOffset", 0), bv.get("byteStride")

	# 1. Drop the old underside: connected pieces (triangles sharing a position, across the Body's primitives)
	# wholly inside a drop box, made of the dropped materials only.
	tris = []  # (primitive, first index) per triangle
	prim_idx = []
	verts_of = {}  # rounded position -> piece id (union-find over positions)
	parent = []

	def find(a):
		while parent[a] != a:
			parent[a] = parent[parent[a]]
			a = parent[a]
		return a

	def union(a, b):
		a, b = find(a), find(b)
		if a != b:
			parent[a] = b

	tri_root = []
	positions_cache = {}
	for pi, prim in enumerate(mesh["primitives"]):
		pa = j["accessors"][prim["attributes"]["POSITION"]]
		po, ps = view(pa)
		ps = ps or 12
		ia = j["accessors"][prim["indices"]]
		io, _ = view(ia)
		fmt = {5123: "H", 5125: "I", 5121: "B"}[ia["componentType"]]
		idx = list(struct.unpack_from(f"<{ia['count']}{fmt}", binary, io))
		prim_idx.append(idx)
		pos = [struct.unpack_from("<3f", binary, po + k * ps) for k in range(pa["count"])]
		positions_cache[pi] = pos
		for t in range(0, len(idx), 3):
			ids = []
			for k in idx[t:t + 3]:
				key = tuple(round(c, 5) for c in pos[k])
				if key not in verts_of:
					verts_of[key] = len(parent)
					parent.append(len(parent))
				ids.append(verts_of[key])
			union(ids[0], ids[1])
			union(ids[0], ids[2])
			tris.append((pi, t))
			tri_root.append(ids[0])
	pieces = {}
	for n, (pi, t) in enumerate(tris):
		root = find(tri_root[n])
		piece = pieces.setdefault(root, [[1e9, 1e9, 1e9], [-1e9, -1e9, -1e9], set(), [], 0])
		corners = [positions_cache[pi][k] for k in prim_idx[pi][t:t + 3]]
		for v in corners:
			for c in range(3):
				piece[0][c] = min(piece[0][c], v[c])
				piece[1][c] = max(piece[1][c], v[c])
		piece[2].add(j["materials"][mesh["primitives"][pi]["material"]]["name"])
		piece[3].append(n)
		centre = [sum(v[c] for v in corners) / 3.0 for c in range(3)]
		if any(all(box[c][0] <= centre[c] <= box[c][1] for c in range(3)) for box in DROP_BOXES):
			piece[4] += 1
	# A piece goes when nearly all of it (its triangles' centres) is in the boxes: the old axle pieces touch the
	# prop shaft, so they come as one piece spanning two boxes; the exhaust, mostly outside, stays whatever it touches.
	drop = set()
	for lo, hi, mats, members, inside in pieces.values():
		if not mats <= DROP_MATERIALS or inside < 0.9 * len(members):
			continue
		if any(all(box[c][0] <= lo[c] and hi[c] <= box[c][1] for c in range(3)) and hi[0] - lo[0] <= box[3] for box in DROP_BOXES):
			continue  # too narrow for that box: the tow ball's brackets
		drop.update(members)
	dropped_per_prim = {}
	for n in drop:
		pi, t = tris[n]
		dropped_per_prim.setdefault(pi, []).append(t)
	for pi, starts in dropped_per_prim.items():
		prim = mesh["primitives"][pi]
		ia = j["accessors"][prim["indices"]]
		io, _ = view(ia)
		fmt = {5123: "H", 5125: "I", 5121: "B"}[ia["componentType"]]
		gone = set(starts)
		kept = [k for t in range(0, len(prim_idx[pi]), 3) if t not in gone for k in prim_idx[pi][t:t + 3]]
		struct.pack_into(f"<{len(kept)}{fmt}", binary, io, *kept)
		ia["count"] = len(kept)
		ia.pop("min", None)
		ia.pop("max", None)
		print(f"{j['materials'][prim['material']]['name']}: {len(starts)} of {len(prim_idx[pi]) // 3} triangles dropped")
	print(f"dropped {len(drop)} triangles in {len(dropped_per_prim)} primitives")

	# 2. Materials.
	for name, (base, rough, metal) in NEW_MATERIALS.items():
		if name not in materials:
			materials[name] = len(j["materials"])
			j["materials"].append({"name": name, "doubleSided": True,
				"pbrMetallicRoughness": {"baseColorFactor": base, "metallicFactor": metal, "roughnessFactor": rough}})

	# 3. New geometry, appended to the BIN chunk.
	def append(blob, align=4):
		while len(binary) % align:
			binary.append(0)
		offset = len(binary)
		binary.extend(blob)
		return offset

	def add_primitives(part):
		prims = []
		for material, (pos, nrm, idx) in part.prims.items():
			n = len(pos)
			assert n > 0
			wide = n > 65535
			views = j["bufferViews"]
			accessors = j["accessors"]
			po = append(struct.pack(f"<{3 * n}f", *[c for v in pos for c in v]))
			views.append({"buffer": 0, "byteOffset": po, "byteLength": 12 * n, "target": 34962})
			accessors.append({"bufferView": len(views) - 1, "componentType": 5126, "count": n, "type": "VEC3",
				"min": [min(v[c] for v in pos) for c in range(3)], "max": [max(v[c] for v in pos) for c in range(3)]})
			pos_acc = len(accessors) - 1
			no = append(struct.pack(f"<{3 * n}f", *[c for v in nrm for c in v]))
			views.append({"buffer": 0, "byteOffset": no, "byteLength": 12 * n, "target": 34962})
			accessors.append({"bufferView": len(views) - 1, "componentType": 5126, "count": n, "type": "VEC3"})
			nrm_acc = len(accessors) - 1
			io = append(struct.pack(f"<{len(idx)}{'I' if wide else 'H'}", *idx))
			views.append({"buffer": 0, "byteOffset": io, "byteLength": (4 if wide else 2) * len(idx), "target": 34963})
			accessors.append({"bufferView": len(views) - 1, "componentType": 5125 if wide else 5123, "count": len(idx), "type": "SCALAR"})
			prims.append({"attributes": {"POSITION": pos_acc, "NORMAL": nrm_acc}, "indices": len(accessors) - 1,
				"material": materials[material], "mode": 4})
		return prims

	body = build_body_parts()
	mesh["primitives"].extend(add_primitives(body))
	print(f"Body: +{body.triangles()} triangles in {len(body.prims)} primitives")
	total = body.triangles()
	new_nodes = {"Axle_Front": build_axle(True), "Axle_Rear": build_axle(False)}
	new_nodes.update(build_links())
	for name, part in new_nodes.items():
		j["meshes"].append({"name": name, "primitives": add_primitives(part)})
		j["nodes"].append({"mesh": len(j["meshes"]) - 1, "name": name})
		j["scenes"][j.get("scene", 0)]["nodes"].append(len(j["nodes"]) - 1)
		print(f"{name}: {part.triangles()} triangles in {len(part.prims)} primitives")
		total += part.triangles()
	print(f"{total} triangles added in all")

	# 4. Write: JSON padded with spaces, BIN with zeros, both to multiples of 4.
	text = json.dumps(j, separators=(",", ":")).encode()
	text += b" " * ((4 - len(text) % 4) % 4)
	while len(binary) % 4:
		binary.append(0)
	out = struct.pack("<4sII", b"glTF", 2, 12 + 8 + len(text) + 8 + len(binary))
	out += struct.pack("<I4s", len(text), b"JSON") + text + struct.pack("<I4s", len(binary), b"BIN\0") + bytes(binary)
	open(dst, "wb").write(out)
	print(f"wrote {dst}: {len(out)} bytes (was {len(data)})")


if __name__ == "__main__":
	if len(sys.argv) != 3:
		sys.exit("usage: add_defender_chassis.py in.glb out.glb")
	main(sys.argv[1], sys.argv[2])
