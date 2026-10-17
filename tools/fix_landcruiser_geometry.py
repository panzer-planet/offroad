# Puts the real Land Cruiser 79 single cab's tyres and wheelbase on assets/models/landcruiser70.glb, by binary
# surgery on the glb (accessor data rewritten in place: names, materials, normals' layout and everything else
# untouched). Run once on the glb that prepare_landcruiser_model.py wrote (it refuses a glb it has already fixed):
#   python tools/fix_landcruiser_geometry.py assets/models/landcruiser70.glb assets/models/landcruiser70.glb
#
# Toyota SA's spec sheet for the 4.5 V8 single cab (issued 2025-03-14): 265/70R16 on 16" alloys, wheelbase 3180,
# front / rear tread 1555 / 1460, height 1955. The Sketchfab model, scaled to the truck's length, has a 3.027 m
# wheelbase, a 1.482 m track and was given 0.445 m tyres (prepare_landcruiser_model.py). Laid over the spec sheet's
# line drawing at its front axle, the bonnet, front arch, door and cab match; behind the cab the model is short:
# its rear axle sits ~0.15 m ahead of the real one. So:
# - Wheels: each Wheel_* mesh (centred on its hub, axle along X) remapped radially: the rim to a 16" flange
#   (RIM_RADIUS), the sidewall and tread out to the 265/70R16's radius (TYRE_RADIUS), the width to TYRE_WIDTH.
#   A plain uniform scale would leave a 15" rim in a balloon tyre. The sim has one track for both axles (the
#   mean, TRACK); each wheel mesh is moved along its axle by half the difference so the drawn front wheels
#   stand at 1555 under the front flares and the rears at 1460 under the tray's sides, as on the truck.
# - Body: the tray between just behind the cab (STRETCH_FROM) and just ahead of the rear arch (STRETCH_TO)
#   stretched along Z, everything behind it (rear arch, leaf springs, tail, hitch) moved back WHEELBASE_ADD
#   unchanged, so the rear wheel stays where it was in its arch. The front axle, the origin and all of the
#   body ahead of the tray stay put.
# - The Wheel_* nodes' translations set to the new hubs (the game ignores them: it draws each wheel mesh in the
#   sim's wheel transform from vehicle.json; they're for Blender and other viewers).
# vehicles/landcruiser70/vehicle.json carries the matching numbers (wheelbase, track, tyre radius and width,
# bodyCentreHeight, the chassis boxes).
import json
import math
import struct
import sys

OLD_TYRE_RADIUS = 0.445                       # what prepare_landcruiser_model.py scaled the wheels to
TYRE_RADIUS, TYRE_WIDTH = 0.389, 0.265        # 265/70R16: (16 x 25.4 / 2 + 0.7 x 265) mm, the section width
RIM_RADIUS = 0.215                            # 16" alloy: 203 mm bead seat + the flange
FRONT_AXLE_Z, OLD_WHEELBASE, WHEELBASE = 1.60, 3.027, 3.18
STRETCH_FROM, STRETCH_TO = -0.50, -1.02       # game frame z (+Z forward): behind the cab, ahead of the rear arch
TRACK_FRONT, TRACK_REAR = 1.555, 1.460         # the spec sheet's treads
TRACK = round((TRACK_FRONT + TRACK_REAR) / 2, 3)  # vehicle.json dimensions.track: the sim has one for both axles
BODY_HEIGHT = 1.18                            # vehicle.json bodyCentreHeight: the roof at the spec's 1955 mm
WHEELBASE_ADD = WHEELBASE - OLD_WHEELBASE

src, dst = sys.argv[1], sys.argv[2]
d = bytearray(open(src, "rb").read())
n = struct.unpack("<I", d[12:16])[0]
j = json.loads(d[20:20 + n])
binStart = 20 + n + 8


def nodeMesh(name):
	node = next(nd for nd in j["nodes"] if nd.get("name") == name)
	return node, j["meshes"][node["mesh"]]


def vec3(accIndex):
	"""(offset, stride) of a float VEC3 accessor's data."""
	a = j["accessors"][accIndex]
	assert a["componentType"] == 5126 and a["type"] == "VEC3"
	bv = j["bufferViews"][a["bufferView"]]
	return binStart + bv.get("byteOffset", 0) + a.get("byteOffset", 0), bv.get("byteStride") or 12


def remap(mesh, fn, done):
	"""fn(p, nrm) -> (p, nrm) on every vertex of the mesh's primitives; each accessor once."""
	for prim in mesh["primitives"]:
		pa, na = prim["attributes"]["POSITION"], prim["attributes"].get("NORMAL")
		if pa in done:
			continue
		done.add(pa)
		po, ps = vec3(pa)
		no, ns = vec3(na) if na is not None else (None, None)
		lo, hi = [1e9] * 3, [-1e9] * 3
		for k in range(j["accessors"][pa]["count"]):
			p = struct.unpack_from("<3f", d, po + k * ps)
			nrm = struct.unpack_from("<3f", d, no + k * ns) if no is not None else (0.0, 1.0, 0.0)
			p, nrm = fn(p, nrm)
			struct.pack_into("<3f", d, po + k * ps, *p)
			if no is not None:
				struct.pack_into("<3f", d, no + k * ns, *nrm)
			lo = [min(a, b) for a, b in zip(lo, p)]
			hi = [max(a, b) for a, b in zip(hi, p)]
		j["accessors"][pa]["min"], j["accessors"][pa]["max"] = lo, hi


def unit(v):
	m = math.sqrt(sum(c * c for c in v)) or 1.0
	return tuple(c / m for c in v)


# Wheels. r' = r x RIM_RADIUS / rim inside the rim; beyond it linear from the rim's flange to the tread.
_, fl = nodeMesh("Wheel_FL")
lo = j["accessors"][fl["primitives"][0]["attributes"]["POSITION"]]
oldRadius = max(abs(lo["min"][1]), abs(lo["max"][1]))
if abs(oldRadius - OLD_TYRE_RADIUS) > 0.002:
	sys.exit(f"{src}: Wheel_FL's tyre radius is {oldRadius:.3f}, not {OLD_TYRE_RADIUS}: already fixed?")
OLD_RIM = 0.23   # the model's rim flange (the tyre's bead from 0.222)
oldWidth = 2.0 * max(abs(lo["min"][0]), abs(lo["max"][0]))
widthScale = TYRE_WIDTH / oldWidth
inner, outer = RIM_RADIUS / OLD_RIM, (TYRE_RADIUS - RIM_RADIUS) / (OLD_TYRE_RADIUS - OLD_RIM)


def wheel(p, nrm, out):
	x, y, z = p
	r = math.hypot(y, z)
	if r <= OLD_RIM:
		r2, dr = r * inner, inner
	else:
		r2, dr = RIM_RADIUS + (r - OLD_RIM) * outer, outer
	k = r2 / r if r > 1e-9 else inner
	# normals: the inverse transpose of the map's Jacobian, diag(dr, r'/r, widthScale) in (radial, tangent, axle)
	if r > 1e-9:
		er = (0.0, y / r, z / r)
		et = (0.0, -z / r, y / r)
		nr, nt = nrm[1] * er[1] + nrm[2] * er[2], nrm[1] * et[1] + nrm[2] * et[2]
		nr, nt, nx = nr / dr, nt / k, nrm[0] / widthScale
		nrm = unit((nx, nr * er[1] + nt * et[1], nr * er[2] + nt * et[2]))
	return (x * widthScale + out, y * k, z * k), nrm


done = set()
for c in ("FL", "FR", "RL", "RR"):
	node, mesh = nodeMesh("Wheel_" + c)
	front = c[0] == "F"
	out = 0.5 * ((TRACK_FRONT if front else TRACK_REAR) - TRACK) * (1.0 if c[1] == "L" else -1.0)  # +X is left
	remap(mesh, lambda p, nrm: wheel(p, nrm, out), done)
	node["translation"] = [(0.5 if c[1] == "L" else -0.5) * TRACK, TYRE_RADIUS - BODY_HEIGHT,
		FRONT_AXLE_Z if front else FRONT_AXLE_Z - WHEELBASE]

# Body: z' piecewise linear, stretched between STRETCH_FROM and STRETCH_TO, shifted back behind it.
scale = (STRETCH_FROM - STRETCH_TO + WHEELBASE_ADD) / (STRETCH_FROM - STRETCH_TO)


def body(p, nrm):
	x, y, z = p
	if z >= STRETCH_FROM:
		return p, nrm
	if z <= STRETCH_TO:
		return (x, y, z - WHEELBASE_ADD), nrm
	return (x, y, STRETCH_FROM + (z - STRETCH_FROM) * scale), unit((nrm[0], nrm[1], nrm[2] / scale))


_, bodyMesh = nodeMesh("Body")
remap(bodyMesh, body, done)

# The JSON again, padded with spaces to a multiple of 4.
text = json.dumps(j, separators=(",", ":")).encode()
text += b" " * ((4 - len(text) % 4) % 4)
binChunk = d[20 + n:]
out = struct.pack("<4sII", b"glTF", 2, 12 + 8 + len(text) + len(binChunk)) + struct.pack("<I4s", len(text), b"JSON") + text + binChunk
open(dst, "wb").write(out)
lo = j["accessors"][bodyMesh["primitives"][0]["attributes"]["POSITION"]]
zs = [z for prim in bodyMesh["primitives"] for z in (j["accessors"][prim["attributes"]["POSITION"]]["min"][2],
	j["accessors"][prim["attributes"]["POSITION"]]["max"][2])]
print(f"{dst}: tyres {OLD_TYRE_RADIUS} -> {TYRE_RADIUS} m (rim {RIM_RADIUS}, width x{widthScale:.3f}), wheelbase "
	f"{OLD_WHEELBASE} -> {WHEELBASE} m (tray x{scale:.3f} over z {STRETCH_TO}..{STRETCH_FROM}), body z {min(zs):.3f}..{max(zs):.3f}")
