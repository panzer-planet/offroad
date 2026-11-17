"""The proving ground's river: writes assets/maps/proving/water.json and prints its ford's deck for obstacles.json.
Replicates world.cpp provingHeight (gravel, veld noise, the hill) and loadWater's river levels.

    python3 -I tools/proving_river.py .
"""
import json, math, sys

root = sys.argv[1]
obst = json.load(open(root + '/assets/maps/proving/obstacles.json', encoding="utf-8"))
g = obst['gravel']

def smoothstep(a, b, x):
    t = min(max((x - a) / (b - a), 0.0), 1.0)
    return t * t * (3 - 2 * t)

def outside(x, z):
    dx = max(g[0] - x, x - g[2], 0.0); dz = max(g[1] - z, z - g[3], 0.0)
    return math.hypot(dx, dz)

def height(x, z):
    h = smoothstep(5, 60, outside(x, z)) * (1.5 * math.sin(x * 0.045) * math.cos(z * 0.06)
        + 0.8 * math.sin(x * 0.11 + 1.3) * math.sin(z * 0.09) + 1.0)
    for f in obst['terrain']:
        if f['type'] == 'hill':
            r = math.hypot(x - f['pos'][0], z - f['pos'][1]) / f['radius']
            if r < 1: h += 0.5 * f['height'] * (1 + math.cos(math.pi * r))
    return h  # ditch/troughs are on the gravel, far from the river

WIDTH, AMP, WAVE = 30.0, 25.0, 180.0
pts = []
z = 1500.0
while z >= -1500.0:
    pts.append((-300.0 + AMP * math.sin(z / WAVE), z))
    z -= 50.0 if abs(z + 283) > 60 else 10.0  # finer round the ford, so the line there is straight enough
json.dump({"lakes": [], "rivers": [[WIDTH, 0] + [round(c, 2) for p in pts for c in p]]},
          open(root + '/assets/maps/proving/water.json', 'w', encoding="utf-8"))

# Levels as loadWater has them: running lowest ground (every 8 m) - 0.5, per point.
low, levels = float('inf'), []
for i, (bx, bz) in enumerate(pts):
    if i:
        ax, az = pts[i - 1]
        steps = max(1, int(math.hypot(bx - ax, bz - az) / 8))
        for s in range(1, steps):
            low = min(low, height(ax + (bx - ax) * s / steps, az + (bz - az) * s / steps))
    low = min(low, height(bx, bz))
    levels.append(low - 0.5)

FORD_Z = -283.0
i = next(k for k in range(1, len(pts)) if pts[k][1] <= FORD_Z)
(ax, az), (bx, bz) = pts[i - 1], pts[i]
t = (az - FORD_Z) / (az - bz)
cx, level = ax + t * (bx - ax), levels[i - 1] + t * (levels[i] - levels[i - 1])
assert abs(bx - ax) < 0.05, 'the ford should be on a straight north-south stretch'
# A drift: ramps from the bank tops (OUT m from the centre) over the banks and into the channel, down to TOP, a short flat.
OUT, FLAT = 19.0, 4.0  # the carve leaves the veld flat to ~2.3 m outside the water, then a 1:1 bank
top = level - 0.4
east, west = height(cx + OUT, FORD_Z), height(cx - OUT, FORD_Z)
run = OUT - FLAT
down = -math.degrees(math.atan((east - top) / run))
up = math.degrees(math.atan((west - top) / run))
print(f'ford centre x {cx:.2f} z {FORD_Z}, level {level:.3f}, deck top {top:.2f}; ground east {east:.2f}, west {west:.2f}')
print(json.dumps({"type": "deck", "pos": [round(cx + OUT, 2), FORD_Z], "heading": 270, "width": 4.5,
                  "label": "FORD 400 mm", "base": round(east, 3),
                  "profile": [[round(down, 3), run], [0, 2 * FLAT], [round(up, 3), run]]}))
