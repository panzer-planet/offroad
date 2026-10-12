# Offroad 4x4 Simulator — Plan

Goal: a desktop 4x4 sim where the truck behaves like a real truck on rocks, mud and
hills — articulation, traction, low-range crawling — rendered with bgfx.

## Core decisions

| Concern | Choice | Why |
|---|---|---|
| Rendering | **bgfx** via `bgfx.cmake` (FetchContent) | Requested. Metal on macOS, D3D/Vulkan elsewhere. Ships `shaderc` + a CMake helper to compile shaders at build time. |
| Window / input | **GLFW** | Tiny, what bgfx examples use, gamepad API built in. |
| Rigid bodies + collision | **Jolt Physics** | Writing a stable constraint solver is a multi-month detour that adds zero offroad accuracy. Jolt has heightfields, cylinder casts, constraints, and is deterministic. |
| Vehicle model | **Our own code** on top of Jolt | This is where "accurate" lives: tires, suspension geometry, drivetrain. Jolt's built-in `VehicleConstraint` is the bootstrap, not the destination. |
| Debug UI / telemetry | **Dear ImGui** + **ImPlot** (from M2; M0–M1 use bgfx debug text) | Physics without live plots of slip, load and torque is tuning by vibes. |
| Build | CMake ≥ 3.24, C++20 | Already installed. |

Everything else (audio, glTF models, menus, networking) waits until the truck drives right.
*M6 built:* textured Defender 110 (glTF via cgltf, prepared in Blender by
tools/prepare_defender_model.py), sun shadow map, glossy metal/roughness materials, sky dome,
surface-coloured terrain, dust per surface, synthesised engine/tyre/wind sound (miniaudio).

## Physics model (the part that matters)

**Timestep.** Fixed 1000 Hz physics, rendering interpolated between the last two states.
Stiff tires and light wheels go unstable at 60 Hz; 1 kHz is standard for vehicle sims and
cheap for one truck. Accumulator loop, at most 50 ms of simulation per frame on hitches.
No render interpolation: at 1 kHz the truck moves ~1 mm between steps.

**Chassis.** One Jolt rigid body. Mass, CoG height and inertia tensor from the reference
truck below.

### Reference truck: Land Rover Defender 110 Puma (2007–2016, 2.2/2.4 TDCi)

Tunables live in `VehicleParams` (`src/sim.h`), overridden by `params/defender.json`
(hot-reloaded, editable in the Params panel); geometry stays in `namespace defender` in `src/sim.cpp`. ✔ = backed by more than one source,
**verify** = best available figure, needs a workshop manual or brochure before we trust it.

| Item | Value | Status |
|---|---|---|
| Engine | Ford Duratorq 2.2 TDCi, 90 kW (122 hp), 360 Nm @ ~2000 rpm | ✔ |
| Gearbox | Getrag MT82 6-speed: 5.443 / 2.839 / 1.721 / 1.223 / 1.000 / 0.742, R 4.935 | ✔ (spec/enthusiast sites, no official doc) |
| Transfer box | LT230, permanent 4WD, lockable centre diff; high 1.211, low 3.269 | ✔ (as above) |
| Axles | Solid front & rear, 3.54:1, open diffs | ✔ |
| Front location | Radius arms + panhard rod, coils | ✔ |
| Rear location | Trailing links + A-frame, coils | ✔ |
| Wheelbase / track | 2794 mm / 1486 mm | **verify** track |
| Tyres | 235/85R16 (~0.80 m dia) | ✔ |
| Kerb mass | ~2040 kg (110 2.4) | ✔ (spec databases) |
| Spring/damper rates, CoG height | unknown → back-solve from ride frequency (~1.2–1.4 Hz) and tilt-test data | **verify** |

No 2H mode: the Defender is full-time 4WD, so the centre diff is part of the model from day one.

**Suspension.**
1. *M1:* independent spring-damper per corner (Jolt's vehicle constraint).
2. *M3:* **solid axles** as their own rigid bodies, located like the Defender's:
   radius arms + panhard rod at the front, trailing links + A-frame at the rear. Solid axles are why real crawlers articulate the way they do; faking it
   with independent corners is the single biggest accuracy lie available here.
   Bump stops and limit straps as hard limits; progressive coil rate optional.
   *Built as:* each axle a rigid body on a Jolt SixDOF joint (heave + roll free), coils, bump
   stops and straps as forces. The links themselves (caster change, roll steer, anti-squat) are
   still to come; SixDOF stayed stiff at 1 kHz, so the generalized-coordinate fallback wasn't needed.

**Tire contact.** Cylinder cast per wheel against terrain (not a single ray — a ray drops
the wheel into gaps between rocks). Contact gives point, normal, penetration, surface type.

**Tire forces.**
- Combined-slip **Pacejka Magic Formula** (longitudinal + lateral, friction ellipse) for
  speed above ~2 m/s.
- **Low-speed:** Pacejka is singular near zero velocity, and crawling *is* zero velocity.
  Use tire relaxation length (first-order slip lag) + a brush/stiction model below the
  threshold, blended. Without this the truck jitters or creeps on a slope with the brakes on.
- Load sensitivity on μ (μ drops as load rises).
- *Built as (M3):* carcass deflection states with relaxation length feeding a combined-slip
  Magic Formula (no E term yet), plus damping below 2 m/s. At standstill the deflection is a
  spring, which is what holds the truck: 1 mm creep in 10 s on a 30.6° slope.
- Tire pressure → contact patch length and vertical stiffness (aired-down tires grip more
  on rock — players will expect this).

**Surfaces.** Per-cell material id in the terrain → μ peak/slide, rolling resistance,
and a sinkage/drag term for mud and sand (simple Bekker-style resistance, not full
terramechanics). Deformable ruts: deferred, see bottom.
*Built as (M5):* dirt, rock, gravel, mud, sand per heightfield sample (`kSurfaces` in sim.h). Rock on
slopes over 28°, plus a mud bog, sand dunes and a gravel patch off the course. Sinkage z = p / k from
the patch pressure, compaction b k z² / 2 pushing back on the truck at the patch (so grip has to cover
it, not just engine torque). Tyre pressure ([ ]) scales carcass stiffness, so airing down lengthens
the patch: less sinkage, a little more grip on rock, more hysteresis rolling resistance. On a 15°
slope: rock 13 m, mud 0.1 m, sand 2.8 m at 2.4 bar vs 7.3 m at 1.2 bar.

**Drivetrain** (shaft inertias integrated explicitly at 1 kHz).
*Built as (M4):* engine and wheel speeds are the only states; clutch, locked centre diff and brakes
are velocity constraints with bounded impulses (projected Gauss-Seidel), so locks are rigid and
slip is capped by torque capacity. Open diffs fall out of the clutch row spreading equally to all
wheels. Auto clutch, auto box or manual (M, Q/E). Rolling resistance 0.03 x load on the wheels.
Not yet: axle lockers, stall, LT230 needing a stop to change range.
engine torque curve → clutch → MT82 gearbox → LT230 transfer box (High / Low, centre diff
open or locked) → front/rear axle diffs (open; aftermarket lockers as an option) → wheels.
Open diffs must actually split torque to the wheel with least resistance — lifting a wheel
should kill forward progress until you lock. That's the core gameplay loop of crawling.

**Brakes / steering.** Brake torque per wheel with static friction hold. Steering with
Ackermann geometry and a steering rack rate limit.

## Rendering (bgfx)

Keep it boring:
- Terrain: 16-bit heightmap PNG → one grid mesh (chunked later if large) + same data into
  Jolt `HeightFieldShape`, so render and collision never disagree.
- Truck: boxes and cylinders first; glTF (cgltf) when the physics is done.
- One directional light + cascaded shadow map (single cascade first). Fog for depth.
- Chase camera with spring-damper follow, plus an orbit/free cam for debugging.
- Debug draw: contact points, force vectors, suspension travel — toggled in ImGui.

## Layout

```
CMakeLists.txt        # FetchContent: bgfx.cmake, glfw; Jolt from M1, imgui/implot from M2
src/main.cpp          # window, loop, fixed-step accumulator
src/render.cpp/.h     # bgfx init, meshes, draw
src/sim.cpp/.h        # Jolt world, terrain, Defender; split into vehicle/terrain when M3 grows it
src/ui.cpp/.h         # ImGui telemetry plots + params panel (F1)
params/defender.json  # tunables, hot-reloaded
shaders/              # .sc files, compiled by bgfx_compile_shaders
tests/vehicle_test.cpp  # headless, no bgfx
```


## Milestones

| # | Deliverable | Done when |
|---|---|---|
| M0 ✅ | Window + bgfx + shader pipeline | Spinning cube on Metal, shaders built by CMake. |
| M1 ✅ | Heightfield terrain, chassis on Jolt `VehicleConstraint`, gamepad/keyboard drive | Can drive around a hill; render and collision match. |
| M2 ✅ | ImGui telemetry panel, JSON params (slip ratio/angle, wheel load, torque per wheel) | Plots update live; frame hitches don't change physics results. |
| M3 ✅ | Own tire model (Pacejka + low-speed) and solid axles | Truck holds still on a 30° slope with brakes; articulates over a rock. |
| M4 ✅ | Full drivetrain: MT82, LT230 with low range + centre diff lock, axle diffs | Lifted wheel spins with centre diff open, truck climbs once locked. |
| M5 ✅ | Surface materials (rock/gravel/mud/sand), tire pressure | Same hill: easy on rock, hard in mud, airing down helps in sand. |
| M6 ✅ | Visuals pass: real truck mesh, shadows, dust particles, sound | Looks like a game, not a debug view. |
| M7 | Vast real-world maps: DEM terrain, streaming, variable LOD (see below) | Drive 8 km across Sani Pass at 60 fps with no holes, pops or hitches. |

## Validating "accurate"

Accuracy claims need checks. `tests/vehicle_test.cpp` runs headless (no bgfx) and asserts:
- **Static load:** settled corner loads match spec weight distribution within 2%.
- **Ride frequency:** drop test, measured bounce frequency ≈ √(k/m)/2π for the corner.
- **Grade limit:** on uniform μ, truck slides at slope angle ≈ atan(μ), not before.
- **RTI ramp:** Ramp Travel Index within ~10% of a measured Defender 110 figure (find one).
- **Diff behaviour:** one wheel on μ=0, centre diff open → vehicle speed ≈ 0; locked → moves.
  ✅ on a 10° climb: open rolls back 2 m with the icy wheel at the limiter, locked climbs at ~9 km/h.
  (On dead flat it creeps: the icy wheel's rolling resistance is exactly the torque the others get.)
- **Determinism:** same inputs twice → bit-identical state (needed for replays/regressions).
- **Against published figures** ✅ (in vehicle_test): 0–100 km/h 16.0 s vs Land Rover's 15.8 s;
  80–0 braking on dirt 0.74 g with ABS, 0.56 g with it off and the wheels locking; full-lock
  circle matches the 12.8 m turning circle geometry; body bounce 1.26 Hz for 1.3 Hz at 0.35 damping. Top speed
  can't be driven on the map; drag (CdA 1.8) + rolling resistance balance 90 kW at ~140 km/h.

Plus a sanity rig in-game: record input traces, replay them, diff telemetry after changes.

## M7: vast real-world maps (plan)

Requested: "pretty vast maps", real elevation data, streaming is a must, a proper variable LOD system.

### Where things stand (what M7 replaces)
- `sim.cpp createTerrain`: one 512 x 512 heightfield at 1 m from `generateHeight()`, one Jolt
  `HeightFieldShape`, a per-sample `Surface` byte array. `simTerrainHeight` / `simSurfaceAt` read it.
- `main.cpp meshTerrain`: the whole grid as one mesh (`TerrainVertex`: position, normal, 6 texture
  weights), drawn by `meshDrawTerrain` / `vs_terrain` + `fs_terrain`.
- `scenery.cpp`: items placed over the whole 512 m on a grid, drawn one call each, Tree/TreeFar LOD
  at 70 m; trees and boulders get static Jolt colliders in `sim.cpp` (~line 840).
- Projection far plane 1000 m (`render.cpp` ~336), one shadow map following the truck, no fog.
- `course.cpp` and `tests/vehicle_test.cpp` assume the procedural test ground (hills at fixed spots).

### Decisions
- **Heights come from a function, not a baked grid.** A map is a small elevation crop shipped in git
  (Copernicus GLO-30, ~30 m spacing, ~1 MB for 16 km) plus deterministic detail noise for the 1 m
  bumps tyres feel. Every consumer (physics tiles, render nodes, scenery) samples
  `worldHeight(x, z)` / `worldSurface(x, z)` on worker threads. Why: disk is nearly full and a 16 km
  map baked at 1 m is ~0.5-0.8 GB; a function gives 1 m detail everywhere for free. "Streaming" means
  tiles and nodes are built on demand off the main thread and evicted when far; switching a source to
  disk tiles later only changes the sampler.
- **The procedural test ground stays** as the `testground` map (same `generateHeight` /
  `generateSurface`), so `vehicle_test` and the course keep working unchanged. Real maps are
  `assets/maps/<name>/`.
- **First real map: Sani Pass**, 16 km x 16 km (power of two for the quadtree), centred near the
  pass (about 29.59 S, 29.29 E). One argument to the import tool picks another place.
- **Coordinates:** local metres around the map centre, right-handed with +Y up: +Z north, +X west
  (check against a known landmark), heights in metres above the crop's minimum. Single-precision floats are fine to +/-8 km (~1 mm);
  a floating origin is only needed for bigger maps (stage 7). Texture UVs (`xz / 2`) lose ~1/4 texel
  at 8 km; acceptable, camera-relative UVs if it shimmers.
- **The height function takes the sample spacing.** `worldHeight(x, z, spacing)` drops noise octaves
  shorter than 2 x spacing, so a 32 m LOD node doesn't alias the 1 m bumps and the geomorph fades
  them in. Physics always samples at 1 m. Surface / texture weights come from the DEM slope only
  (no noise), so every LOD level agrees with the next and the ground under the tyre is what's drawn.
- **Testground goes through the same tiles and quadtree** (512 m root, 8 x 8 tiles): one code path, and
  `vehicle_test` exercises streaming and seams for free. Course, markers and scenery stay testground-only
  until stage 4: `sceneryInit` walks the whole map and makes a Jolt body per tree, and the course
  waypoints are testground coordinates.

### Stage 1: map data and the height/surface function
- `tools/import_dem.py <name> <lat> <lon> <size_km>`: fetch the Copernicus GLO-30 COG tile(s) from the
  public AWS bucket (`copernicus-dem-30m`) into a gitignored cache, crop a square around the centre,
  resample from degrees onto a metric grid (local equirectangular is fine at 16 km), write
  `assets/maps/<name>/height.r16` (uint16, little endian) and `map.json` (centre lat/lon, size,
  spacing, height offset/scale, spawn point and heading, attribution). Grid spacing 32 m (513 x 513
  for 16384 m, ~0.5 MB) so DEM samples sit on the level-5 node grid. Python venv with numpy and
  tifffile (imagecodecs only if the tile's codec needs it); document the command at the top of the
  script like `prepare_defender_model.py`.
- `--map <name>` on the command line (default `testground` until stage 6); on a real map the truck
  spawns from `map.json`, R respawns there, P (autopilot) is ignored. Moved up from stage 6 because
  the user drives it after stage 3.
- `src/world.{h,cpp}`: load a map; `worldHeight(x, z)` = bicubic DEM + detail noise (a few octaves,
  ~0.3 m at 10 m wavelength down to ~5 cm at 1-2 m, scaled by local roughness so flat valley floors
  stay drivable); `worldSurface(x, z)` from slope, altitude and curvature (rock on steep or high,
  grass/dirt on gentle, gravel on scree, mud in wet hollows). Pure and thread-safe.
  `testground` routes to the existing functions.
- `CREDITS.md`: Copernicus attribution ("Contains modified Copernicus DEM data ... (c) DLR e.V. /
  Airbus, provided under COPERNICUS by the European Union and ESA").
- Check: a unit test that the function is continuous (no steps across the 30 m DEM cells) and a
  quick image dump of the height + surface map for eyeballing.

### Stage 2: streamed physics tiles
- 64 m physics tiles at 1 m spacing (65 x 65 samples, sharing edge samples so seams are exact),
  each its own static `HeightFieldShape` body. Jolt rounds 65 up to its block size (66) and pads with
  no-collision samples, so that's fine. It splits each cell on the (x, z)-(x+1, z+1) diagonal; the
  render mesh must use the same one (the current mesh doesn't). Keep a 5 x 5 ring (320 m) around a
  look-ahead point (truck + 1.5 s of velocity); build missing tiles on the worker pool, add/remove
  bodies on the main thread between steps. The pool (plain std::thread) lives in `world.cpp` and is
  shared with the render nodes; physics tiles get top priority. Shape creation is thread-safe
  (immutable, no physics-system access); body add/remove isn't, so only the main thread does it.
- If one of the 3 x 3 tiles under the truck is missing, the main thread builds it itself (steals
  the job) rather than waiting on a worker; count stalls in the HUD.
- `simTerrainHeight` / `simSurfaceAt` read the resident tile (bilinear on the 1 m grid, so they match
  the collision mesh) and fall back to the function when nothing is resident (camera, scenery
  placement). Scenery colliders move into the tiles (stage 4). `simInit` caps bodies at 1024: fine
  for 25 tiles plus the testground's ~350 colliders; raise it when scenery streams.
- Check: `simTerrainHeight` is continuous across a seam, and a test hops the truck along 2 km of
  Sani Pass (a straight 30 m/s line doesn't exist there) with every landing on solid ground and no
  stalls; the existing testground runs cross seams at speed already.

### Stage 3: variable-LOD terrain rendering (chunked quadtree, CDLOD-style)
- Quadtree over the map: root 16384 m, leaves 64 m; every node is a 65 x 65 vertex grid (so leaves are
  1 m, each level doubles spacing) plus a skirt to hide cracks.
- Selection each frame: a node at level L splits if its box (3D, using per-node height bounds from a
  min/max pyramid of the DEM) is within range[L-1] = 3 x the child's size, and all 4 children are
  resident; otherwise it draws. Never a hole. A child beyond its own range still draws at its level:
  its morph is 1 there, so it is the parent's shape anyway (no need for CDLOD's partial-quadrant
  draws). Frustum-culled. ~15 nodes per level, ~1 M triangles before culling.
- Geomorphing: each vertex also stores the height its parent level would give (even vertices: the
  same sample; odd: the midpoint of the parent's edge or diagonal, matching the triangulation); the
  vertex shader blends to it over the last 30 % of the node's range by vertex distance. Crack-free
  needs morph start >= 0.5 + size / (2 x range) = 0.67 with range = 3 x size; use 0.7. Skirts hide
  the transient case where a parent is drawn closer than its range while children stream in.
  Normals aren't morphed (a small shading step beyond ~200 m; accepted).
- Nodes built on the worker pool (heights at the level's spacing, normals, texture weights from
  `worldSurface`), uploaded on the main thread (`bgfx::makeRef`, no copy) with a per-frame budget,
  kept in an LRU cache capped by count (~800 nodes = ~135 MB); requests prioritised by distance. One
  shared index buffer; the root is built synchronously at load.
- Reuse `TerrainVertex` / `fs_terrain`; add a parent-height attribute and extend `vs_terrain` for the
  morph. Add the new shader inputs to the `lighting.sh` dependency list in CMake if they include it.
- Far plane 20 km, near plane 0.1 -> 0.5 m. bgfx gives this Mac a D24S8 backbuffer (Metal
  `Depth24Unorm`), so reversed-Z gains nothing as is; 24-bit depth from 0.5 m is ~0.1 m of error at
  1 km and ~20 m at 10 km, under the fog. If it ever fights: `init.swapChain.formatDepthStencil =
  D32F`, flip the projection and swap the depth tests to GREATER (about ten lines).
- Distance fog / aerial perspective towards the sky colour in `lighting.sh`: coefficient 0.006 ->
  ~0.00025 so 3 km is half fogged and the map edge is gone; hides far LOD too.
- Check: a test that selected nodes tile the map exactly with no gaps or overlaps at random camera
  positions; HUD line with nodes drawn, resident, pending, stalls.

### Stage 4: streamed, instanced scenery
- Placement per 64 m cell from a hash of the cell coordinates (same result every visit), density
  from `worldSurface`, slope and altitude. Generated with the cell, dropped when far.
- Instanced draws per kind and LOD (bgfx instance data buffers): grass < 60 m, Tree < 70 m,
  TreeFar < 300 m, billboard impostors (pre-rendered in Blender) out to ~2 km; boulders by size.
- Colliders for trees and boulders created with the physics tile they sit in.

### Stage 5: cascaded shadows
- 3 cascades (e.g. 30 m, 150 m, 800 m) replacing the single truck-centred map; terrain casts into the
  far cascade only.

### Stage 6: the map in play
- Default map becomes `sani`; map select in the ImGui panel; minimap/map overlay with the truck
  position. (Spawn, R and `--map` arrived in stage 1.)
- World-edge handling: a soft wall or turn-back at the map edge.

### Stage 7 (stretch, separate approval)
- Carve real tracks from OpenStreetMap (the Sani Pass road as gravel, switchbacks the 30 m DEM can't
  resolve), floating origin for maps bigger than 16 km, disk-baked hand-edited tiles.

### Budgets
- 60 fps on this Mac at the current window size with the truck at speed; terrain < 4 ms GPU,
  streaming < 1 ms main thread per frame; physics never waits more than one step for a tile.
- Memory: render node cache <= ~150 MB, physics tiles trivial.

## Next up

- **M7: vast real-world maps** — full plan in the next section.
- Foliage: wild syringa trees, Karoo boulders (colliders, climbable), grass tufts.
- **Per-vehicle engine sound** (requested, for future cars): the synth's numbers (cylinders,
  resonances, pipe length, silencer, clatter, turbo) are hard-coded in `src/audio.cpp`; move them
  into the vehicle's params JSON (`params/defender.json`) beside the drivetrain.
  The synth has hit its realism ceiling ("unrealistic and unrefined"): the real upgrade is recorded
  loops (diesel at a few rpm, on/off load, from freesound CC0/CC-BY) crossfaded and pitch-shifted by
  rpm, with the synth turbo and clatter layered on top.

## Deliberately deferred

- Deformable terrain / mud ruts — big job (GPU heightfield edits + collision rebuild). Add
  after M5 if mud feels flat.
- Winch, tire flex/visual deformation, damage, multiple vehicles, multiplayer, menus.
- Full terramechanics (Bekker-Wong with shear) — only if simple sinkage drag feels wrong.

## Risks

- **Low-speed tire stability** is the hardest problem here; budget real time for M3.
- **Solid-axle constraint stiffness** in Jolt at 1 kHz — if links go soft, fall back to a
  custom axle-as-generalized-coordinate model (articulation angle as one DOF).
- **bgfx shader workflow** (`$input/$output` varyings, `shaderc` per backend) has a learning
  curve; get it right in M0 so it never bites again.
