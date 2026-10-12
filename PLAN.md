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

### Stage 1: map data and the height/surface function ✅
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

### Stage 2: streamed physics tiles ✅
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

### Stage 3: variable-LOD terrain rendering (chunked quadtree, CDLOD-style) ✅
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
  positions; HUD line with nodes drawn, resident, pending, stalls (`OFFROAD_STATS=1` prints it to
  stderr once a second, with bgfx's GPU time).

### Stage 4: streamed scenery with dynamic LOD ✅
Requested: "proper dynamic LOD for foliage". Today (`scenery.cpp`) only the testground has scenery:
placed over the whole map at startup, one draw call each, fixed metre cut-offs (Tree < 70 m,
TreeFar < 250 m, boulders < 200 m, grass < 50 m) that pop.

- **Streaming:** placement per 64 m cell from a hash of the cell coordinates (same result every
  visit), built on the worker pool with the cell, dropped when far. Colliders for trees and
  boulders created with the physics tile they sit in (main thread, between steps).
- **Ecology, not one list:** density and species from `worldSurface`, slope, altitude and the DEM
  hollow/wetness term. Sani: tussock grass and rock above ~2500 m, shrubs on the slopes, syringa
  and other trees only in the lower valleys; nothing on steep rock or in mud. Species table in
  data (`assets/scenery/biome.json`), so maps can differ.
- **LOD by projected screen size, not metres:** each kind has LOD meshes with a target size in
  pixels; the level is chosen from object radius / distance, scaled by FOV and viewport height. A
  big tree keeps detail further than a shrub; zooming the camera does the right thing.
- **No pops:** a ~10 % hysteresis band plus a short dithered cross-fade (screen-door alpha in the
  fragment shader, both levels drawn during the fade, ~0.3 s), which also works with shadows.
- **Distance thinning:** small things (grass, pebbles, small shrubs) get sparser with distance by
  a per-instance random threshold against a density curve, and shrink/fade out before their end
  distance, so there is no grass line.
- **Impostors for the far field:** each tree/shrub species pre-rendered in Blender from 8 azimuths
  (plus top) into an atlas with colour + normal; the shader picks/blends the two nearest views
  and lights them like the terrain, so a far tree doesn't swivel to face you. Out to ~2-3 km,
  then fog takes over.
- **Instanced draws:** per kind and LOD one bgfx instance buffer per frame (transform + fade +
  tint); frustum culling per cell first, then per instance.
- **Budget:** per-kind caps on instances and triangles; if exceeded, the screen-size thresholds
  are scaled up for the next frame (a simple feedback loop) instead of dropping frames. HUD line
  with instances and triangles per kind.
- **Shadows:** only the nearest LODs cast (cascade 0/1 once stage 5 lands); impostors don't.
- Checks: a test that cell placement is deterministic and stable across reloads; the LOD choice
  is monotonic in distance with hysteresis (no flapping at a fixed distance); screenshots of a
  dense valley at three camera distances; fps at the densest spot within budget.
- Done 2026-10-12 (`scenery_test` covers the first two). Notes: budget feedback is a sqrt step
  capped at 3 %/frame (a 10 % multiplicative step oscillated); `--spawn x z` to look at other
  parts of the map; impostors are one more LOD level so hysteresis/cross-fade/thinning apply
  unchanged; the syringa Tree LOD0 is 48k triangles, so its budget keeps only ~8 at full detail.
  Not done: the terrain-cast shadow for scenery (stage 5), per-kind instance caps (the triangle
  budget covers it), and a top view in the atlases.

### Stage 5: cascaded shadows ✅
Today: one 2048 map covering 80 m around the truck (`render.cpp` kShadowArea), terrain casts within
60 m, scenery within 45 m, `lighting.sh` hard-codes the texel size. User report: "a large square
shadow appearing above the vehicle sometimes" — reproduce and root-cause first (suspects: terrain
self-shadowing inside the map's square footprint; shadow pass drawing a node at a different LOD /
morph / detail noise than the visible pass; light near/far clipping; the 1-texel "off" rect).

- 3 cascades (e.g. 0-25 m, 25-120 m, 120-600 m, split by a log/linear blend), one atlas or array,
  each fitted to its slice of the view frustum by a bounding sphere so it doesn't shimmer when the
  camera turns, and snapped to whole texels.
- Cascade chosen per pixel by view depth, blended over a short band at the splits; PCF sized per
  cascade; bias scaled by cascade texel size and slope.
- Casters per cascade: truck and near foliage LOD0 into cascade 0/1, trees and boulders into all,
  terrain into the far cascade(s) only (it shadows itself through hills, not its own bumps).
  Impostors cast a cheap card shadow into the far cascade or none. Same LOD/morph/noise in the
  shadow pass as the visible pass for anything that casts.
- Settings: Low off; Medium 2 cascades x 2048 to ~150 m; High 3 cascades x 2048 (or 4096 near) to
  ~600 m with foliage casting. Pass texel sizes to the shader instead of the hard-coded 1/2048.
- Checks: screenshots at the three distances and while turning the camera (no swimming, no seams
  at splits, no square), fps on Medium (60) and High (30) at the spawn and the tree valley.
- Done 2026-10-12. Square shadow: reproduced once (`s5_rep3`, 130 km/h on a 31 degree slope facing
  away from the sun): a dark region with the straight edges of the light-space footprint, acne
  from the fixed 0.0008 bias at grazing incidence, cut off where the footprint ends; what looked
  like a checker inside it was the gravel surface band (present with casters off too). Fixed by
  construction: cascades fitted to view-frustum slices (no truck-centred square), slope-scaled
  bias and normal offset in that cascade's texels, every cascade blending to the next / to
  daylight over its last 10 %. Not seen again in ~15 drives on that slope.
- As built: up to 3 cascades of 2048 D16, splits 25/120/600 m (Medium 30/150 m), each the
  bounding sphere of its slice, texel-snapped, depth range reaching 300 m up-sun for hills.
  Casters by mask: truck/markers near cascades, terrain all but the first, shadow kinds' finest
  LOD into every cascade holding it, coarser LODs into the last, impostors none.
- Known ceiling: MSAA 8x blacks out every shadow lookup (whole scene in shadow) on this
  Metal/bgfx, also on the build before the cascades; the option is capped at 4x until that's
  understood. High preset now 4x.

### Stage 5b: foliage quality pass (spend High's spare GPU) ✅ (first pass)
Measured: High in the tree valley uses 11.7 of its 33 ms; trees are not budget-limited any more,
placement and assets are. The valley reads as scattered trees and thin tufts on bare ground.

1. Ground cover: dense, clumped grass near the camera (cheap cards/blades, noise- and
   wetness-driven patches, per-instance colour variation), not evenly sprinkled thin tufts.
2. Riparian vegetation: trees and shrubs concentrated along the D8 stream lines (already computed
   for mud), thinning away from them; valleys should read as bush in the folds, open grass above.
3. Assets: dense tussock clumps; Sani flora (Helichrysum everlastings, red-hot pokers, proteas
   lower down); a syringa LOD0 of leaf cards (~5-8k tris, not 48k) so trees stay detailed to
   ~100 m; impostor top view.
4. Shading: wind sway in the vertex shader (per-instance phase, stronger at the tips), leaf
   translucency when backlit, darkening at plant bases, alpha-to-coverage with MSAA for leaf edges.
5. Foliage casts into the cascades from stage 5 on High.
- Checks: before/after screenshots at the spawn and the valley on each preset; Medium stays at
  60 fps, High at 30 with headroom; budgets and `!` flags in the HUD.
- Done 2026-10-12, first pass: leaf-card syringa LOD0 (7.5k tris from 28.5k, 1 in 4 leaf islands
  scaled 1.9x, wood decimated) and a 2.9k TreeFar, so High holds ~475 full-detail trees in the
  valley (1.6 M tris, GPU 18 ms of 33); an aloe (Quiver Tree 02 decimated) on dry rocky slopes;
  riparian density (wet-loving kinds thin out with distance from the stream lines, dry ones
  towards them); per-plant colour variation, base darkening, backlight through leaves, wind sway
  in the vertex shader, alpha-to-coverage edges. Not done: dense clumped ground-cover cards
  (the tussock/tuft assets are still thin), everlastings/proteas (none on Poly Haven), impostor
  top view, foliage casting on Medium (High casts from the shadow kinds' finest LOD).

### Stage 5c: lighting state, dense clumped grass ✅ (first pass)
Requested: "dense, clumped grass", keeping the coming time of day in mind (real-time cycle, night
driving with headlights). Today the ground cover is thin tufts sprinkled evenly on bare ground, and
the lighting is constants: `kSun` (render.cpp), sun colour / ambient / sky / fog colours in
`lighting.sh`, the fog colour again in `fs_dust.sc`, the clear colour 0x9ab8d4.

0. **Prerequisites.**
   - One lighting state, set per frame: sun direction + colour, sky zenith/horizon colours,
     ambient sky/ground, fog colour + density, clear colour; uniforms read by every lit shader
     (incl. dust, sky, impostors, foliage). Default values = today's look, so nothing changes yet.
     Nothing may bake lighting into textures or vertex colours from here on.
   - Trim Medium back to a steady 60 fps in the tree valley (55-60 since the cascades).
1. **Grass field:** a camera-centred ring of small cells (e.g. 4-8 m) filled on the worker pool
   with grass clumps; clump meshes of crossed blade cards (a Blender-made clump in 2-3 LODs, ~60-200
   tris near, one card far) drawn instanced, thousands to tens of thousands per frame by preset.
2. **Clumping:** density = surface/slope/wetness x a two-scale noise (patches of tens of metres,
   tufts within them) so it reads as meadow, bare patches and dense swathes, not a sprinkle; denser
   near streams; none on rock, gravel bands, mud or steep slopes. Per-clump height, lean, colour
   (green <-> straw, by altitude/wetness + noise), so it isn't uniform.
3. **No grass line:** density and height fade out with distance; the terrain under and beyond the
   grass gets the same grass colour/texture weighting, so the far field reads as grass, not dirt.
4. **Wind:** shared with foliage (gusts travelling across the field, per-blade phase, bend ~ height^2).
5. **Bends as the truck passes:** wheels and body as a few spheres/capsules in a uniform; blades
   within reach lean away, smoothly springing back. Lasting flattened tracks come later with
   ruts (deferred list).
6. **Lighting:** lit only through the lighting state; translucency when backlit (strong at
   dawn/dusk); shaded darker towards the root; shader written so a few spot lights (headlights)
   can be added to the same loop later. Receives the cascaded shadows; casts only in cascade 0 on
   High (or not at all).
- User choices (2026-10-12): colour follows the real date (season input: October = fresh green
  through last year's straw, July = straw-gold); height mixed, a short ankle-high grazed sward with
  knee-high tussock clumps in wetter patches.
- Budgets: Medium 60 fps, High 30 fps at 1080p in the valley and on the plateau, spike count 0
  while driving. HUD shows grass clumps/triangles.
- Checks: before/after screenshots (spawn, valley, plateau) per preset, close-up of the truck
  pushing through grass, a far shot showing no grass line; a headless test that clump placement is
  deterministic per cell.
- Done 2026-10-12 (first pass, not yet looked at by the user):
  - Lighting state (`render.h Lighting`, `u_light[8]`): sun dir/colour/glow, sky zenith/horizon,
    ambient sky/ground, fog colour + density, clear colour; every lit shader incl. dust and sky.
    Before/after screenshots identical but for wind sway and HUD digits.
  - Medium valley: bisected (GPU ms, Medium valley): no cascades 5.3, one 7.1, two 8.8; the truck
    (174k triangles) cast into every cascade for 2.1 of that. `renderShadowMask` now sends a caster
    only into cascades whose receiver band its reach overlaps (chase cam: the first). 8.8 -> 7.6.
  - Found on the way: shadows were black (whole range in shadow, sharp edge at its end) after any
    `bgfx::reset` (MSAA, vsync or window size change) on Metal: render targets made before a reset
    are never written again. Medium/Low pick MSAA 2x/off while bgfx starts at 4x, so Medium never
    had shadows, and changing a setting or resizing broke them on any preset until a restart; the
    stage-5 "MSAA 8x blackout" was this. Fixed by recreating the cascade maps after each reset; 8x
    shadows work now (the 4x cap stays until its cost is measured).
  - Grass (`src/grass.*`, `vs/fs_grass`, `grass.sh`, `wind.sh`): 8 m cells in a ring around the eye,
    32 x 32 jittered slots, built on the pool; clumps sorted by a random key into one static
    instance buffer per cell, drawn as a prefix (preset density x distance fade), nothing copied
    per frame. Procedural crossed-blade clumps 70/21/4 triangles by cell distance (12/26 m), solid
    blades (no alpha test), drawn before the terrain. `grassAt()` (dirt only, the terrain's slope
    weight, ~30 m patches x ~2 m tufts, wetter = denser/greener/tussocks) feeds both the placement
    and the terrain vertices (Color1: mud, gravel, grass density, colour bias; vertex 48 -> 40 B),
    so the ground beyond the blades is the same grass. Season from the date (October: green through
    straw, July: straw-gold; `OFFROAD_MONTH` overrides). Wind shared with foliage; the wheels, body
    and a shrinking trail of the body push blades aside and let them spring back. Lit only through
    the lighting state, receives cascades, backlit translucency, dark roots; casts nothing.
    Presets: Low 25 m x 0.5, Medium 40 m x 0.7, High 65 m x 1.0. The old tuft kinds are gone.
  - Measured 1920x1080 (Low 1280x720), 30 s parked + a 48 s drive with respawn, teleport and
    preset changes, old build vs new back to back. GPU ms before -> after: Low valley 3.4 -> 3.6,
    plateau 3.1 -> 3.2; Medium valley 8.3 -> 7.7 (now with working shadows and 14.6k clumps / 466k
    tris), plateau 8.0 -> 7.2; High valley 17.1 -> 17.6 (39k clumps / 653k tris), plateau 15.8 ->
    14.2. All at their cap. Spikes (frames > 1.5 periods after warm-up, screenshots excluded):
    before 0-3 per run, after 0-4, every one of them time in bgfx::frame (vsync misses) with
    grass/terrain/scenery under 0.6 ms; none at respawn, teleport or preset change. Caveat: the
    user's own game shared the GPU throughout, so frame time ~ both games' GPU time.
  - Measuring hooks (main.cpp): `OFFROAD_PRESET`, `OFFROAD_DRIVE`, `OFFROAD_CAMERA`, `OFFROAD_EVENTS`
    (respawn/preset/teleport at times), `OFFROAD_SHOTS` (in-game screenshots, work on a locked
    screen), `OFFROAD_WINDOW`; measuring runs never save settings.
  - Not done: grass casting shadows (cascade 0 on High); LOD changes per whole cell, no cross-fade
    (blade pop at 12/26 m, small at that size); flattened tracks (deferred with ruts); headlight
    terms (time of day); dust puffs are still unlit colours; the season curve is southern
    hemisphere for every map; no per-map grass tuning (biome.json); the user's eyes on it.

### Stage 6: the map in play
- Default map becomes `sani`; map select in the ImGui panel; minimap/map overlay with the truck
  position. (Spawn, R and `--map` arrived in stage 1.)
- World-edge handling: a soft wall or turn-back at the map edge.

### Stage 7 (stretch, separate approval)
- Carve real tracks from OpenStreetMap (the Sani Pass road as gravel, switchbacks the 30 m DEM can't
  resolve), floating origin for maps bigger than 16 km, disk-baked hand-edited tiles.

### Budgets
- Render at most 1920x1080. Low/Medium presets: 60 fps on this Mac (Radeon Pro Vega 20); High: 30 fps,
  capped there, and its spare GPU time goes to foliage (user: "use the budget for better foliage").
- Terrain < 4 ms GPU on Medium,
  streaming < 1 ms main thread per frame; physics never waits more than one step for a tile.
- Memory: render node cache <= ~150 MB, physics tiles trivial.

## Proving ground map (stations 1-9 built)

Requested: "a new map which will be more like a contrived obstacle course. Think of the classic axle
twister tests etc." A manufacturer-style test track (`--map proving`), the showcase for the solid
axles, diffs, lockers/TC and surfaces.

### How it's built
- A procedural map like `testground` (a height function in `world.cpp`, ~512 m-1 km, flat
  compacted gravel between stations) plus **obstacles as static meshes**, because a 1 m heightfield
  can't do vertical steps, sharp crests or exact ramps. Obstacles are data: `assets/maps/proving/
  obstacles.json`, each a type + position + heading + parameters, built into Jolt static bodies
  (boxes, convex hulls, mesh shapes; `addStatic` in sim.cpp already does trunks/boulders) and
  matching render meshes with a concrete/timber texture. Adding a station = adding JSON.
- Every station has a sign, a start and end gate, and readouts on the HUD while you're in it.

### Stations
1. **Axle twister:** alternating humps and pits offset by the wheelbase and track (staggered ~400-
   600 mm, concrete), so diagonally opposite wheels lift; a gentle and a severe version. Readout:
   max articulation per axle, wheels off the ground, which aids/lockers were on.
2. **RTI ramp:** a 20 degree ramp; drive one front wheel up until another wheel lifts. Readout:
   the Ramp Travel Index score (distance up the ramp / wheelbase x 1000), as in the real test.
3. **Side slope:** traverse lanes at 20, 25, 30 and 35 degrees with the tilt angle on the HUD and a
   warning near the truck's static tip angle.
4. **Climb and descent ramps:** 20/30/35/40/45 degree concrete ramps, one with a mid-slope stop
   line (hill start, handbrake), and a long descent for low range/engine braking.
5. **Breakover / approach / departure:** crests and ditches at set angles around the Defender's
   (approach ~51, departure ~35, breakover ~25 degrees), so you find where it grounds. Needs a
   "chassis touching" detector and HUD warning.
6. **Steps and logs:** 200/300/400/500 mm square steps and log crossings (single, staggered).
7. **Rock garden:** boulders placed by hand (existing boulder colliders) in a narrow lane.
8. **V-gully and ditch crossing:** diagonal approach forces cross-axle.
9. **Mud and sand troughs:** the M5 surfaces in marked lanes with depth markers (water waits
   for a water system).
10. **Later/fun:** a see-saw (dynamic plank), a tilting platform, a timed full course linking all
    stations with a lap clock (reuses `course.cpp` gates).

### Checks
- vehicle_test gets a station test or two (RTI on the ramp gives a stable number; the truck lifts a
  wheel on the twister with the centre diff open and crosses it with lockers/TC), screenshots per
  station, Medium 60 fps.

### As built (stations 1-9; 10 not started)
- `--map proving`, keys 1-9 drop the truck at a station, R back to the start. Concrete decks are
  one generic type (profile of [angle, run] segments, bank, twister pattern, painted stripes);
  boxes (steps, kerbs), logs, hand-placed boulders; troughs and V ditches are carved terrain.
- Measured (vehicle_test and scripted drives): RTI ~516 at 1.5 and 3 km/h (published 110 figures
  are high 400s). Severe twister: stuck without traction control (centre locked or not), across
  with it; gentle crossed with open diffs. Side slope 25 deg tilts the body ~30. Climbs: 20-40 deg
  go, the tail scrapes from 30; 45 deg stops on the bumper. Crests ground at 50 deg breakover, not
  40; ditches: 30 deg passes with scrapes, 40 and 50 bury the bumper. Steps: 500 mm stops on the
  bumper. Long descent: manual low first, centre locked holds ~11 km/h; the auto box upshifts and
  runs away.
- Known gaps: the body is one box with 0.5 m clearance, so breakover is ~40-50 deg instead of the
  real ~25 and departure ~30 (real ~35); a sill/bumper shape would fix both. The axle housing box is
  fatter than a real tube, so it touches the RTI ramp edge just after the score is taken. The
  handbrake (4 x 700 Nm) can't hold the truck on 30 deg, so the hill start is on the 20 deg ramp.
  No water in the troughs.

## Time of day ✅ (first pass, branch time-of-day)

Requested: a real-time cycle (the sun follows the real clock) with night driving and headlights.
- **Sun and moon from the real clock:** solar position (NOAA algorithm) from the system date/time
  and the map's centre lat/lon (`map.json`), so Sani Top gets its real sunrise; moon position and
  phase for night light. No speed-up or chosen time (the user picked real time only); a debug
  override for testing.
- **Sky:** analytic sky (e.g. Preetham/Hosek-Wilkie-style, or a cheap gradient fit) driving the
  lighting state from stage 5c: sun colour and strength through the atmosphere, ambient sky/ground,
  fog colour, clear colour; stars at night.
- **HDR + exposure:** render to a float target, auto exposure (eye adaptation) and a tonemapper, so
  noon and moonlight both work; the HUD/UI stay LDR.
- **Shadows at low sun:** long shadows stress the cascades (ranges, bias at grazing light — the
  square-shadow class of bug); fade sun shadows out below the horizon, switch to moon shadows (or
  none) at night.
- **Headlights:** two low-beam spot lights (plus high beam / spots as a toggle) from the truck's
  light positions, in every lit shader including terrain, grass and foliage; light cones on dust;
  one spot shadow map for the headlights if affordable on High.
- Check: screenshots at dawn/noon/dusk/night via the override; fps per preset at night with lights.
- User decisions (2026-10-12): **realistic moonlight** (full moon shows hills and the track, new
  moon is near black beyond the headlights, stars; eye adaptation lifts it only a little). **Real
  time plus a pause-menu override**: Graphics/World gets "Time of day: Real time / fixed hour"
  (saved in settings.json like the graphics options), no speed-up. The grass season stays on the
  real date (it's only the grass colour).
- Headlights: a key to toggle (low beam / high beam / off); the dashboard shows it.
- Budgets as everywhere: Low/Medium 60, High 30 at 1080p, no new spikes when the hour changes or
  lights toggle.
- Done 2026-10-12 (not yet looked at by the user):
  - `src/sky.*`: sun from NOAA's ecliptic longitude/obliquity, moon from the Astronomical Almanac's
    low-precision series (~0.3 deg, no parallax), both through GMST to the map (+X west, +Z north),
    refraction included; lit fraction from the elongation. `MapInfo.lat/lon` from map.json
    (procedural maps default to Sani's). Time: the clock, the pause menu's "Time of day" (Real time
    / 00:00-23:00 today, saved as `timeOfDay`, kept by presets) or `OFFROAD_TIME="YYYY-MM-DD HH:MM"`,
    both in the map's standard time (UTC + round(lon/15) h; Sani = SAST). `sky_test`: solstice noon
    elevations at Sani within 0.2 deg, solar noon and the June sunrise within 3 min, moon full/new
    at the 2026 eclipses, half at last quarter, the midday sky = the old fixed look.
  - Sky model (`skyLighting`): sun colour by Kasten-Young air mass with per-channel extinction
    fitted to the old colour at the old fixed sun (58 deg); sky level (log table, twilight
    compressed so civil dusk is dim but readable) and zenith/horizon/glow colours by elevation; a
    broad warm glow round a low sun; ambient from sky + ground bounce; fog and clear colour = the
    horizon. At night the moon is the key light (lit fraction cubed, bluish, 0.035 of midday sun
    when full and high, i.e. compressed from 1/400000) and casts the cascades; an airglow floor
    makes a new moon near black. The dome draws the sun disc, the moon with its phase, stars.
    Dust puffs are lit (they were daylight-coloured).
  - HDR: RGBA16F + D24S8 target carrying the MSAA (Metal resolves at the pass end), tonemap pass =
    exposure, identity to 0.7 then a soft shoulder, dither; ImGui/HUD after it in LDR. The swap
    chain has no MSAA now, so an MSAA change only recreates the target; resets and resizes recreate
    every target (`createTargets`). Found on the way: OR-ing BGFX_TEXTURE_RT onto an MSAA mode
    changes the mode (RT | X2 = X4), which mismatched colour and depth and rendered black on 2x.
    Exposure: from the sky model (the light on the ground vs midday, ^0.8, at most 3 stops up),
    eased in log space (0.7 s brighter, 3 s darker).
  - Low sun: the terrain only cast into cascades 1+, so at a low sun a ring of light (or a
    straight edge) followed the camera at cascade 0's end where the hills' shadows stopped. Now
    the terrain also casts into cascade 0 below ~20 deg, and a node casts when the cascade sphere
    swept up-sun by the caster reach touches it (was: the sphere only). Sun shadows fade with the
    sun's colour as it sets; the moon's come in as the dusk dims.
  - Headlights: H cycles low / high / off (dashboard LIGHTS + blue MAIN BEAM; `OFFROAD_EVENTS`
    t:h, and t:o<n> sets the time of day). Lamps from the model's Main_Headlights bounds (the loader
    keeps part material names and bounds). Spot term in shade/shadeGlossy (terrain, truck,
    scenery, impostors, foliage), grass (as flat ground, so no beam edge where the blades end) and
    dust; beam pattern shaped so 5-30 m of ground is lit about evenly, low beam cut off at the
    lamps' horizon.
  - Measured 1920x1080 (Low 1280x720), 30 s parked, the user's game closed, before = the vehicle-defs
    build. GPU ms before -> noon -> new-moon night with low beam: Low valley 3.7 -> 4.3 -> 4.4,
    plateau 3.2 -> 3.4 -> 3.5; Medium valley 8.9 -> 9.8 -> 10.3, plateau 8.0 -> 8.1 -> 8.7; High
    valley 17.4 -> 18.9 -> 19.8, plateau 14.4 -> 14.5 -> 15.1; all at their cap (60/60/30), 0
    spikes after warm-up, worst frame 19 ms (Low/Medium) / 34 ms (High) in every after-run (the
    before runs had 10 and 2 spikes on Low, worst 40 ms, noise). 48 s drives per preset with
    lights on/high/off, the hour set to 23:00, 12:00, 05:00, back to real time and a preset change
    and back: 0 spikes after warm-up before and after (min fps 30 = the High preset's cap while in it).
  - Screenshots via OFFROAD_TIME: dawn, noon, dusk, full moon and new moon with low beam, new moon
    with high beam in the valley.
  - Not done / known gaps: exposure is metered from the sky model, not the image (no adaptation to
    the headlights or to looking into a shadowed valley; a luminance chain if that matters); no
    headlight shadow map (lights pass through rocks; High has ~13 ms spare, untried); no headlight
    specular on the truck/grass; stars don't wheel with the sidereal time and have no twinkle; no
    moon parallax; no hill shadows beyond the last cascade (600 m on High), so a valley at sunset
    stays sunlit past that; the sky is a fitted gradient, not Preetham/Hosek; dawn/dusk look is
    tuned by eye on one valley; no lens flare or headlight glow sprites; gamepad has no lights
    button.

## Next up

- **M7: vast real-world maps** — full plan in the next section.
- Foliage: wild syringa trees, Karoo boulders (colliders, climbable), grass tufts.
- **Vehicle definitions** — done on `vehicle-defs` except the model/dashboard part (see the section).
- **Sample-based engine sound**: the synth has hit its realism ceiling ("unrealistic and unrefined").
  Recorded loops (diesel at a few rpm, on/off load, freesound CC0/CC-BY) crossfaded and pitch-shifted
  by rpm, synth turbo and clatter layered on top; selected by `sound.engine.type` in the vehicle file.

## Vehicle definitions (plan)

Requested: "the engine audio config would be saved along the rest of the config for the defender
as we will be adding other cars", the torque curve in the JSON too, and (later) "ensure all vars
related to the defender specifically can be customised with json so we can add in a 2nd vehicle.
Don't worry about the model, just all the engine, suspension etc." So: every vehicle-specific
number in the physics, drivetrain, aids, tyres and sound moves to the file; the 3D model, dashboard
and HUD title stay Defender-only for now (steps 3 and the model part of the schema wait).

### Done (2026-10-12, branch vehicle-defs)
- **Steps 1, 2, 5 and the body shape are in; step 4 mostly; step 3 only the HUD title.**
- `vehicles/<id>/vehicle.json`, grouped (`name`, `body`, `suspension`, `tyres`, `steering`, `engine`,
  `transmission`, `brakes`, `aids`, `sound.engine`), read with `json.h`, written by a Json-tree
  printer in `sim.cpp`. `kParams` is a table of dotted paths over every scalar (~110, sound included);
  arrays by hand: `body.inertiaHalfExtents`, `body.shapes`, `suspension.axleHalfExtents`,
  `engine.torqueCurve`, `transmission.gears`, `sound.engine.cylinders` (strike level per cylinder; the
  count is the cylinder count). Unknown keys warned, out-of-range clamped, bad arrays ignored whole,
  unparseable files leave the truck as it was. Loads start from the code defaults. The old flat
  `params/defender.json` is read once if present and moved (`.old`).
- No Defender number left in `sim.cpp`/`audio.cpp`: the `defender` and `tyre` namespaces, stops, clutch,
  shift time, ABS/TC, the sim.h geometry constants and `kNominalTyrePressure` are all `simParams()`
  fields. Physical constants (gravity, air density) and the surface table stay in code. The
  twister obstacle keeps the Defender's wheelbase/track as its own constants (it's concrete).
- Test: `vehicles/defender110/vehicle.json` loaded over a zeroed struct == the code defaults.
- Sound: `EngineSound` (audio.h) inside `VehicleParams`; the audio thread gets an immutable copy via an
  atomic pointer, read once per callback (ponytail: the replaced copy is freed one swap later). Synth
  output bit-identical before/after (hash of steady cases and a sweep, game flags `-O3 -mfma`).
- `--vehicle <id>`; the params panel has a vehicle combo (rebuilds where it stands, ~0.3 ms, no frame
  spike), headers per group, gears as sliders and the torque curve as draggable points on a
  torque/power plot (step 4, the cheap version). `OFFROAD_EVENTS` `t:v<id>` switches in measuring runs.
  `vehicles/landcruiser70` = the Defender's numbers named "Toyota Land Cruiser 70", Defender model.
- Body shape: tub from 0.64 m, rails/sills/floor between the axles from 0.32 m, rear crossmember from
  0.58 m. Ramp sweeps (crawling, 1 deg steps): breakover / approach / departure first contact 40 / 40 /
  30 deg before, 25 / 49 / 34 after. Proving ground crawled headless (stations 4-6): crests 20 clear,
  30 grounds, 40/50 high-centre; the 30 deg climb grounds on its top crest, 35-45 high-centre; logs
  300/450 brush the rails; the 400 step high-centres once the front wheels are up. vehicle_test: only
  the moguls crossing changes (chassis contact there) and two later checks by carry-over; a 20 deg crest
  stays clear and a 26 deg one grounds.
- **Not done:** model/dashboard from the file (step 3: model path, node names, tacho range, redline);
  `aids` on/off defaults (`abs`/`tractionControl` booleans) not in the file; `sound.engine.type` only
  accepts "synth"; the panel can't add/remove gears or curve points (edit the file); the vehicle
  list is scanned once at start; real LC70 numbers and model. Shapes' heights are fitted to the quoted
  angles, not measured off a chassis.

### Where things stood before
- `params/defender.json` holds 28 flat numbers (`VehicleParams` in `sim.h`, listed in `kParams`
  with min/max). `simLoadParams` is a key search, not a JSON parser ("nested values need a real
  one"). F-key/ImGui edits a draft, saves, and the file hot-reloads; `simApplyParams` already
  rebuilds the vehicle bodies where they stand, so geometry changes can hot-reload too.
- Still hard-coded, and Defender-specific:
  - `sim.cpp namespace defender`: track 1.486, front axle offset, body centre height, coil spacing,
    idle 750 / cut 4400 rpm, 132 km/h limiter, six gear ratios, reverse 4.935.
  - `sim.cpp engineTorque`: the torque curve (rpm, fraction of peak) and motoring drag (20 % of peak).
  - `sim.cpp` ~512: clutch capacity, ABS/TC slip targets.
  - `sim.h`: wheelbase 2.794, wheel radius 0.403, wheel width 0.235, body and axle box extents
    (used by `main.cpp`, `course.cpp`, tests; ~25 uses).
  - `audio.cpp`: every synth number (cylinders, firing order spread, block/pipe/silencer, clatter,
    turbo spool and whistle).
  - `main.cpp`: the model file and its node names (`Body`, `Wheel_FL`...), HUD label "Defender 110";
    `ui.cpp`: tacho range and redline.

### Decisions
- **One folder per vehicle**: `vehicles/defender110/vehicle.json` (physics, drivetrain, aids, model,
  dashboard, sound), the GLB next to it later. `params/defender.json` moves there; `--vehicle
  defender110` picks one (default the Defender). A missing file falls back to the code defaults,
  which stay the Defender so tests and first runs still work.
- **Real JSON, grouped**: sections `body`, `suspension`, `tyres`, `engine`, `transmission`, `brakes`,
  `aids`, `model`, `dashboard`, `sound`. Arrays for the torque curve and gears. Use a real parser
  (`src/json.h`, the nested reader already used for biome.json and settings, plus a hand-written
  grouped writer like `settings.cpp`) instead of growing the key search; keep the existing behaviour: unknown keys warned, out-of-range values clamped and
  warned, missing keys keep defaults.
- **The file is the source of truth for tuning; code defaults mirror it.** A test loads
  `vehicles/defender110/vehicle.json` and checks it equals the defaults, so they can't drift silently.
- **No behaviour change in step 1**: every existing `vehicle_test` number must come out identical
  after the move (same constants, just read from the file).

### Proposed schema (Defender values)
```json
{
  "name": "Land Rover Defender 110 Puma 2.4 TDCi",
  "body": { "mass": 2040, "frontWeightShare": 0.53, "cogHeight": 0.72, "wheelbase": 2.794,
            "track": 1.486, "frontAxleOffset": 1.52, "bodyCentreHeight": 1.25,
            "bodyHalfExtents": [0.895, 0.75, 2.22], "dragArea": 1.8 },
  "suspension": { "rideFrequency": 1.3, "dampingRatio": 0.35, "coilSpacing": 1.0,
                  "front": { "bump": 0.085, "droop": 0.105, "antiRoll": 10000 },
                  "rear":  { "bump": 0.096, "droop": 0.12,  "antiRoll": 8000 },
                  "axleMass": 180, "axleHalfExtents": [0.6, 0.11, 0.11] },
  "tyres": { "radius": 0.403, "width": 0.235, "stiffness": 250000, "relaxationLength": 0.3,
             "wheelInertia": 4, "nominalPressure": 2.4 },
  "steering": { "maxSteer": 35 },
  "engine": { "peakTorque": 360, "idleRpm": 750, "cutRpm": 4400, "inertia": 0.4,
              "motoringDrag": 0.2, "speedLimitKmh": 132,
              "torqueCurve": [[0, 0.5], [750, 0.55], [1500, 0.85], [2000, 1.0], [2500, 0.94],
                              [3000, 0.79], [3500, 0.68], [4000, 0.57], [4400, 0.5]] },
  "transmission": { "gears": [5.443, 2.839, 1.721, 1.223, 1.0, 0.742], "reverse": 4.935,
                    "axleRatio": 3.54, "transferHigh": 1.211, "transferLow": 3.269,
                    "clutchCapacity": 1.4, "shiftUpRpm": 3200, "shiftDownRpm": 1400 },
  "brakes": { "front": 2500, "rear": 1700, "handBrake": 700 },
  "aids": { "abs": true, "tractionControl": true, "absSlip": 0.1, "tcSlip": 0.15 },
  "model": { "file": "assets/models/defender110.glb", "body": "Body",
             "wheels": ["Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"] },
  "dashboard": { "tachoMax": 5000, "redline": 4400, "speedoMax": 160 },
  "sound": { "engine": { "type": "synth", "cylinders": 4, "...": "every audio.cpp number" } }
}
```
(Body extents and other values not shown above are copied from the code when implementing.)

### Steps
1. **Parser and grouped file, no behaviour change.** Use `src/json.h`; `VehicleParams` grows the
   new fields (gears as a small fixed array + count, curve as a fixed array of points, max ~16);
   `kParams` becomes a table of JSON paths (`"engine.idleRpm"`) for scalars; arrays handled by hand
   with validation (curve rpm strictly rising, fractions 0..1.5, gears positive and falling, 1-10
   gears, cut > idle). Save writes the grouped form. Replace the `defender` namespace and the
   `sim.h` geometry constants with `simParams()` reads (the ~25 outside uses too); the auto box's
   `s_gear < 6` becomes the gear count. Move `params/defender.json` to
   `vehicles/defender110/vehicle.json` (keep reading the old path once, with a warning).
   Check: all vehicle_test numbers identical; file == defaults test.
2. **Sound settings.** An `EngineSound` struct for every `audio.cpp` constant, filled from
   `sound.engine`; handed to the audio thread as an immutable copy swapped through an atomic pointer
   (no locks in the callback). `synthcheck` output identical before/after.
3. **Model and dashboard (later, not requested yet).** Model path and node names from the file; HUD title from `name`; tacho
   range/redline from `dashboard`.
4. **ImGui editor.** Groups as collapsing headers; the torque curve as an ImPlot plot with draggable
   points and a live power curve (kW) beside it; gears as a list. Same draft/save/hot-reload flow.
5. **`--vehicle <id>`** and a vehicle list in the panel (switching rebuilds the truck where it is).
   Second car comes when there is one; the folder layout is the whole contract.

### User decisions (2026-10-12)
- Do steps 1, 2 and 5 now (file, sound, `--vehicle` + switching in the panel); step 3 stays later
  except the HUD title from `name`. Step 4 (ImGui editor) only if cheap; the flat params panel must
  keep working on the new fields.
- **Second vehicle now: Toyota Land Cruiser 70** (`vehicles/landcruiser70/vehicle.json`), a copy of
  the Defender's numbers with its own `name`, using the Defender model until it gets one. Real LC70
  numbers come later.
- **Body shape folded in:** the chassis collider becomes a per-vehicle list of boxes in the file
  (`body.shapes`: centre, half extents, optional rotation), e.g. main tub, front bumper, sills/floor
  between the axles, rear crossmember/tail, so the Defender grounds at its real angles (approach
  ~49 deg, breakover ~25 deg, departure ~34 deg at ~0.25-0.3 m chassis clearance) instead of the
  single 0.5 m-clearance box's 40-50 deg breakover. Mass/inertia stay from `mass` + `cogHeight`, not
  from the shapes. This is the one deliberate behaviour change: vehicle_test numbers must stay
  identical except checks the new shape legitimately changes (say which and why); the proving ground
  should then read true at stations 4-6.

### Scope notes
- The surface table (ground properties) stays shared: it describes the ground, not the car.
- Tyres ARE per vehicle (in scope): Magic Formula B/C (kBx/kCx/kBy/kCy), carcass slip limit and
  low-speed damping, vertical damping, nominal pressure. Also bump stop rate/ramp/damping, shift
  time, motoring drag, ABS/TC slip and speed thresholds (sim.cpp ~45-75, ~554-563). Physical
  constants (gravity, air density) stay in code.
- Not now: multiple engines/variants per vehicle (a second file covers it); sample-based engine
  sound (`sound.engine.type = "samples"` slot reserved, implemented with the recorded-loops item).

## Land Cruiser 79 single cab, 4.5 V8 ✅ (2026-10-12, branch time-of-day)
User: "let's turn it into a real cruiser", engine choice the 4.5 V8 turbo diesel (1VD-FTV).
- Model done (`assets/models/landcruiser70.glb`, `tools/prepare_landcruiser_model.py`); geometry in
  `vehicles/landcruiser70/vehicle.json` follows the model (3.027 m wheelbase, 1.482 m track, 0.445 m
  tyres: a bit short, narrow and big-tyred against a real 79's 3.18 / ~1.55 / ~0.40) and stays.
- Everything else from published LC79 figures, each with a source or a "(verify)" note like the
  Defender's: mass and weight split (single cab, empty bin: front-heavy), CoG, drag area; 1VD-FTV
  torque curve in absolute rpm (~430 Nm plateau, ~151 kW peak), idle/cut rpm, inertia; R151F 5-speed
  ratios, reverse, transfer high/low, diff ratio; brakes; suspension (front coils, rear leaf springs:
  stiffer rear rate, more rear damping; the model has coils only, so tune rate/damping to match);
  tyres (7.50R16 or 265/70R16 class: stiffness, pressure); top speed (no electronic limiter, check
  what gearing gives). ABS/TC slip targets like the Defender's.
- Sound: 8 cylinders (V8 firing, cross-plane spacing as far as the synth allows), bigger displacement
  feel, single turbo; keep the synth, just its numbers.
- Checks: headless 0-100 km/h, 80-120, top speed, braking 100-0 against published figures (or
  plausible ranges if none); climbs and crawl at low range on the proving ground; vehicle_test has a
  Land Cruiser block like the Defender's benchmarks; the Defender's numbers unchanged.

### Done
- `vehicles/landcruiser70/vehicle.json`: model geometry kept (3.027 / 1.482 / 0.445); 2200 kg, 60 % front,
  CoG 0.78, drag area 2.0; 1VD-FTV 430 Nm, idle 650, cut 4000, inertia 0.6, curve 0.45 / 0.55 @ 650 /
  0.82 @ 1000 / 1.0 @ 1200-3200 / 0.986 @ 3400 (= 151 kW) / 0.88 @ 3700 (146 kW) / 0.65 @ 4000;
  4.529 / 2.464 / 1.490 / 1.000 / 0.881, R 4.313, diff 3.909, transfer 1.0 / 2.488, auto shifts
  3400 / 1300, shift 0.5 s (a long truck gate, verify); 265 mm tyres; brakes 3400 front (vented
  discs, the front carries ~80 % under hard braking) / 1800 rear drums; lock 31 deg (Toyota's 7.2 m
  turning radius on the model's wheelbase and track); no limiter (300 km/h, gearing and drag stop it).
- Leaf rear on the coil model: one ride frequency for both axles (1.4 Hz, damping 0.4), so the leaves'
  extra rate goes in as roll stiffness: rear 22000 Nm/rad (~40 kN/m more per side x 1 m spacing / 2),
  front bar 12000. Heavier axles (200 kg).
- Sound: 8 cylinders, strike levels by bank for the 1-8-4-3-6-5-7-2 order (L R R L R L L R), block
  40 Hz, pipe 80 Hz (longer ute exhaust), silencer 180, rumble 0.7, single VNT turbo from 1100 rpm.
  The synth fires evenly, which a cross-plane V8 does at the crank; the per-bank burble is only the
  strike pattern and the rumble (a bit of energy at half order, ~4-5 % in the pull). Renders: idle
  peak 44 Hz (4th order of 650 rpm), 228 Hz at 3400.
- vehicle_test LC79 block (Defender output byte-identical): measured vs source

  | check | sim | source |
  |---|---|---|
  | 0-100 km/h | 12.3 s | 13.37 (The Auto) / 14.5 (EFTM) VBox; check 10.9-15 |
  | top speed, 5th | 165 km/h @ 3425 rpm | 160 (Toyota); on a 5 km strip off the map |
  | 100-0, ABS, dirt mu 0.75 | 51.8 m | none published; check 48-62 m |
  | 15 deg rock, low range, 12 s | 18.2 m | climbs |
  | manual low first up 15 deg | 14.7 km/h | 15.2 at the cut (44:1) |

  Also measured (scratch harness): ride height 1.200, front share 0.600, roll 6.3 deg/g at 0.31 g
  (Defender 8.9), full-lock body-centre circle 11.9 m = 7.19 m outer front wheel radius (Toyota 7.2).
- **Gaps:** the model's 0.445 m tyres vs the real 265/70R16's 0.389 make the overall gearing 14 % tall
  (160 km/h at 3330 rpm instead of ~3810; low first crawls faster). 0-100 was 1-2 s quick; turbo lag
  (engine.boostTorque 0.45, full boost from 1200 rpm, the sound's spool times) brought 12.3 s to 13.0 s;
  no drivetrain losses yet. The Defender has boostTorque 0 so far (its benchmarks unchanged). The
  table predates the part-time box: in 2H the numbers are 0-100 13.6 s (rock as tarmac), 100-0 50.3 m,
  top speed 164 km/h, 15 deg climb in 4L 19.5 m (see Drivetrain types). Separate front/rear ride rates
  need a per-axle frequency.
  Tacho range and redline are still the Defender's (step 3 of the vehicle definitions).

### Sources
- Toyota South Africa, *Land Cruiser 79 Single Cab specifications* (issued 2025-03-14,
  https://cms.motuscorp.co.za/api/assets/toyota/c9b81a70-4d65-4351-b598-1e5e9d1428c2), column
  "LC79 4.5 V8 S/C": kerb 2200 kg (with load box), GVM 3300; wheelbase 3180, tread 1555 / 1460 mm;
  1VD-FTV 4461 cc, 16.8:1, 151 kW @ 3400, 430 Nm @ 1200-3200; 5-speed 4.529 / 2.464 / 1.490 / 1.000 /
  0.881, reverse 4.313, diff 3.909; 265/70R16; ventilated front discs, rear drums, ABS, no TRC;
  coil front, leaf rear, front stabiliser only; turning circle 7.2 m (tyres, radius); top speed
  160 km/h; approach / departure 33 / 27 deg.
- Wikipedia, *Toyota VD engine*: single turbo 150 kW @ 3400, 430 Nm @ 1200-3200 (151 on Toyota's sheet).
- 0-100 km/h (Toyota publishes none): The Auto (theauto.page, 2024 LC76 2.8 road test) 13.37 s VBox for a
  V8 five-speed manual; EFTM (2024 LC70 Workmate 2.8 test) 14.5 s for its last V8 single cab.
- (verify), not found published: transfer high/low 1.000 / 2.488 (the 70 series' figure from enthusiast
  sources), weight split, CoG, drag area, idle 650 / cut 4000 rpm, the curve outside 1200-3400 rpm,
  engine inertia, brake torques, suspension rates, axle mass, tyre stiffness and pressure.

## Drivetrain types: part-time 4WD and axle lockers ✅ (2026-10-12, branch time-of-day)
User: "adjust the cruiser's 4WD system to be accurate".

### What the real LC79 4.5 V8 single cab (SA) has
- **Part-time 4WD**, transfer lever 2H / 4H / 4L ("4WD Selector: Standard Lever", "Transfer Case" fitted,
  Toyota SA spec sheet). 2H <-> 4H on the move: a 79 fleet guide says up to 100 km/h (80 on dirt is
  safer) with the hubs locked; with the hubs on AUTO, the sun-visor label says under 8 km/h or stopped.
  4L: stop first (both sources); from 4L back out through 4H.
- **Free-wheel hubs**: fitted (spec sheet); auto-locking (AUTO / LOCK) on the V8 since the 2014 update
  (Motoring, Wheels24; Australia from 2018, the fleet guide).
- **Diff locks front and rear**, electric, on every SA single cab including the V8 (spec sheet, "Differential
  Lock: Front and Rear"). Rules from 70-series operating guides (owner-written, not Toyota text): in L4
  only, rear first, the front only with the rear ("you cannot engage the front locker only"), stopped,
  keep under 8 km/h. ABS works in H2 and H4 "except when differential locks are engaged" (Drive.com.au
  on the 70's ABS update).
- **Aids**: ABS only. BA, EBD, HAC, TRC/A-TRC, VSC and DAC are fitted to the 2.8 GD-6 single cabs and not
  the V8 (spec sheet). The parking brake is a drum behind the transfer, like the Defender's (not checked
  in a source; the handbrake row is unchanged).

### Done
- Vehicle file: `drivetrain` { `type` "permanent" | "partTime", `frontLocker`, `rearLocker` (fitted) },
  and `aids.abs` / `aids.tractionControl` "on" | "off" | "none" (fitted and on at the start / fitted,
  starts off / not fitted). Bad values warned and ignored; the writer puts `drivetrain` after
  `transmission` and the two switches first in `aids`; file == defaults test covers them. Defender:
  permanent, no lockers, both aids on. LC79: partTime, both lockers, ABS on, TC none.
- Solver (`drivetrain()` in sim.cpp): 2H puts the clutch row on the rear wheels only (front axle free;
  ponytail: hubs treated as locked, the front diff/shafts' drag ignored). 4H/4L is the existing centre
  lock row (front prop = rear prop, no centre diff). Lockers are unbounded rows left = right on an axle.
  Either locker switches ABS and TC off (status shows them off). Unfitted aids can't be toggled on.
  Driver switches reset to the vehicle's defaults (2H/centre open, high, lockers off, aids as fitted)
  when the drivetrain or aids config changes (vehicle switch, Apply), not on other param edits.
- Shift rules (approximated): part-time L only under 2 km/h ("stopped"), 2H/4H -> 4L, 4L -> 4H; C is
  2H <-> 4H under 100 km/h and not in 4L; lockers engage under 8 km/h in low range, front only with the
  rear locked; releasing the rear releases both; leaving low releases both. Permanent 4WD keeps
  today's free L and C.
- Keys: C centre lock / 2H-4H, L range, X rear locker, Z front locker; gamepad d-pad up / down for the
  lockers. Dashboard: a 2H/4H/4L lamp replaces DIFF LOCK on part-time trucks, a DIFF LOCK / REAR LOCK /
  F+R LOCK lamp replaces LOW where lockers are fitted, no TC lamp where none is fitted. HUD line shows
  "4L  diff locks F+R" and "ABS off / TC none"; help line and controls page updated; params panel has the
  drivetrain combo and locker checkboxes under transmission, abs/tractionControl combos under aids.
  `OFFROAD_EVENTS` t:l / t:c / t:x / t:z press those keys for measuring runs (checked: screenshot in 4L
  with both lockers shows the lamps and the HUD line).
- vehicle_test (Defender output byte-identical; LC79 block changed):

  | check | LC79 |
  |---|---|
  | 2H, left rear on ice, 10 deg, manual high first, 5 s | rolls back 11.2 m, icy wheel at 23.8 m/s |
  | 4H, same | climbs 8.4 m |
  | full lock on rock at 5 km/h, mean tyre scrub | 4H 0.096 m/s, 2H 0.012 (8x: wind-up) |
  | twister, 4L, open diffs, diagonal pair on ice, no TC | stuck at z -200.6 |
  | twister, 4L, rear + front lockers | across, z -164.9 (Defender with TC: -162.2) |
  | refused: front locker alone, rear locker in 2H, leaving 4L at 14.7 km/h, TC on (not fitted) | yes |
  | 0-100 km/h, 2H, rock as tarmac | 13.6 s (was 13.0 in permanent 4WD on dirt) |
  | 100-0 km/h, ABS, dirt | 50.3 m (was 54.7; run-up on rock, braking spot differs) |
  | top speed (launch in 4H, 2H from 80 km/h) | 164 km/h |
  | 15 deg rock climb, 4L, 12 s | 19.5 m |

### Gaps
- The proving ground's twister is built to the Defender's 2.79 m wheelbase: the LC79 (3.03 m) lifts two
  wheels on it but rolls across on open diffs, so ice on the diagonal pair stands in for the hang-up.
- Flat out from rest in 2H on dirt (and even rock) the light rear axle (40 %) spins a wheel through its
  open diff and doesn't recover (Magic Formula past peak), slewing the truck; the 0-100 run uses rock and
  the top-speed run launches in 4H. A real driver feathers it; the tyre curve past peak may be too steep.
- Shift rules are thresholds, not mechanics: no synchro/dog-clutch timing, no wind-up preventing the
  4H -> 2H shift on grip (real levers stick until you reverse a little), auto hubs not modelled (always
  locked), no 8 km/h cap while locked. Locker engagement rules come from owner guides, not Toyota's
  manual (not found online); "leaving low releases the lockers" is assumed.
- Wind-up shows as tyre scrub only; no driveline compliance or stored torque, and nothing breaks.

### Sources
- Toyota South Africa, *Land Cruiser 79 Single Cab specifications* (2025-03-14),
  https://cms.motuscorp.co.za/api/assets/toyota/c9b81a70-4d65-4351-b598-1e5e9d1428c2: Transfer Case, Free
  Wheel Hub fitted; Differential Lock Front and Rear (all single cabs); 4WD Selector Standard Lever; ABS on
  all; BA, EBD, HAC, A-TRC, VSC, DAC on the 2.8 GD-6 only.
- Motoring (IOL), *Toyota updates 70 Series workhorses* (2014), https://m.motoring.co.za/motoring/cars/toyota-updates-70-series-workhorses-1781340,
  and Wheels24 (2014-11-17), https://www.wheels24.co.za/NewModels/Toyota-SA-upgrades-Land-Cruiser-70-range-20141117:
  V8 single cabs gained auto-locking hubs. TopAuto, https://topauto.co.za/?p=97697: selectable 4x4 and
  front and rear diff locks on all versions.
- Adventure 4WD, *A basic guide to 4WD for fleet users of Toyota Hilux and 79 Land Cruiser*,
  https://adventure4wd.com.au/uncategorized/a-basic-guide-to-4wd-and-tyre-use-for-fleet-users-of-commercial-toyota-hilux-and-79-lc/:
  AUTO/LOCK hubs (2018 on in AU), high-range shifts on the move up to 100 km/h, stop for low.
- 4x4 Community (SA forum), *Land Cruiser 79 2H to 4H shift*, https://www.4x4community.co.za/forum/showthread.php/341525-Land-Cruiser-79-2H-to-4H-shift:
  sun-visor label, hubs on AUTO: under 8 km/h or stop for 2H -> 4H.
- IH8MUD, *70 Series 4x4 operation*, https://forum.ih8mud.com/threads/70-series-4x4-operation-hubs-buttons-switches-etc.1051921/:
  lockers in L4, stopped, rear first, never the front alone, under 8 km/h.
- Drive.com.au, *Toyota LandCruiser 70 Series update adds ABS*, https://www.drive.com.au/news/toyota-landcruiser-70-series-update-brings-safety-equipment/
  (via search snippet; the page refused the fetch): ABS works in H2 and H4 except with the diff locks engaged.

### The plan as it was
User: "adjust the cruiser's 4WD system to be accurate". Today every vehicle is the Defender's
permanent 4WD (open centre diff, C locks it), open axle diffs, ABS and TC on by default.
- **Vehicle file** gets `drivetrain`: `type` "permanent" (Defender) or "partTime" (LC79), `frontLocker`
  / `rearLocker` (fitted or not), and the aids' defaults and availability (`abs`, `tractionControl`:
  fitted / on by default). The Defender keeps exactly today's behaviour (its tests unchanged).
- **Part-time (LC79):** 2H drives the rear axle only (front axle free; ponytail: hubs treated as
  locked, drag ignored), 4H locks front and rear together (no centre diff: wind-up and scrub on grip
  come out of the solver), 4L the same in low range. Shifts as Toyota allows (2H<->4H on the move
  at low speed, 4L stopped or crawling).
- **Lockers:** axle diff rows that tie the left and right wheels of an axle (like the centre lock ties
  the axles). Toyota's rules (research the LC79 manual): rear first, front only with rear, 4L only for
  the front, and what they switch off (ABS, traction control). Defender: none fitted.
- **Aids:** what the SA LC79 V8 single cab actually has (ABS/EBD/BA; check for VSC/A-TRC on the current
  SA spec sheet). Unfitted aids can't be switched on.
- **Controls and display:** C cycles 2H/4H on a part-time truck (centre lock on a permanent one), L low
  range as now, X rear locker, Z front locker; the dashboard shows 2H/4H/4L and the locker lamps;
  the help line, controls page and gamepad mapping follow; the params panel shows the new fields.
- **Checks:** vehicle_test: LC79 in 2H spins a rear wheel on ice where 4H moves; lockers take a
  diagonally-unloaded LC79 across the proving-ground twister without TC; 4H on high grip shows
  wind-up (tyre scrub) in a tight turn; Defender numbers unchanged.

## Tyre model: wheelspin that never recovers ✅ (2026-10-12, branch tyre-model)
Found while doing the LC79's 2H: a full-throttle launch in 2H spins one rear wheel through the open
diff and it never hooks up again; the truck slews sideways, on dirt and even on rock. Some of that is
real (40 % on the rear of an empty bakkie, open diff, 430 Nm), but a real truck spinning a wheel
still pushes forward and settles when the driver eases off; here it doesn't.
- **Diagnose first, with numbers:** record the launch (F2-style CSV from a headless run: slip ratio,
  slip angle, Fx/Fy, load, wheel speed per wheel) and compare with the Magic Formula curves in use
  (bx/cx/by/cy, maxSlip, the combined-slip treatment, relaxation length, low-speed damping). Likely
  suspects: grip falls off too steeply past the peak (Cx too high / no flat tail), combined slip
  that kills lateral grip completely at high slip ratio (so the axle steps out), the open diff
  feeding the unloaded wheel, a feedback loop between relaxation length and the spinning wheel, or
  engine inertia/ TC interplay. Find the real cause; don't just detune.
- **Fix at the root**, keeping published-tyre-like behaviour: peak friction around 8-12 % slip, a
  gentle drop to ~70-80 % of peak at full spin on dirt/tarmac (less drop in mud/sand where the curve
  is flatter), lateral grip falling with longitudinal slip but not to nothing.
- **Checks:** both trucks: a 2H (LC79) and permanent-4WD (Defender) full-throttle launch goes forward
  with some wheelspin and straightens up; easing off after a spin recovers grip; every existing
  vehicle_test benchmark stays in its window (0-100, braking, climbs, twister, proving ground), and say
  which numbers moved and why. The 0-100 and braking tests can go back to dirt for the LC79 if it now
  launches there.

### Diagnosis (headless, per wheel per ms: load, slip, Fx/Fy, wheel speed, u/v, aids)
A scratch main that includes sim.cpp, LC79 in 2H, flat out from rest on dirt (mu 0.75), at the
0-100 spot (0, -240) and at the top-speed strip's start (0, -246, heading 180), plus 24 launches (3
spots x 8 headings, 6 s each) for statistics.
- **The wheelspin is mostly real.** Rear loads under power ~4.8-5.0 kN a wheel, so ~3.7 kN of grip
  each. Engine at the wheels: 1st 17.1 kN (boosted; ~9.4 kN on the way up the turbo), 2nd 9.3 kN,
  3rd 5.6 kN for the axle. 1st and 2nd out-pull the rear tyres, 3rd doesn't. The open diff gives both
  rears the same torque, so once one spins the other gets only what the spinner resists (RR at
  kappa 0.04 pushing the same ~2.3 kN as RL at kappa 1). The spinner sits on the limiter until the
  box upshifts on road speed (32 and 59 km/h): spinning 4.75 s of the first 6 s on average. Lifting
  off hooks it up again in under 0.5 s (kappa 1.0 -> 0.01). No TC on the V8; ABS idle (both flags 0
  throughout).
- **The slew is real physics with a weak tyre.** At the strip both rears spin together in 1st (0.8-2.9
  s, true slip 2-3); their lateral force falls to 60-120 N at 1-2 deg slip angle (~2% of load) while
  the fronts hold 200-500 N at 0.3 deg. The truck stands on a ~2 deg cross-slope there (the four Fy
  sum to ~700 N = m g sin 1.9 deg), so the rear slides downhill: yaw rate 0.2 -> 8 deg/s until one rear
  hooks up at 2.9 s with a 4 kN lateral kick. Heading ends 8 deg off; off the 20 m strip by 85 m.
  Lateral grip that small is right for a sliding tyre: the relaxation clamp keeps (u, v) along the
  slip velocity (vsx, -vy), so force opposes the sliding direction, and published combined-slip MF
  (Gyk ~ 0.04 at kappa 1) agrees. Not a relaxation-length feedback loop either: u just parks at
  sigma x maxSlip.
- **What is wrong with the tyre:**
  1. *Longitudinal curve too steep and peaking late*: bx 10, cx 1.65 peaks at 14% slip and gives 65.5%
     of peak at the maxSlip clamp (52% asymptote), against ~8-12% and ~70-80% for published tyres. A
     spinning rear pushes 2.3-2.5 kN instead of ~2.8, so the spin phase drags on and pushes less.
  2. *Low-speed damping on the wrong speed*: the crawl damper acted on the slip speed vsx, not on the
     carcass deflection rate. Below 2 m/s a tyre sliding at 3 m/s got ~+7 kN of "damping", clipped to
     the friction circle: 100% of peak along x instead of the curve (1.0 s: RL 4.2 kN at 5.6 kN load =
     the full 0.75 while at kappa 1), and the clip squeezed its lateral force with it. The same free
     grip helped every crawl that slips (rock and sand climbs).
  3. *One drop for every surface*: mud and sand lose as much past the peak as rock.
- Defender (permanent 4WD, 2.4 diesel): torque split four ways never beats the grip on dirt; peak rear
  slip 0.42 with TC off, heading within 2.6 deg in all 24 launches.

### Fix
- **Curve:** bx 17, cx 1.5 in both vehicle files (same tyre family): peak at 10.2% slip, 77% of peak at
  the clamp (kappa 1), 71% asymptote. Was 14%, 65.5%, 52%. Lateral (by 12, cy 1.3) unchanged.
- **Per-surface drop** (`SurfaceInfo::drop`, the share of the curve's fall past its peak): rock and dirt
  1, gravel 0.6, mud and sand 0.3, so at full spin they keep 86% and 93% of peak (loose ground
  ploughs a wedge instead of polishing). Guesses, under the table's existing "verify" ponytail.
- **Crawl damper on the deflection rate** (u, v change per step, after the clamp) instead of slip
  speed: identical for a parked truck (no decay at rest), nothing for a tread sliding at the clamp.
- **ABS slip 0.1 -> 0.07**: 0.1 now sits exactly on the peak and gave 0.801 g (window < 0.80); 0.07
  keeps ABS at 96% of peak, as 0.1 was on the old curve.
- **Tests:** 2H launch on dirt, hands off, for both trucks (Defender with TC off): km/h after 6 s,
  heading change, rear slip after a 1 s lift. The LC79 top-speed run launches in 2H on the dirt strip
  with a driver holding its centre line (gain eased off with speed); with the old tyres the same
  driver loses it off the strip. 0-100 and the 100-0 run-up stay on rock: the published runs were on
  tarmac, and on dirt the 2H truck is traction-limited and reaches ~96 km/h at 14 s where the test road
  starts climbing, so it doesn't make 100 inside the map.

### Before / after
Launches, LC79 2H on dirt, 24 runs of 6 s: spinning 4.75 -> 4.63 s; heading change mean 5.6 -> 3.9 deg,
worst 16.6 -> 11.4; speed at 6 s 34.0 -> 38.4 km/h. Strip start, 10 s hands off: heading 8.6 -> 4.9
deg. Defender: unchanged (58.4 -> 58.7 km/h, worst 2.6 -> 2.4 deg).

| vehicle_test | before | after | why |
|---|---|---|---|
| Defender 0-100 (s, 15.8 +- 2) | 17.62 | 17.55 | curve; it never spins on dirt |
| 80-0 ABS (g, 0.65-0.80) | 0.781 | 0.782 | absSlip moved with the peak |
| 80-0 locked (g) | 0.565 | 0.650 | sliding grip 65% -> 77% of peak (published: 70-80%) |
| 15 deg rock climb (m) | 13.42 | 13.17 | curve -0.65 (less grip at 15-30% slip), damper +0.4 |
| 15 deg mud climb (m, < 1) | 0.26 | -0.05 | the damper's free grip at crawl gone |
| sand climb 2.4 / 1.2 bar (m) | 2.79 / 7.31 | 2.43 / 6.34 | damper -2.4 m aired; flatter sand curve +1.4 m |
| LC79 0-100 on rock (s, 10.9-15) | 13.56 | 12.65 | 2H wheelspin in 1st/2nd pushes 77% not 65% |
| LC79 100-0 ABS (m, 48-62) | 50.3 | 51.2 | ABS at 96% of peak, as before, on a new curve |
| LC79 4L rock climb (m, > 10) | 19.5 | 16.8 | curve -0.9, damper -1.8 |
| LC79 4H ice climb (m, > 3) | 8.37 | 8.08 | curve +0.9, damper -1.2 |
| LC79 top speed (km/h, 160 +- 10) | 164.2 (4H launch) | 164.0 (2H launch) | |
| LC79 2H launch / Defender launch | - | 43.8 km/h, 2.9 deg / 59.2 km/h | new |
| RTI at 3 km/h | 509.8 | 498.1 | crawl damper |
Everything else within 1%.

### Gaps
- Flat out in 1st and 2nd in 2H on dirt, the V8 still spins a rear wheel until the box upshifts on
  road speed (32, 59 km/h): real, given its torque, but a driver of the real manual would short-shift
  or feather it. ponytail candidates: shift on driveline speed, or a throttle-feathering driver aid.
- Hands off, the heading still drifts a few degrees while both rears spin: no steering compliance or
  caster, so the front wheels don't self-steer into the slide as a real truck's do.
- No E term, no load sensitivity of mu, drop per surface guessed; true slip beyond maxSlip (1) is never
  seen, so the 71% asymptote is unused. LC79 0-100 on rock is now 0.75 s quicker than the quickest
  test (no drivetrain losses, already a ponytail).

## Drivetrain losses ✅ (2026-10-12)

`transmission.efficiency` (0.92 for both trucks): gear, bearing and oil friction behind the clutch,
as a share of the torque through it, taken off the engine (last step's clutch torque, 1 ms late). It
costs both ways, pulling or on the overrun. ponytail: one number, not per gear or speed-dependent churn.

The "LC79 too quick" premise was mostly the test route: both 0-100 runs drove north across the
testground's ~1 m terrain waves, which flattered the LC79 (12.65 s) and held the Defender back at a
crest near 95 km/h. They now run on the flat 5 km strip the top-speed run uses, rock standing in for
tarmac. Flat, no losses: Defender 14.9 s, LC79 14.0 s, 164 km/h. With 0.92:

| | before (waves, no losses) | after (flat, 0.92) | real |
|---|---|---|---|
| Defender 0-100 | 17.55 s | 16.13 s | 15.8 s (Land Rover) |
| LC79 0-100 | 12.65 s | 14.71 s | 13.4-14.5 s (VBox) |
| LC79 top speed | 154 km/h (on dirt) | 156.5 km/h | 160 km/h |
| 80-0 ABS (g) | 0.78 | 0.80 | bound raised to mu + 0.06: drivetrain friction adds to engine braking |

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
