# Offroad — engineering notes

The detailed, dated record behind [PLAN.md](PLAN.md): how each part was built, what was measured, what broke and
why, and the gaps each left. PLAN.md is the short version (design, where things stand, what's next); this file
keeps the evidence. It was PLAN.md until 2026-10-17, so its section headings still read as plans in places, and
struck-through items (~~like this~~) are done, kept for the reasoning. Older write-ups are in git history
(`git log -p -- PLAN.md` before 2026-10-17, when this file was PLAN.md).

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
*Defender underside (2026-10-17):* a real 110 chassis instead of the source's slab (tools/add_defender_chassis.py,
binary glb surgery after prepare_defender_model.py; 3208 old triangles dropped, 4552 added). Static on the Body: boxed
rails kicked up over the axles, crossmembers, outriggers, turrets, brackets, engine/gearbox/LT230, fuel tank. Live:
nodes Axle_Front/Axle_Rear drawn on the sim's axle frames (housing tubes, offset Rover/Salisbury diffs, hubs, discs)
and unit-length Coil/Damper/Link_Bar/Radius_Arm/Prop_Shaft meshes stretched each frame between axle and body anchors
(src/chassis.cpp's table = the tool's brackets), so coils compress, links and props follow articulation. Models
without the nodes draw nothing extra. OFFROAD_CAMERA with a negative pitch now looks under the truck (measuring
only). Left: the exhaust clips ~1 cm into the LH rear coil; the rails run inside the tub over the axles (unseen).

## Physics model (the part that matters)

**Timestep.** Fixed 1000 Hz physics, rendering interpolated between the last two states.
Stiff tires and light wheels go unstable at 60 Hz; 1 kHz is standard for vehicle sims and
cheap for one truck. Accumulator loop, at most 50 ms of simulation per frame on hitches.
No render interpolation: at 1 kHz the truck moves ~1 mm between steps.

**Chassis.** One Jolt rigid body. Mass, CoG height and inertia tensor from the reference
truck below. (The ladder-frame twist tried in Chassis flex is gone again.)

### Reference truck: Land Rover Defender 110 Puma (2007–2016, 2.2/2.4 TDCi)

Tunables live in `VehicleParams` (`src/sim.h`), overridden by `vehicles/defender110/vehicle.json`
(hot-reloaded, editable in the Params panel; see Vehicle definitions). ✔ = backed by more than one source,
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
Not yet: the LT230 needing a stop to change range (lockers and part-time 4WD: see Drivetrain types).
*Load stalls (2026-10-15):* dragged under `engine.stallRpm` (Puma and default 350, LC79 400, Corolla
500) with the clutch in, the engine stops like a dry tank ("STALLED - I TO START", `SimStatus::stalled`;
I clears it; under 100 rpm with the clutch out stays a stall too). The rule is in the auto clutch: in
manual, on the throttle, the driver's foot lets the clutch up over 2 s (`kClutchLift`) once the engine is
at idle, whatever the engine does; the old rpm/driveline engagement is the floor. So a gear the truck
can't pull in 2 s stalls it: 3rd from rest (on the flat or up 30°), lugging uphill in top, driving into a
wall, left-foot braking on the throttle. Off the throttle the foot is on the clutch as before (no clutch
pedal, so braking to a stop, the crawl and engine braking can't stall it). The automatic is a torque
converter: unchanged, it slips rather than stall (high 1st against the 30° flank sits at ~670 rpm).
Tests: manual 3rd up the 30° flank stalls, I restarts it to idle; low 1st climbs it (lowest 742 rpm);
2nd on the flat at 30 % pedal pulls off, lugging to ~390 rpm. Moved numbers: manual-under-throttle runs
only, third decimal (the clutch now ramps in over the lift instead of at once), and LC79 runs after them.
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
vehicles/<id>/vehicle.json  # per-vehicle tunables, hot-reloaded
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
- **Against published figures** ✅ (in vehicle_test): 0–100 km/h 16.1 s vs Land Rover's 15.8 s;
  80–0 braking on dirt 0.80 g with ABS, 0.65 g with it off and the wheels locking; full-lock
  circle matches the 12.8 m turning circle geometry; body bounce ~1.17 Hz for 1.3 Hz at 0.5 damping (0.35 until 2026-10-15: it wallowed, roll overshooting 42 % after a turn). Top speed
  runs on a 5 km strip (LC79 156.5 km/h vs 160); for the Defender drag (CdA 1.8) + rolling
  resistance balance 90 kW at ~140 km/h. LC79 figures: see its section.

Plus a sanity rig in-game: record input traces, replay them, diff telemetry after changes.

## M7: vast real-world maps (stages 1-5c built)

Requested: "pretty vast maps", real elevation data, streaming is a must, a proper variable LOD system.

### Decisions
- **Heights come from a function, not a baked grid.** A map is a small Copernicus GLO-30 crop in git
  (~30 m spacing, ~1 MB for 16 km) plus deterministic detail noise for the 1 m bumps. Physics tiles,
  render nodes and scenery all sample `worldHeight(x, z, spacing)` / `worldSurface(x, z)` on worker
  threads; the spacing argument drops octaves shorter than 2 x spacing so far LODs don't alias.
  Surface comes from the DEM slope only, so every LOD agrees with the ground under the tyre.
- **The procedural `testground` stays** and goes through the same tiles and quadtree (one code path).
  Real maps are `assets/maps/<name>/`; the first is Sani Pass, 16 x 16 km.
- **Coordinates:** local metres, +Y up, +Z north, +X west; floats are fine to +/-8 km, a floating
  origin only for bigger maps (stage 7).

### Built (stages 1-5c, 2026-10-12)
- **1, data:** `tools/import_dem.py <name> <lat> <lon> <size_km>` writes `height.r16` + `map.json`
  (32 m grid); `src/world.*` = bicubic DEM + noise; `--map <name>`; Copernicus credit in `CREDITS.md`.
- **2, physics tiles:** 64 m `HeightFieldShape` tiles at 1 m, 5 x 5 ring around a look-ahead point,
  built on the worker pool, added/removed on the main thread; a missing tile under the truck is built
  inline (stall counted in the HUD).
- **3, terrain LOD:** CDLOD-style quadtree (16384 m root, 64 m leaves, 65 x 65 grids + skirts),
  geomorph over the last 30 % of range, LRU node cache, far plane 20 km, fog hides the edge.
  `OFFROAD_STATS=1` prints nodes/stalls/GPU time.
- **4, scenery:** per-64 m-cell hashed placement from `assets/scenery/biome.json`, LOD by projected
  screen size with hysteresis + dithered cross-fade, distance thinning, 8-azimuth impostors,
  instanced draws, a triangle budget with feedback (sqrt step, capped 3 %/frame).
- **5, cascaded shadows:** up to 3 x 2048 cascades (25/120/600 m), fitted to frustum slices,
  texel-snapped, slope-scaled bias; casters by mask. Fixed the "square shadow above the truck".
- **5b/5c, foliage and grass:** leaf-card syringa (7.5k tris), aloes, riparian density, wind, backlight;
  one lighting state (`render.h Lighting`) read by every lit shader; dense clumped grass in 8 m cells
  (`src/grass.*`) whose density also colours the terrain, season from the date, pushed aside by the truck.
  Found on the way: render targets made before a `bgfx::reset` are never written again on Metal
  (shadows were black on Medium/after any resize); targets are recreated after each reset.
- Measuring hooks: `OFFROAD_PRESET`, `_DRIVE`, `_CAMERA`, `_EVENTS`, `_SHOTS`, `_WINDOW`, `_TIME`, `_MONTH`.
- Headline: High valley ~18 ms GPU of 33, Medium ~8 ms, all presets at their cap, 0 spikes after warm-up.

Gaps:
- Scenery: no per-kind instance caps (the triangle budget covers it), no impostor top view, no
  everlastings/proteas (none on Poly Haven), foliage doesn't cast on Medium.
- Grass: LOD switches per whole cell with no cross-fade (blade pop at 12/26 m); grass casts no shadows;
  no flattened tracks (deferred with ruts); the season curve is southern hemisphere for every map; no
  per-map grass tuning in biome.json.
- MSAA capped at 4x until the 8x cost is measured; normals aren't geomorphed (small step past ~200 m).

### Stage 6: the map in play
- Default map becomes `sani`; map select in the ImGui panel; minimap/map overlay with the truck
  position. (Spawn, R and `--map` arrived in stage 1; the title screen already picks map and vehicle.)
- Map built (2026-10-13): `worldMapImage` draws the whole map once at load on the worker pool (hill
  shade from the NW, surface colours, sea tinted by depth, 100 m contours; 2 m on the procedural maps):
  2048² on the cape (one texel per 32 m DEM sample, ~80 ms), 1024² elsewhere (~30 ms); no mips (the
  mip build took 330 ms). Minimap 2.4 km square bottom-right, heading up, N on the rim; Tab (pad
  d-pad left, `OFFROAD_EVENTS` `t:m`) the full map north up with the trail (every 20 m, 10000 points),
  start, truck and a scale bar. No measurable cost (cape Medium 60 fps GPU 8.9 ms, High 30 / 17.0 ms).
  Skipped: zoom/pan, a minimap on/off setting, the proving ground's obstacles (meshes, not heights).
- Map refined (2026-10-13): Tab opens on the whole map; wheel (about the cursor) or +/- zoom down to
  4 km across, drag pans, F re-centres on the truck (pad: triggers zoom, right stick pans, R3 centres;
  pad throttle and camera orbit wait while it is open; keyboard driving carries on). Minimap range
  2.4 / 8 / 25 km / whole map, +/- or pad d-pad right while the map is closed, and Off, in the pause
  menu (`settings.json` "minimap"; `OFFROAD_EVENTS` `t:n0-4`, `t:k<f>` zooms the open map in by f).
  Mips by a plain 2x2 box with a dark rim per level (~10 ms; clamping shows the rim past the edge), so
  the whole-map minimap doesn't sparkle. Trail outlined, a point per 2 px; start is the run's first
  point (honours --spawn). The proving ground's concrete and timber top faces rasterised into the
  image. Dirt by the grass field's season and wetness (straw to green), so the dry proving ground
  reads straw and Sani/the cape stay green. Load 130 ms cape, 175 ms proving; per frame nothing
  measurable (cape Medium 60 fps GPU 8.9 ms, High 30 / 17.1 ms, map open and zooming: no spikes).
  Skipped: sharp close-ups (32 m texels on the cape), the proving boulders, gravel's colour (grey; the
  pad looks cream in the game).
- Place names and fuel (2026-10-13): `tools/import_places.py <map>` asks Overpass once per map (cached in
  `.cache/places/`) and writes `places.json` {name, kind, rank, x, z, ele} in import_dem.py's projection:
  cities/towns, hand-picked suburbs, peaks, capes, bays, islands, passes (KEEP/RENAME per map in the
  tool), then every `amenity=fuel` (brand + name, "Fuel" if neither) for refuelling. Cape 68 names + 460
  pumps, Sani 15 names, no pumps (Himeville, Underberg, Mokhotlong, Thabana Ntlenyana are off the 16 km
  square). `worldLoad` reads it (`worldPlaces()`). Tab map: rank <= 1 on the whole map, 2 under 40 km,
  3 under 20 km; greedy declutter in file order (most important first, a label skipped if its box hits one
  drawn); towns dot + white, peaks triangle + name + height, bays blue, capes/passes yellow dot, islands
  and areas text only; pumps an icon under 17 km across (never decluttered), with names under 4.5 km.
  Minimap: towns/peaks/passes/capes, rank 0 / 1 / 3 at map / 25 km / 8 km, pumps at 8 km and under, text
  upright. "(c) OpenStreetMap contributors" in the Tab map's corner. Cost: none measurable (cape Medium
  60 fps GPU 8.9 ms vs 9.1 without, High 30 / 17.0 ms; map open and zooming: no spikes).
  Skipped: italic for water (one font), bays as areas (the label node or the relation's centre).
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

### Frame spikes and loading (2026-10-14)
`tools/spike_bench.py <binary> n2|chap|tele|load|sani <preset>`: one scripted, unfocused 1080p run
(OFFROAD_STATS), printing when the first live frame landed, fps/GPU, and the SPIKE lines after it split
into driving and the 3 s after a teleport, with the biggest phase of each. Spikes over 1.5 x the period,
so on High (30 capped) only frames over 50 ms count.
- **Scenery colliders** (the 20-47 ms "scenery ... colliders +8" frames while driving and after a
  teleport): each boulder built a convex hull from its model's vertices, ~2-3 ms each. Now one hull per
  point set, cached in sim.cpp, under a per-rock `ScaledShape`: ~20 us a collider, the cap went 8 -> 32 a
  frame. vehicle_test drives over a 10 cm and into a 1.5 m boulder of the same points.
- **Scenery draw lists** were made and freed every frame (a few MB): now and then the free cost a
  15-45 ms "scenery" frame with nothing streaming. Kept between frames.
- **Loading**, cape 7.7 s -> 1.9-2.5 s to the first live frame (Sani 5.5-5.8 -> 1.1-1.6 s):
  - the Defender's 46 images decoded one after another (2.7 s, on the main thread after everything
    else): `modelLoad` decodes a model's images on up to 6 threads; the truck, the ground textures, the
    sound device (~0.4 s) and then the scenery kinds (one thread each, joined in file order: the order
    salts the placement hash) load beside the map. bgfx's create calls take its resource lock, so worker
    threads make the textures and buffers directly.
  - the camera eased in from the map's centre during loading, so the loading screen streamed terrain
    and grass under a camera flying 7 km across the map: it now sits behind the truck from frame one.
  - behind the loading screen the scenery and grass stream without their per-frame caps; scenery's
    pending also counts the ring not yet queued and near cells without colliders (the old count let the
    game start with colliders still missing), and the terrain's counts before the frame's uploads (it read
    0 while the quadtree still had levels to split: a coarse road in the first second).
  - the DEM's flow order is a counting sort on the raw samples (a comparison sort was ~0.3 s).
  - the bar's shares follow the new times (map 35 %, ground 50, scenery 70, terrain 80, streaming).
- **Numbers** (Medium unless noted; base = main 2d51e51 with the load log; interleaved runs, the machine
  noisier in the second pair):

  | Run | base spikes (worst) | new spikes (worst) | base first frame | new first frame |
  |---|---|---|---|---|
  | N2 60 s | 27 / 28 / 44 (52) | 6 / 11 / 29 (50) | 7.5-7.7 s | 1.9-2.5 s |
  | Chapman's 45 s | 34 / 47 / 48 (57) | 12 / 26 / 32 (54) | 8.0-8.2 s | 1.8-2.6 s |
  | N2 + 2 teleports: driving | 5 / 35 / 51 (63) | 1 / 25 / 26 (50) | 7.7-7.8 s | 1.7-2.4 s |
  | ... 3 s after the teleports | 10 / 21 / 27 (64) | 0 / 0 / 4 (33) | | |
  | High N2 / Chapman's / teleports | 0 / 0 / 5 (58) | 0-1 / 0 / 0-1 (61) | 9.6-11.4 s | 1.7-3.3 s |

  Spikes by phase, base: scenery 4-41 a run, bgfx the rest; new: scenery 0-2, bgfx the rest. Averages
  unchanged (N2 59.4-60 fps, GPU 10.8-11.1 ms; High 30 capped, 19-21 ms).
- **Left:**
  - "bgfx" spikes, now nearly all of them: ~33 ms frames (one missed vsync, a few 40-50) where
    `bgfx::frame` waits while the GPU frame was 10-13 ms (median 11.8): the drawable wait, not a GPU
    overrun; how many varies with the machine's load (6-29 a minute on the N2, the base build 8-42 alongside).
    Chapman's adds real GPU overruns (15-20 ms frames looking along the coast). Metal fills no per-view
    GPU times in bgfx, so the next step there is Instruments (or bgfx on a render thread so `frame` stops
    serialising encode + present on the main thread).
  - once only, the first run after a cold boot/build: a 0.4 s pipeline stall behind the loading screen,
    ~4 s at 30 fps with the GPU at 28 ms, and a 1.0 s `nextDrawable` timeout (shader cache and/or GPU clocks
    ramping). Not reproduced warm; prewarming every program x state behind the loading screen would hide it.
  - whole-frame slowdowns where every phase takes 2-4x (a busy machine), seen in both builds.
  - the scenery visit loop is a steady ~2-5 ms on Medium, ~8 ms on High (every instance in the far ring
    every frame); a per-cell LOD summary if High's 33 ms gets tight.
  - loading is now CPU bound (12 threads busy for ~1 s): the map's 0.5 s (roads 0.1, the rest DEM
    derivatives and JSON) is next if it matters.
- **Title screen** (the user: the clouds take a few seconds and it jitters; OFFROAD_STATS logs the title's
  first frame, when the clouds come up, a line a second and SPIKE lines with phases):
  - the jitter: the menu's 60 fps sleep ran 1/60 s from each frame's start in 1 ms sleeps, so every frame
    was 17.2-17.9 ms, 58 fps on the 60 Hz screen (a frame shown twice every half second, smooth-drifting
    clouds make it plain). Metal's vsync doesn't hold the loop back (~350 fps without the sleep), so the
    sleep stays but on a deadline, as the drive loop's cap: 60 frames every second, worst 17.1-17.3 ms.
  - with every core busy (12 `yes`, as a build) the clouds' generator (every core, same priority) left
    the main thread unscheduled for one 47-89 ms frame a run; at macOS's utility QoS, 19-29 ms.
  - the clouds came up 0.35-0.55 s after the first frame (0.55-0.8 s after launch) quiet, later loaded:
    now cached (graphics 3), there from the first frame.
  - the window sat blank for the sky's tables (skyAtmosphere, ~0.14 s), and the title's first frame was
    ~24 ms (the window's first events, the pipelines built). A splash at process start only (main.cpp,
    uiLoading with no map): dark from the window's first frames (~0.06 s), the name and a bar if the clouds
    are being made or it runs past 0.5 s, and frames of the title's own sky and clouds behind it so their
    pipelines are built there. After a build that changes the shaders, the first run stalled 2.3 s on its
    first cloud frames (Metal compiling); that now lands behind the splash too.
  - numbers (High, 1080p unfocused, 3 runs each; before = main f1334c1, frame gaps from the first title frame):

    | | splash | title's first frame | clouds | title 0-10 s |
    |---|---|---|---|---|
    | before, no cache | none (blank to 0.20 s) | 0.19-0.20 s | pop in at 0.55-0.56 s | 58 fps, 17.2-17.9 ms, first 24-30 ms |
    | before, 12 cores busy | none | 0.24-0.26 s | 0.76-0.79 s | one 47-89 ms frame a run |
    | no cache | 0.05 s, named | 0.58-0.62 s | fade in from there | 60 fps, worst 17.1-17.3 ms, no spikes |
    | cached | 0.06 s, dark only | 0.28 s | from the first frame | 60 fps, worst 17.1-17.4 ms, no spikes |
    | no cache, 12 cores busy | 0.07 s | 0.75-0.76 s | fade in | worst 17.4-19.4 ms, no spikes |
- **Cinematic title** (done 2026-10-14; the user: "do the cliché chappies thing"). `title.cpp`; main.cpp runs it
  in the drive loop with the director's camera, no HUD or debug text, and the title menu (to the left) instead
  of the dashboard.
  - The cape loads behind the splash's name and bar ("OFFROAD", not "Loading Cape Peninsula"): first
    cinematic frame 2.2-2.9 s after launch (Medium/High, clouds cached), out of black over 0.8 s.
  - The stretch: Chapman's Peak Drive from the edge through the Hout Bay viewpoint (25977,-45), on through
    nodes where one more piece of it carries on (stops at the oneway ramps and the gallery, a tunnel), cut to
    the longest run without 15 % in 20 m (the cliff section's fills, roads stage 2's gap) less 30 m each end.
  - Golden hour: the sun 5 degrees up today (titleSkyTime, ~25 min before sunset; ~17:30 in October).
    Clouds the map's, the player's preset, headlights off.
  - The driver: course.cpp's pure pursuit on the left lane (1.75 m off the centreline), lookahead 5 + 0.5 v,
    55 km/h cruise slowed to 2.5 m/s^2 sideways in the bends and braking for them at 2; ~45 km/h on average.
    It follows Chappies' curves as it is (no fix needed): vehicle_test drives each vehicle 45 s, 450-560 m,
    the segment's own trouble checks never firing. Segments alternate direction, start somewhere new, run
    50 s or to 80 m from the end, and fade out (0.6 s) early if the car is under 1.5 m/s for 3 s, 4 m off its
    lane or past 53 degrees of roll; black 0.8 s while the next one settles. Vehicles take turns (Defender,
    LC79, Corolla); their models load with the map (spares, swapped by pointer), uiLoadVehicle ~0.5 ms.
  - The director (reworked 2026-10-16, the user: "more static shots, less wide shots, less tracking shots. Use
    short fast cuts strategically"): cameras on sticks down the road that the car drives into, through and out
    of, held 3-6 s, cut as the car's centre reaches 85 % of the way to the frame's edge (on the action, not after
    it's gone). Holds: verge (2.2-3.2 s up the road, 0.9-1.7 m, off the kerb or across, the sea side, 22-32 deg,
    locked or a 15-30 % pan), low (0.4 m up on the tarmac 0.6 m from the flank, 24-30 deg), long lens (100-180 m
    out, the sea side if any, a 6-8 m frame, 3 s, panning), away (on the verge it's just passing, the car pulling off, cut at
    70 m). One wide a run, the opener (120-220 m out, a 25-35 m frame: the car small on the cliffs, 4.5-5.5 s). Bursts
    of 3-4 shots, 0.5-1.2 s each: grille or wheel (on the car, the kerb-side tyre from ahead), the other or the
    flank (1.6 m off the side as it draws level), then the quarter (low behind it, going); due 10 s after the last
    with a bend 1-3 s ahead (target under 3/4 cruise), or 20 s after it anyway, cutting a hold short from 2.5 s.
    No two alike in a row (low/grille, away/quarter, long lens/wide are alike). The car's path ahead is predicted
    at 1.5 m/s^2 up and 2 down from its speed, each framing tried every 0.2-0.5 s of it: a clear view (the ground,
    the sea, buildings, anything under 1.5 m off the road's clear 3 m and water: shrubs), the car within 90 % of
    the frame through the shot's window; 6 tries a kind, the high chase only if nothing fits. Blocked 0.2 s, cut.
    The car's height and heading smoothed (0.15 / 0.3 s). OFFROAD_STATS logs each cut.
  - Menu: Drive with the cape picked starts at once from the loaded world (the vehicle swapped, the spawn,
    a full tank, the clock and camera back); another map tears down and loads. Main menu from a cape drive
    returns to the cinematic in place; from another map, a reload. `OFFROAD_EVENTS` `t:g` works over it.
  - Sound: the engine at half level x 10 m / the camera's distance (no positional audio here: mono synth).
  - Measured in passing (one run each, with screenshots): Medium 60 fps, GPU 11-12 ms; High 30 capped,
    GPU 15-21 ms; no SPIKE lines but the screenshots' own (~75 ms), none on cuts, swaps or the round trips.
  - Gaps: the view check counts trees as shrubs (under 1.5 m) away from the road: a long shot over the land
    could look through a milkwood. Scenery and terrain LOD still assume 60 degrees, so the long lens and the
    grille's telephoto (4-7 deg) show the far LODs magnified (soft slopes, the road faint). The long lens rarely finds the sea from Chappies' inland stretches, so it mostly
    looks across a hillside, level or up. The frame check assumes 16:9. The cliff section (OSM vs DEM)
    and the gallery aren't driven. No 5-minute soak or Medium/High frame-time study yet (the user's call:
    later), no positional sound or ambience, one location (the N1 and Sani later, as sketched).

## Proving ground map (stations 1-9 built)

Requested: "a contrived obstacle course ... the classic axle twister tests etc." `--map proving`, keys
1-9 drop the truck at a station, R back to the start.
- Procedural flat gravel plus **obstacles as static meshes** from `assets/maps/proving/obstacles.json`
  (a 1 m heightfield can't do steps or sharp crests): generic concrete decks (profile of [angle, run]
  segments, bank, twister pattern), boxes, logs, hand-placed boulders; troughs and V ditches carved.
- Stations: 1 axle twister (gentle/severe), 2 RTI ramp, 3 side slope 20-35 deg, 4 climbs 20-45 deg and a
  long descent, 5 breakover/approach/departure crests and ditches, 6 steps 200-500 mm and logs, 7 rock
  garden, 8 V-gully, 9 mud and sand troughs.
- Headline: RTI ~500 at 3 km/h (published 110 figures are high 400s); severe twister needs TC or
  lockers; with the vehicle body shapes, crests 20 deg clear, 30 grounds.
- 2026-10-24: the map is 8192 m (proving and elk), its edge wall 100 m in as on a real map. A `hill` terrain
  feature (cosine bell, radius 300, 80 m high at (0, 550), 23 deg at its steepest: the 110 in low range drives
  up the fall line in 3rd, if no tree is in the way) and a river: `water.json` in a real map's format, loaded and carved like one
  (loadWater reads worldDemHeight; worldHeight carves the procedural ground). 30 m wide, 2 m deep, north-south at
  x ~-300; level -1.3 m. Its ford at z -283 is a concrete drift deck 0.4 m under the water, ramps 10-13 deg over the
  1:1 banks; `tools/proving_river.py` writes water.json and prints the deck from the replicated heights.

Gaps:
- Station 10 (see-saw, tilting platform, timed lap of all stations via `course.cpp` gates) not started.
- The twister is sized for the Defender's 2.79 m wheelbase: the LC79 (3.03 m) rolls across on open diffs,
  so its test puts ice on the diagonal pair instead.
- The axle housing box is fatter than a real tube and touches the RTI ramp edge just after the score.
- The handbrake (4 x 700 Nm) can't hold 30 deg, so the hill start is on the 20 deg ramp.
- The river's carve has one depth along its length (only roads are exempt), so the ford is a deck, not a gravel
  shallows; the HUD's water depth reads the ground under the deck, not the deck.

### Elk test map (`--map elk`, ISO 3888-2)

Same machinery (any `assets/maps/<name>/obstacles.json` is a proving-style map): a 14 m tarmac strip on
flat gravel, 250 m run-up, the three cone lanes sized for the loaded truck's body width, 100 m run-out.
Cones are loose 1 kg Jolt bodies (`simAddCone`, own layer: body and axles knock them, tyres don't; the
truck is immovable to them). Panel: entry speed at the first gate, cones down, lane missed, pass/fail,
max roll, max lateral g, wheels up. vehicle_test drives it by pure pursuit (`OFFROAD_ELK_SWEEP=1` for
40-80 km/h). 2026-10-14, clean up to: 110 ~49 km/h, LC79 ~49; the 110 lifts a side from ~59 km/h
(gamepad) or ~39 (a hard driver) and rolled at ~79 (the smooth driver; one tuned sharper rolled it from
~69, the hardest only slid wide and flattened cones). AMS rolled a
2007 Puma 110 at 60: ours is a little too stable on its side. The LC79 lifts a side but never rolled to 80.
2026-10-15: at damping 0.5 no driver rolled the 110 to 80 (sides up from ~44 to ~69 km/h, roll capped at
~12 deg): its 0.72 m CoG gave a static stability factor of 1.03, over the ~0.8-0.9 g its tyres give on
tarmac once the inside pair is up, so it slid on two wheels and sat back down. Now 0.8 m kerb (SSF 0.93; a
laden one higher still): the hard driver rolls it from ~59 km/h, as AMS's, the gamepad driver from ~74,
still clean at 49; roll gradient 8.9 -> 11.6 deg/g, the 40 km/h flick still slides (up.y 0.96). The LC79
(0.78 m, SSF 0.95, stiffer bars) and the Corolla are unchanged.
The Corolla (quick hands) is clean to ~59 and never lifts a wheel to 80 (see its section).
Gaps: the 3 m floor on lane 3 and its right-edge alignment are from memory of the standard; tyres pass
through cones; no ESP (neither truck has it).

## Time of day ✅ (first pass)

Real-time sun and moon (`src/sky.*`: NOAA sun, Almanac moon, from the map's lat/lon and the clock in the
map's standard time), pause-menu override "Time of day" (saved), `OFFROAD_TIME` for tests. Fitted sky
gradient drives the lighting state; realistic moonlight (moon is the key light at night, new moon near
black). HDR RGBA16F target + tonemap, exposure eased from the sky model. Terrain casts into cascade 0 at
low sun. Headlights: H cycles low / high / off, spot term in every lit shader. `sky_test` checks
elevations, sunrise and moon phases. Cost ~1-2 ms GPU per preset, no new spikes.

Gaps:
- Exposure is metered from the sky model, not the image (no adaptation to headlights or a shadowed valley).
- No headlight shadow map (lights pass through rocks; High has ~13 ms spare); no headlight specular on the
  truck/grass; no lens flare or glow sprites; gamepad has no lights button.
- Stars don't wheel or twinkle; no moon parallax; no hill shadows beyond the last cascade (600 m), so a
  far valley stays sunlit at sunset; ~~sky is a fitted gradient~~ (Hillaire atmosphere since 2026-10-13,
  graphics item 1; twilight brightness still the old curve, tuned by eye).
- ~~Bushes and fynbos chalk-white in the low beams~~ (fixed 2026-10-13: the lamps were ~8x too strong to
  light a matt road at their grazing angle; the ground now retroreflects them, lighting.sh kGroundRetro,
  and the lamps are their right strength, so what faces them is lit, not blown out).

## Vehicle definitions ✅ (except the model/dashboard step)

Every vehicle-specific number lives in `vehicles/<id>/vehicle.json`, grouped (`chassis`, `dimensions`,
`suspension`, `tyres`, `steering`, `engine`, `fuel`, `ecu`, `gearbox`, `drivetrain`, `brakes`, `aids`), and
its engine sound in `sound.json` next to it (`engine`; `sound.engine.*` in `kParams`), read with
`src/json.h`; `kParams` is a table of dotted paths (~110 scalars) plus hand-validated arrays (torque curve,
gears, body shapes). Unknown keys warned, out-of-range clamped. Code defaults mirror the Defender and a
test checks `vehicles/defender110/vehicle.json` == defaults. `--vehicle <id>` and a combo in the params
panel (switches in ~0.3 ms where the truck stands); torque curve draggable on a torque/power plot. The
audio thread gets an immutable `EngineSound` copy through an atomic pointer. `chassis.shapes` is a list of
boxes, so the Defender grounds at 25 / 49 / 34 deg breakover / approach / departure (real ~25 / 49 / 34).

Gaps:
- Step 3: model path, node names still hard-coded (Defender's) — only the HUD title comes from `name`.
  ~~Tacho range and redline~~ done: red from `engine.cutRpm`, the dial to the next 1000 at least 500 past it.
- `sound.engine.type` only accepts "synth"; the panel can't add/remove gears or curve points; the vehicle
  list is scanned once at start; body shape heights are fitted to quoted angles, not measured.

## Land Cruiser 79 single cab, 4.5 V8 ✅

`vehicles/landcruiser70` with its own model (`tools/prepare_landcruiser_model.py`). Numbers from Toyota
SA's 2025 spec sheet where published (2200 kg, 1VD-FTV 151 kW / 430 Nm, R151F ratios, diff 3.909,
turning circle), "(verify)" values otherwise (transfer 1.0 / 2.488, CoG, drag area, rates). Leaf rear on
the coil model: one ride frequency, the leaves' extra rate as rear roll stiffness. Turbo lag via
`engine.boostTorque` (both trucks). V8 synth: 8 cylinders, strike levels by bank for the firing order.
Headline (flat strip, with drivetrain losses): 0-100 14.7 s vs 13.4-14.5 VBox, top speed 156.5 km/h vs
160, 100-0 ~51 m (none published, window 48-62), turning circle 7.19 m vs 7.2.

*Real geometry (2026-10-17):* the model's proportions had set the physics (3.027 / 1.482 / 0.445 m vs the truck's
3.18 / ~1.55 / 0.389), so gearing was 14 % tall. Now from Toyota SA's spec sheet (2025-03-14): 265/70R16 (0.389 m),
wheelbase 3.18 m, roof at 1955 mm (bodyCentreHeight 1.18). The sim has one track for both axles, so 1.508 m, the mean
of the 1555 / 1460 treads; the glb draws each axle at its own. `tools/fix_landcruiser_geometry.py` (binary glb surgery,
run after prepare_landcruiser_model.py) reshapes the wheels to a 16" rim in the new tyre and stretches the tray behind
the cab 0.153 m (laid over the spec sheet's drawing the model was short there; the rear arch and everything aft move
back whole). maxSteer 32.7 keeps the measured 7.31 m outer-wheel radius (Toyota 7.2; the 7.19 above was kinematic).
Headline now: 0-100 14.3 s, top speed 157 km/h, 100-0 ~52 m, fuel at 80 13.7 L/100 km. On the real tyres third
ran out at 86 km/h at the auto's 3400 rpm upshift (15.2 s), so the box now shifts at 3400 up to half pedal
(`shiftUpLightRpm`) rising to 3850 flat out, shiftDownRpm 1470 so part throttle still comes down at 1300.

Gaps:
- One track per vehicle: the real per-axle treads (1555 / 1460) need a per-axle track in the sim.
- The axle housings are part of the body mesh: they sit ~6 cm above the hubs at rest and don't move with the wheels.
- Separate front/rear ride rates need a per-axle frequency.
- ~~Tacho range and redline are the Defender's~~ (done 2026-10-13: from `engine.cutRpm`, red from 4000).

## Toyota Corolla 1.6 (AE101) sedan, FWD ✅ (2026-10-14)

The first non-offroader: a 1992-97 sedan as sold in South Africa, 4A-FE 1.6 16V, 5-speed manual, front-wheel
drive, no ABS (most SA cars had none). `vehicles/corolla` on `corolla.glb` (`tools/prepare_corolla_model.py`).
Two new pieces of physics, both off by default so the trucks are bit-identical (every Defender/LC79 line of
vehicle_test unchanged; elk cone counts vary run to run with the same binary, as before):
- **Independent suspension**, per axle: `suspension.front.type` / `rear.type` "solidAxle" (default) or
  "independent". Each wheel on its own light hub body (half of `suspension.axle.mass`) on a SixDOF joint that
  only slides along the body's up axis; spring, damper, bump stop and droop strap at the wheel (wheel rates,
  from the same ride frequency), the anti-roll bar a spring on the left-right travel difference with the
  same Nm/rad meaning (k / track^2). The hub's collider is a box inside the rim (a rim strike), so with no
  axle housing it's the body boxes that ground: sump, exhaust, silencer and floor in `chassis.shapes`.
- **FWD**: `drivetrain.type` "fwd": the clutch row drives the front wheels' mean through the open front diff
  (2H the other way round); no transfer box, so no low range or centre diff (L / C do nothing, their
  lamps are hidden; the ABS lamps too when `aids.abs.mode` is "none"); the handbrake is a drum per rear wheel.
- `engine.fuel` "petrol" | "diesel" (fuel burn: petrol's density and heating value, indicated efficiency 0.33);
  `tyres.grip.surface.{rock,gravel,mud,sand,tarmac}` scales kSurfaces' mu for this tyre (1 for the A/Ts).
- Auto box (the player's default): `gearbox.shiftUpLightRpm` 2800, the upshift up to half pedal, rising to
  `shiftUpRpm` 6500 flat out (a smoothstep over the pedal's top half); the downshift point (3000 flat out)
  scales with it, so a light foot lets it lug to ~1300 and flooring kicks down: from a 90 km/h cruise in 5th
  to 3rd, from 30 in 2nd to 1st. Half pedal: 2nd at 23 km/h, 3rd 43, 4th 63 (was 1st to 54 at any pedal).
  Cruising 30-110 km/h on a PI throttle, no hunting. Without the key (the trucks) one point, as before.
- Sound: the same synth with no clatter or pilot knock, a brighter low-pass, the silencer opening with revs,
  no turbo whistle, and the "turbo" whoosh standing in for intake roar from 2500 rpm (tune by ear).

| Item | Ours | Real | Status |
|---|---|---|---|
| Engine | 84 kW @ 6000, 145 Nm @ 4800, cut 7200 | 84 kW (115 PS) / ~145-147 Nm (Europe and Japan) | **verify** SA rating |
| Gearbox, final drive | C52 3.545 / 1.904 / 1.310 / 0.969 / 0.815, R 3.25, 3.722 | as left (NA 4A-FE, ecomodder); R from memory | **verify** SA final drive |
| Kerb mass, split | 1070 kg, 61/39 | 1024-1090 kg by market and trim | **verify** |
| Wheelbase / track | 2.424 / 1.430 m (the model's) | 2.465 / 1.46 / 1.45 m | model is 1.7 % short |
| Tyres | 175/65R14, 2.1 bar, tarmac x1.0, gravel 0.85, mud 0.6, sand 0.7, dirt mu 0.6 | 175/65R14 | grip **verify** |
| 0-100 km/h | 10.6 s (flat tarmac strip) | 10.0 (Toyota Europe), ~10.5-11.5 road tests | ✔ |
| Top speed | 201 km/h in 5th | 195 (Toyota Europe) | ✔ (CdA 0.65 **verify**) |
| 100-0 km/h | 52 m, wheels locked, straight (3 deg) | none found | plausible |
| Turning circle | 9.75 m (outer tyre, 42 deg inner lock) | 9.6-9.8 m | ✔ |
| Steady circle | 0.85 g | ~0.8 g (period road tests of the 1.8) | ✔ |
| Fuel | 7.0 L/100 km at 80, 0.86 L/h idle, 50 L tank | ~6-7 at a steady 90 | ✔ |
| Clearance | 150 mm (sump, exhaust, silencer), floor 180 mm | ~150 mm | **verify** |
| Ride, damping, rates | 1.4 Hz, 0.3, bars 9000 / 3000 Nm/rad, 70 kg unsprung per axle | | **verify** |

Handling (vehicle_test, on the elk map's flat ground as tarmac): on power past the limit the fronts slide
(7.8 deg slip vs 1.7 at the rear, 0.46 g as it ploughs), and lifting off tucks the nose in (1.2x the
curvature; 13 deg, 2.5x before the box changed up at part throttle and held 1st/2nd round the circle): the understeer and lift-off tuck come from the tyre model, nothing faked. The 40 km/h flick
stays upright (up.y 0.98). Elk: clean to ~59 km/h with quick hands (the 110 ~44, the LC79 ~49), never a
wheel up to 80 km/h with any driver, max roll 7 deg. Off the road: flat out on flat sand or mud it digs in
and goes nowhere (the 110 makes 32 and 17 km/h, the LC79 in 2H is as stuck); gravel 31 km/h in 6 s. A 12 deg
crest clears; a 20 deg one (nothing to the 110) beaches it.

At speed (2026-10-14, "hops and flips at 125 km/h"): flat out down the N2 straight it holds 180 km/h on its
lane, body within 2 cm of ride height, worst vertical body acceleration 1.1 m/s^2, no grounding (vehicle_test);
with a 1 m weave too, to 196 km/h. The report's run (full throttle, no steering, from the N1 spawn) leaves the
tarmac where the road bends, ~13 s in at 120 km/h; the hop starts there, on the veld's hummocks (0.1-0.4 m),
and at 130 the floor and then a rim hit one and it goes over nose first. Same at a 0.5 ms step (flips at 17.3 s
vs 17.5), so not wheel hop the step can't resolve (the hub's ~13 Hz is 0.08 rad a step). The 110 crosses the
same veld at 120 on 21 cm more clearance. Across the veld at 40-60 km/h it bounces and scrapes but stays
upright (up.y >= 0.99); at 90 it can go over.

Gaps:
- Struts are a vertical slide: no camber or toe change with travel, no static camber, no roll centre height
  (side force reaches the body at ground level), no anti-dive/squat, no compliance. No torque steer (the
  drive torque doesn't act through angled shafts) and no self-aligning torque.
- The elk's gamepad driver (1.7/s, look 0.6 s) clips lane 1's last left cone at every speed from 40 up: its
  lazy path, not grip; the quick drivers are clean.
- kSurfaces' tarmac 0.9 is generous for an A/T: the Corolla's road tyre sits at the same mu (x1.0) and
  out-corners the trucks through its low CoG and light load, not a stickier compound. Lower the A/T's when
  the trucks are re-validated.
- Fuel burn has one indicated efficiency per fuel (no part-load pumping losses for petrol). The physics view's
  axle boxes are hidden for independent axles; the hubs aren't drawn. Proving panel still shows range/centre.
- `suspension.axle.halfExtents`, `coilSpacing` and the transfer ratios are in the file but unused for this car.

## Drivetrain types: part-time 4WD and axle lockers ✅

`drivetrain.type` "permanent" (Defender) or "partTime" (LC79: 2H / 4H / 4L, as on the real truck),
`frontLocker` / `rearLocker`, and `aids.abs` / `aids.tractionControl` "on" | "off" | "none" (the V8 has
ABS only). In the solver 2H drives the rear wheels only, 4H/4L reuse the centre lock row (no centre diff,
so wind-up shows as tyre scrub), lockers are unbounded left = right rows; either locker turns ABS/TC off.
Shift rules from the spec sheet and owner guides: 4L only stopped, 2H <-> 4H under 100 km/h, lockers in 4L
under 8 km/h, rear first. Keys C / L / X / Z, dashboard lamps. Headline: 2H with a rear wheel on ice rolls
back on a 10 deg climb, 4H climbs; lockers take the LC79 across the twister without TC.

Gaps:
- Shift rules are thresholds, not mechanics: no synchro timing, no wind-up sticking the 4H -> 2H lever,
  auto hubs always locked, front diff/shaft drag in 2H ignored, no 8 km/h cap while locked. Locker rules
  come from owner guides; "leaving low releases the lockers" is assumed.
- Wind-up is tyre scrub only: no driveline compliance or stored torque, and nothing breaks.

## Tyre model ✅ (wheelspin that never recovers)

The LC79's 2H wheelspin was mostly real (430 Nm, 40 % rear, open diff), but the tyre made it worse. Fixed:
longitudinal curve bx 17, cx 1.5 (peak at 10 % slip, 77 % of peak at full spin, like published tyres;
was 14 % and 65 %); a per-surface drop past the peak (`SurfaceInfo::drop`: rock/dirt 1, gravel 0.6,
mud/sand 0.3); the crawl damper acts on the carcass deflection rate, not slip speed (it was handing out
free grip to every sliding tyre below 2 m/s); ABS slip 0.07 to stay at 96 % of the new peak. Headline:
locked-wheel 80-0 0.65 g (sliding grip 70-80 % of peak, as published), 2H launches straighter
(mean heading change 5.6 -> 3.9 deg), RTI 498.

Gaps:
- Flat out in 1st/2nd in 2H on dirt the V8 still spins a rear wheel until the auto box upshifts on road
  speed; a real driver short-shifts or feathers. Candidates: shift on driveline speed, or a
  throttle-feathering aid.
- No steering compliance or caster, so the front wheels don't self-steer into a slide.
- No Magic Formula E term, no load sensitivity of mu; drop per surface is guessed; the 71 % asymptote past
  maxSlip is never reached.

## Drivetrain losses ✅

`transmission.efficiency` 0.92 for both trucks: friction behind the clutch as a share of the torque through
it, both pulling and on the overrun (ponytail: one number, not per gear or speed-dependent churn). The 0-100
runs moved to the flat 5 km strip (the testground's terrain waves were flattering the LC79). Headline:
Defender 0-100 16.1 s vs 15.8 (Land Rover), LC79 14.7 s vs 13.4-14.5, LC79 top speed 156.5 vs 160 km/h;
the 80-0 ABS bound is now mu + 0.06 because drivetrain friction adds to engine braking.
Bearing drag (2026-10-15): a wheel off the ground has a Coulomb drag of 0.01 x its static load x radius (LC79
~24 Nm) as a feeble brake row, for the hub bearings, seals and pad drag. Before it the drivetrain was lossless off
the ground: the LC79's fronts in 2H (and the counter-rotating side of any open diff) kept their spin forever once
lifted, engine off and handbrake or not. A lifted wheel now stops in a few seconds from first's limiter. On the
ground the tuned rolling resistance already holds this drag, so it isn't applied there and driving is unchanged.

## Chassis flex ✅ (2026-10-15), removed 2026-10-24

**2026-10-24: removed — one rigid chassis again; not worth the depth.** Every vehicle has the single body; the
section below is history only (`torsionStiffness`, `frameTwistDeg` and the split are gone).

Agreed instead of soft body (which would have cost the tyre model and every validated test). A ladder frame's
chassis is two Jolt bodies split mid-wheelbase, on a SixDOF joint that leaves only roll about the truck's length
free (15 deg backstop), with a torsion spring and damper as forces between them, like the anti-roll bars.
`chassis.torsionStiffness` (Nm/deg) and `chassis.torsionDamping` (share of critical on the halves' relative
roll); absent or 0 = one rigid body, so the Corolla's monocoque is bit-identical (every Corolla line of
vehicle_test, and every truck line with the split switched off).
- **Split:** the inertia box is cut at the split into two slices, each keeping its share of the mass where it
  was, so CoG, weight split and total inertia don't move. Collider boxes across the split are cut in two (a
  rotated one goes whole to the half its centre is in). Each axle (or hub pair) hangs from its own half.
- **Who sees which half:** camera, HUD, engine, aero drag and the edge wall (drag and wall shared by mass),
  `simBodyTransform`, `forwardSpeed`: the front half (engine, cab). Wading: each box's old buoyancy, whole, on
  the half under its centre (the halves only differ in roll, so it's the same physics).
- **Values (verify, nothing published for either truck):** Defender 110 4000 Nm/deg, LC79 6000 (2016-on frame,
  thicker rails), damping 0.2 both. A bare light-truck ladder frame is ~2,700-4,100 Nm/deg (an engineer's
  estimate, Autosport forum); JLR says body-on-frame is about a third of the new Defender's 29 kNm/deg. 3000
  on the Defender put its RTI at 553 against the high 400s published, and at damping 0.1 it rolled once flat out
  hands-off on the cape's veld at 98 km/h.
- `SimStatus::frameTwistDeg`; the proving panel shows it, and axle-to-axle twist now includes it.

| Defender 110 (rigid -> flex) | |
|---|---|
| RTI, 20 deg ramp | 507 -> 541 (frame 1.6 deg when a wheel lifts) |
| Twister, cross-axle with all four down | 17.8 -> 19.4 deg |
| Twister, wheel(s) off the ground, no TC / TC creeping | 8.4 -> 6.0 s / 19.5 -> 16.7 s of 40-45 s |
| Twister, TC, creeping at 3 km/h | stuck at -184.8 -> across, slowly (-168.1) |
| Twister, frame twist | 2.0-2.5 deg creeping, 3.5 with momentum |
| Elk 50 km/h gamepad | roll 9.7 -> 8.7 deg, a wheel up -> none |
| Flick 40 km/h, up.y | 0.958 -> 0.964 |
| 0-100, 80-0 ABS | 16.11 -> 16.11 s, 0.781 -> 0.782 g |

LC79 (rigid -> flex): RTI 444 -> ~464, 0-100 14.72 -> 14.71 s, 100-0 56.4 -> 56.2 m, elk unchanged (5.9 deg).
The first wheel lifts at the same place on the twister: the humps' geometry decides that; the frame keeps it
loaded longer and the cross-axle angle grows.

Gaps:
- The body is drawn whole on the front half, so the rear tub doesn't visibly rack (a few degrees at most). A
  Body mesh split at the cab (or a per-vertex blend of the two transforms) would show it. The physics view (F3)
  draws all collider boxes on the front half too.
- One hinge mid-wheelbase for both trucks: the LC79's twist is likelier at the cab's back; bending and the
  real distributed twist along the rails aren't modelled. The twist axis is at the CoG's height, not the rails'.
- Stiffness and damping are estimates; the RTI rising away from the published high 400s says the 110's frame
  could be stiffer still, or its droop/bump (also "verify") a little short.

## Next up

- **Overlanding** (the game's direction): first slice = fuel, payload, fuel stops, one journey, save;
  then OSM roads with a road autopilot, sim rate, camp and sleep. See below.
- **M7 stage 6: the map in play** — default map `sani`, map select, soft wall or turn-back at the map
  edge (see M7 above). Minimap and Tab map done.
- **M7 stage 7 (stretch):** real tracks from OpenStreetMap (the Sani Pass road as gravel), floating origin.
- **Sample-based engine sound**, if the rebuilt synth (2026-10-18: firing pulses through three fixed
  resonances, replacing the noise-pulse exhaust model that "sounds like a fart") still falls short.
  Recorded loops (diesel at a few rpm, on/off load, freesound CC0/CC-BY) crossfaded and pitch-shifted
  by rpm, synth turbo and clatter layered on top; selected by `sound.engine.type` in the vehicle file.
- ~~**Dashboard from the vehicle file:** tacho range and redline~~ (done 2026-10-13, from `engine.cutRpm`).
- ~~**LC79 model tyres:** 0.445 m radius vs the real 0.389 (gearing 14 % tall); wheelbase/track short too.~~ (done
  2026-10-17, see Land Cruiser 79.)
- **Tyres:** front-wheel self-steer (steering compliance/caster), load sensitivity of mu, the E term.
- **Driving the V8:** short-shift / auto box shifting on driveline speed, or throttle feathering, so 2H
  launches on dirt don't sit on the limiter.
- **Proving ground:** a twister sized for the LC's wheelbase (or one per vehicle); station 10.
- **Grass:** ~~cross-fade the blade LOD (pop at the 12/26 m switch)~~ (done 2026-10-14: the LODs share
  their blades, every 2nd / 4th of LOD 0's, and vs_grass morphs each clump into the next over the 4 / 8 m
  before the switch, dropped blades thinning to nothing and the rest widening; no extra draws); grass
  shadows on High.
- **Night:** headlight shadow map; eye adaptation from the image, not the sky model; ~~far boulders glow
  white at night~~ (rechecked 2026-10-14: still there on Sani's main beam. Not the boulders: the ground
  round them went dark, the retroreflection fading out over 0.03 rad of grazing, i.e. everything past
  ~30 m of flat ground, exactly where the main beam reaches, while a boulder facing the lamps took it in
  full. Faded over 0.003 rad now; boulders sit ~2x the ground beside them, as facing vs retro should).
- **Title and loading:** terrain behind the title screen; ~~the loading bar sits at 0 through the ~4 s
  synchronous part of loading~~ (done 2026-10-13: it steps to 65 % between the pieces); ~~cape ~7.7 s
  to the first live frame~~ (1.9-2.5 s, 2026-10-14, see "Frame spikes and loading" under M7).
- **Maps:** Cape Point done (see below); OSM roads and the city (stage 7).
- **Visual sweep leftovers (2026-10-14):** ~~Sani's far roads and river line (at about the eye's height) show
  black 1-3 px dashes~~ (MSAA: the pixel centre outside sliver triangles extrapolated the terrain's weights,
  codes and normal; centroid varyings); ~~the main beam replaces the low beam~~ (it adds to it now);
  ~~scrub swaps to its impostor ~10 m out and the flat-lit card lacks the mesh's lit top~~ (the impostor
  takes the mesh's per-plant tint and lights its tops; the switch is where it was, the card is still
  flatter close up); ~~the speedo needle at rest lies over its "0" label~~ (a stop pin below 0); ~~a ragged
  patch in the Defender's rear window~~ (its glass alpha is grime across the cut-off: alpha to coverage);
  ~~the elk strip a flat grey box~~ (the terrain's asphalt); ~~the lap strip on every map~~ (testground only).
- **Off-road micro relief (user, 2026-10-14), done:** the real-DEM maps (cape, sani) get world.cpp
  `microRelief` on top of the smooth octaves: meandering gullies (the zero line of a 48 m noise, 3-6 m wide,
  0.12-0.3 m deep, switched on in stretches), Worley hummocks (2-4 m across, 0.1-0.4 m, ~40 a hectare in
  patches, none in or beside a gully, where they made a wall the axles hit) and 5 cm of chop at 3 m. All at
  least ~1.5 m across, as physics and the level-0 terrain both sample every 1 m (the same lattice, so wheels and
  eye agree); the coarser levels geomorph it out. None on roads, faded in 2-8 m past the edge; x0.8 on the dead
  flat to x1.2 on slopes, gone on beach sand. map.json `"roughness"` (default 1, 0-2) scales it.
  Ride (straight 400 m runs, cape veld, body vertical acc RMS before -> after): flat 20/40/60 km/h
  0.13/0.36/0.75 -> 0.59/1.43/2.14 m/s2, a wheel off 0 -> 0.1/3/5 % of the time; moderate slopes (~0.15)
  0.18/0.54/1.06 -> 1.16/2.34/3.71. 60 still holds. ponytail: gullies follow noise, not the fall line; down
  the DEM's flow if they look wrong. The autopilot driver hits the odd gully bank at 40+ (peaks ~4 g): a
  driver who steers round them won't. Tile build 0.45 -> 0.88 ms (worker pool), no change in n2 frame spikes.
- ~~**Chassis flex**~~ (done 2026-10-15, see "Chassis flex" above).
- **Damage (later):** rigid physics with the mesh dented where it hits (bumper, doors, glass), then damage
  that matters for overlanding: bent tie-rod pulls the steering, holed sump leaks oil, broken spring sags.
- **Dust:** puffs capped at 40/s a wheel (denser past it); a half-res particle target if dust gets thicker.

## Cape Peninsula map, 64 km (plan, 2026-10-13)

Requested: "a larger map", at Cape Point. A 32 km square from Cape Point north is 73 % sea (~290 km2
of land, Sani's size), so the user chose 64 x 64 km: Cape Point to Table Mountain, the Cape Flats and
the Hottentots Holland. Sea: wading, then the engine floods and stalls. Name `cape`.

Centre about (-34.07, 18.65): south edge just below Cape Point (-34.357, 18.497), west edge in the
Atlantic off the peninsula, north to about Bloubergstrand, east to Sir Lowry's Pass. 4 GLO-30 tiles
(~160 MB in .cache/, gitignored; disk is tight, ~7 GB free). The city is bare terrain: no OSM, buildings
or roads yet (stage 7).

### Engine side ✅ (steps 1-6, 2026-10-13)
- **Floating origin:** Jolt in doubles (`JPH_DOUBLE_PRECISION`); ground tiles sit at their corner with a
  local heightfield, wheel casts report hits relative to the hub. The renderer draws relative to an
  origin snapped to 1 km near the eye (exact for floats: a multiple of 1024 subtracts without loss);
  terrain nodes and grass cells hold corner-relative vertices; textures, wind and shadow texel snap use
  map position (`u_origin`), so an origin jump changes nothing. Everything outside the renderer and Jolt
  stays float map coordinates (1-2 mm steps 30 km out, under a pixel).
- **Import:** `import_dem.py --sea --rainfall winter`: seabed from the distance to land (1:30 shelf for
  150 m, then 1:10, capped at 30 m), `"seaLevel": 0`; 2049^2 samples, 8 MB. Sand below 3 m above sea.
- **Sea:** a grid round the eye to 30 km, sky reflection and glint; fs_terrain darkens wet sand. No scenery, grass
  or dust under water (or dust on the wet sand). Depth-aware since 2026-10-15 (below).
- **Wading:** body boxes (25 % of their volume keeps water out), axles and tyres buoyed and dragged
  (Cd 1, sea water). `engine.intakeHeight`: Defender 0.9 m (stock wing intake, owners' figure; rated to
  wade 0.5 m), LC79 1.8 m (factory A-pillar snorkel; LC79 rated 0.7 m without it) - both (verify). Under
  water the engine stops and won't crank; R recovers. Dashboard "ENGINE FLOODED".
- **Edge:** an invisible critically damped wall 100 m inside a real map's edge; you slide along it.
- **In the game:** `cape` on the title screen, spawn on the Cape Point reserve plateau (31 km out),
  CREDITS. `t:x,z,heading` event. vehicle_test: parked 31 km out (no jitter, loads, replay, seams),
  LOD cover, Defender floods at 0.88 m after running through 0.5 m, LC79 to 1.75 m, the edge holds.
- Headline (1080p, spawn): Medium 60 fps, GPU 7.5 ms; High 30 fps capped, GPU 12.8 ms; wading 8.5 / 14 ms.

Gaps:
- Seabed is made up (no bathymetry; False Bay is really 30-80 m). ~~Inland zero-height pans become little
  seas~~ (lifted out at load, 2026-10-15: Inland water); vleis at sea level near the coast are sand unless OSM maps them.
- Map edge (2026-10-13): a ring of 8 km terrain nodes two deep past the land sides, from the DEM clamped
  at the edge (so the edge heights stretch outward, in the fog), no LOD or physics; the edge wall is
  still invisible. Sea sides unchanged (opaque sea past the edge).
- Water: reversed float depth on the scene view (2026-10-13), so distant low shores no longer fight the
  sea. No waves on the physics, no camera under water (it's kept above).
- **Sea look ✅ (2026-10-15, fs_water / sea.sh / render.cpp drawWater):** without MSAA (TAA on Medium/High, Off on
  Low) the water has its own view after view 0 (kWaterView, Sequential: lakes, then the sea, which fails under them,
  then the dust and spray): the scene's colour and depth are blitted at its start (once a frame, ~0.3 ms with the
  pass split) and the water reads them: the column per pixel (the bed's distance behind the surface along the view,
  and its depth under v_worldPos.y, so lakes use their own level), Beer-Lambert (sea 0.45/0.09/0.07 per m: sand under
  a metre or two turquoise, deeper blue-green; lakes 0.9/0.6/0.75, olive-brown, a metre or so to see through), the
  bed refracted by the wave slopes (more with depth; never pulling in what stands in front, the wading truck),
  the reflection faded over the last ~0.3 m of view path so it meets the sand without a line; opaque and
  depth-written (TAA and AO see the surface). Surf (sea.sh, the sea only: u_water.w): a 9 s swell slowing as it
  shoals (phase + 2 sqrt(depth), the made-up 1:30 shelf standing in for the distance to shore), a white bore on
  each crest under ~1.5 m (break line wandering along the coast) torn into lace over a few metres, a scatter of
  old slicks; fs_terrain's swash runs a sheet ~0.15-0.4 m up the sand and back on the same phase, darker, mirroring
  the sky, a lacy foam front. Waves: 16 (30 m x 0.7^i to 0.14 m) spread by the golden angle about the wind, the
  six longest bent by a sine warp (lakes skip them: a short chop), faded at 40 wavelengths' distance instead of 12
  (the far sea had read as concentric stripes); the glint broadens far off (power 400 -> 60, energy kept), the
  cascades darken glint and glow where there's any (elsewhere the clouds' shadow only), green light through the
  crests looking into a low sun. MSAA (menu-only) keeps alpha to coverage and fs_terrain's depth tint and surf
  on the seabed (u_sea.y 1; 2 under the copies).
  GPU, Medium/Low/High 1080p, medians, main 57d16a6 -> this: Muizenberg beach 11.6 -> 12.3 / 4.8 -> 5.3 /
  19.5 -> 20.5; Cape Point over the sea 10.2 -> 11.1 / 3.8 -> 4.4 / 15.5 -> 16.6; the cape spawn (no sea in view)
  14.6 -> 15.3; Zeekoevlei from 30 m up, water filling the view, 14.7 -> 16.0-16.8 (Medium dips to ~50 fps there),
  its other side 17.7 -> 19.2 (already over); wading at Muizenberg with spray 16.3 -> 18.0.
  Gaps: the depth is the depth buffer's, so whatever is under the surface counts as bed (a white collar of surf
  foam and no reflection where the wading truck's body meets the water); the surf assumes the made-up shelf (real
  bathymetry would want a distance-to-shore field); no reflections of the land (sky only), no caustics, no
  underwater view; Medium at a screenful of lake is ~1.5 ms dearer than before (the shader, not the copies:
  stubbed flat it's +0.3); the lake meshes show a faint dotted seam at Zeekoevlei now they're opaque.
- Water effects ✅ (2026-10-15, dust.cpp's particles): spray off each tyre in the water by its tread speed and
  depth (drops arcing and falling back in, a share as mist), a plume as a wheel hits the water over 2.5 m/s, the
  bumper's bow spray, foam lying flat on the surface (broken rings, fs_dust) round where it cuts the water,
  left behind as the wake's V; the body and tyres darker and glossier below the highest water line for 90 s
  (fs_tex `u_wet`, one line in the truck's frame), drips off the body for 4 s out of the water; a gurgling
  wash and an entry slap in the synth. The level comes from `waterLevelAt` (world.h), the effects' one call:
  the sea today, inland water's own level when it has one. Spray up to 120/s a wheel (small, cheap to fill).
  Medium 1080p, the Defender into False Bay off Strandfontein at 25 km/h: 57-60 fps, GPU 11.3-12.7 ms (13-14
  on the beach before it), peak 720 particles; ploughing along the shallows at 7 km/h 58-60 fps, GPU 10.6-11.2.
  Gaps: no wet sand trail or wet tyre prints; spray lit like the dust (no glints); drips only tiny specks at
  10 m; the wet line darkens white paint only a little (it gets glossier instead); the wake's foam is a
  plane at the water level (fine on the flat sea, a wave model would need it on the waves); the truck's
  waterline isn't cut into the water (no displacement or ripples on the sea surface itself).
- Wading: no flooding of the cab over time, no current or floating away (the LC79 holds the bottom at
  1.75 m), one displacement share for every body box. Intake heights unverified.
- Texture coordinates are float map position: ~1 mm steps 30 km out (fine for 1-2 m repeats).
- Found on the way: dust billboards blend into the same MSAA float target; heavy sand dust (TC spinning)
  dropped Medium to 30 fps and High to 11 fps. Fixed (2026-10-13) by capping puffs at 40/s a wheel,
  each as opaque as the puffs it stands for: LC79 stuck spinning on the beach, Medium 33 -> 58 fps
  (GPU 25 -> 11 ms), High 20 -> 30 fps capped (GPU 40 -> 17 ms); same cloud to the eye.

### Fynbos (content, a second agent in parallel)
- Per-map biome: `assets/maps/<name>/biome.json` overriding `assets/scenery/biome.json` (Sani keeps
  the current one).
- Fynbos look from what's here or free (Poly Haven, CC0): low shrubs, restio-like tufts, sandstone
  boulders, milkwood-ish trees in the ravines; no paid generation. List CC-BY Sketchfab candidates
  (proteas, restios, ericas) for the user to approve; don't import them unasked.
- Winter rainfall: grass/terrain greenness by a per-map season curve (`map.json "rainfall":
  "winter"`): green May-September, dry and golden in late summer.
- Done (2026-10-13, tried on Sani as a stand-in): `assets/maps/cape/biome.json` with restios
  (tussock), rooibos and Searsia lucida shrubs, sandstone boulders, milkwood-ish trees in the wet
  hollows, open grass at 0.35; the cape's map.json needs `"rainfall": "winter"`. Cost on Sani's
  spawn: GPU +0.2-0.7 ms Medium, +2 ms High; scenery CPU ~0.5 -> ~1.8 ms. Open: real proteas and
  ericas (proteas done below), denser cover once the CPU visit is cheaper, and
  tuning on the real map (altitudes, sand by the sea).
- Triangle counts on the real map (2026-10-13, High, LC79 at the spawn): the milkwood ran 2.1-3.2M
  (High's 0.3 detail scale kept the 7.5k-tri Tree LOD out to ~330 m) and the restio sat on its budget.
  Milkwood LODs 40/5 -> 60/15 px, restio 12 -> 20 px: milkwood 2148k -> 265k (3154k -> 522k facing the
  trees), restio 1111k (over) -> 937k; GPU 16.2 -> 14.8 ms (16.7 -> 15.3 facing the trees), 30 fps
  capped, looks the same. Medium: restio still on its 100k budget (it was before), milkwood 124k.
  Searsia doesn't use its SearsiaFar LOD (2.1k tris) yet.
- Sketchfab fynbos (2026-10-13, user-approved CC-BY, CREDITS.md): restio.glb (Reed Plants Pack: 12-stem
  clump 2.1k / 5-stem 0.9k + impostor) replaces the tussock; protea_coastal.glb (Protea 3D, an 853k
  photogrammetry bush rebuilt as leaf-clump cards from renders of the scan: Protea 2.2k / ProteaFar 0.5k
  + impostor) as a coastal bush at 1-60 m incl. sand, and its ProteaScrub node (a 92-tri knee-high mound
  of the same cards + impostor) as dense "scrub" cover, cell 2. Rooibos/Searsia densities unchanged
  (tried denser: High's GPU over 20 ms for little look), grass 0.35 -> 0.25.
  Cost (12:30, spawn / coast at 22400,-26752): Medium 59.5 fps GPU 8.5 -> 60 fps 9.0 / 9.5 -> 9.9 ms;
  High 30 capped, GPU 15.7 -> 16.9 / 15.8 -> 18.4 ms; no new hitches parked or driving.
  Lessons: alpha-card overdraw, not triangles, is High's GPU cost (scrub's 46-card mesh to 200 m on
  High cost 2 ms; mesh only above 30 px fixed it); far: true on a dense small kind made scenery CPU
  spike 25-40 ms (every far-ring instance visited a frame), so scrub/restio are near-ring only.
  Open: ~~the impostor shader lights brighter than the card meshes~~ (scrub/protea atlases darkened 25% to
  match; the clump lighting of 2026-10-14 matches the meshes both ways with them as they are); the scrub's colours are the protea scan's, an erica/Leucadendron would vary it.

## Prince Albert and the Swartberg Pass, 64 km (2026-10-15)

Requested: a rural map round one small town with all of its streets, 64 x 64 km for the mountains on the
horizon, not all of it drivable; over time it replaces the Cape as the main overlanding map (the Cape stays,
the title cinematic uses it). `--map swartberg`, on the title screen. Centre (-33.30, 21.92), heights
200-2120 m; spawn on Church Street (Kerkstraat) by the NG Kerk, facing south to the pass.

Built:
- **Roads, every street:** `import_roads.py` map.json `"roads" "streets"`: a box (the town and the pass, ~32 km)
  where every residential, living_street, unclassified, tertiary, service (not driveways) and track way is
  kept, whole, from `.cache/osm/core_roads.json`; untagged ones gravel, tracks dirt, speeds by class (town 60,
  tracks 40, yards 30). 1373 edges, 236 KB, with the gravel Swartberg Pass and the 47 km Otto du Plessis Road
  into Gamkaskloof. The cape's roads.json is byte-identical. In the game: town streets and yards 3 m lanes, no
  shoulders, no paint; tracks 2.8 m, profiled to hug the ground (20 m low-pass, 40 % grade, 1.5 m band, 70 %
  of the bumps), drawn as two worn ruts with the veld between (fs_terrain: an unpaved single lane); the pass's
  batters 1:1 instead of 1:1.5, so its switchbacks sit on narrow walled ledges rather than smearing into each
  other. The maps draw streets and tracks thin and pale.
- **Buildings (new):** `tools/import_buildings.py` -> buildings.json (1.6 MB): 164 OSM buildings (type, name)
  and 17,840 of Microsoft's footprints over the whole map, OSM winning where they overlap (a centre inside
  the other); kinds house, shop, shed, church, tank from tags, else size and neighbours (town: 6+ within
  100 m); a third of the big ones on Church Street double-storey. world.cpp levels the ground under each
  footprint + 1 m apron to the mean of the ground round it, blended back like a road's batter
  (`worldBuildingDistance` also keeps grass and scenery off them): 17,965 levelled and indexed in ~90 ms.
  `buildings.cpp`: per 256 m chunk one vertex-coloured mesh per detail level, built on the pool within 7 km
  of the eye, freed past 7.5 km; within 450 m windows, a door and the eaves' undersides, plain beyond.
  Whitewashed and cream plaster, corrugated iron gable or hipped roofs (galvanised, some red oxide or
  green), flat roofs on odd shapes, low iron sheds, round tanks, the NG Kerk with a tower and spire at its
  street end. Box colliders (the footprint's minimum rectangle) within 120 m of the truck, 32 a frame.
  Windows lit warm at dusk by vertex alpha (fs_lit, `meshDraw` glow), 45 % of them.
- **The look:** `biome.json` from the existing models, tinted: grey karoo bossies and renosterbos on bare
  ground, karee; fynbos and ochre sandstone outcrops above ~950 m; riverine bush and thorn trees along the
  water; pepper and gum trees within 35/70 m of buildings (`"nearBuildings"`); fruit and olive trees and
  vines in rows (`"rows"`) on OSM's orchards and vineyards (`"landuse"`). `tools/import_landuse.py` ->
  landuse.json, rasterised at load on an 8 m grid (`worldLanduse`, ~16 MB over the streets box): lucerne
  fields are the grass field, green in any season; canals, furrows and streams make the ground wet (trees
  along the leiwater furrows). map.json: `"soil"` tints earth and gravel ochre, `"bareGround"` 0.85 draws
  the flats as earth rather than the grass texture, rock 104/93/84 with strata 1, summer rainfall (Prince
  Albert's driest months are June-August), haze 0.5, clouds 0.15 at 3000 m.
- **Places:** Prince Albert, Swartberg Pass (label on its northern switchbacks), Die Top (the summit saddle),
  Gamkaskloof (by hand: not in the cached query), Oudtshoorn, Calitzdorp, hamlets, the ten highest peaks;
  9 fuel stations (Techron and BP in Prince Albert). Klaarstroom and Prince Albert Road are off the square.
- **Play area:** map.json `"playArea"`: the whole map but its outer 5 % (x, z -29.5..29.5 km; 2026-10-16, was the
  town and pass plus the Gamkaskloof corridor); the edge wall (sim.cpp) holds the truck in it.
- Found on the way: Jolt was set up for 1024 bodies; an orchard's trunk colliders took them all and the
  ground's tiles failed to add (the truck fell through). Now 16384.
- Numbers (Medium, 1080p): Kerkstraat 60 fps, GPU ~11.5 ms standing, ~12 ms driving through town; no new
  hitches (one bgfx stall). Load 0.9 s; roads 42 ms, buildings 90 ms. Cape and Sani unchanged (60 fps).

Gaps:
- Buildings: textured since 2026-10-17 (below); before, fs_lit gave the iron 76 mm corrugations from a tilted normal
  (still so on the far boxes, gone under ~4 px a ridge) and the plaster a soft mottle (still on top), with a dusty band
  up the walls' foot (vertex colour). Materials: the vertex alpha a code in steps of 32 (buildings.cpp Material: lit
  window, plain glass and doors, face brick, iron, concrete block, roof tile, plaster) from the palette entry (the
  Cape's suburbs' first four wall colours brick, the townships' greys block, the suburbs' tile roofs tile); a chunk
  (meshDraw building 3) samples two texture arrays (render.cpp kBuildingMaterials: plaster, brick, block, tile, iron;
  tools/prepare_building_textures.py from Poly Haven, 512 px detail and normal maps, 1 MB) projected in map metres
  along the face and up it or the slope (1 m brick and iron, 2 m the rest: they divide the origin's 1024 m step), the
  palette colour times twice the detail (mostly grey, its broad blotches filtered out so it doesn't checker), its
  last mip the plain colour. No vertex data added.
  A close level (2026-10-17, buildings.cpp kLodClose): chunks within kClose (150 m, box distance) swap to a third mesh,
  made on the pool from 250 m and freed past 400 m (1-4 chunks round the eye): window and door frames 7 cm proud
  (white or charcoal per house), a window's middle bar and its sill, the eaves' fascia (0.2 m) and a gutter, a gable's
  bargeboards, a ridge cap, a flat roof's 0.35 m coped parapet, a stoep (polished red or concrete) at half the
  houses' doors. The detailed level (450 m) gained chimneys (a third of the houses over 5 m long, through one slope)
  and burglar bars: fs_lit draws them on the glass (material 64 dark, 224 lit), white, 12.5 cm uprights and 45 cm
  rails, faded as they near 3 px apart (~25 m), 75 % of the Cape's houses, a quarter of a Karoo town's. Parow at
  14 m from the truck: 135 fps, 3 close chunks. No window textures, footprints that aren't rectangles get a flat roof, a
  church's transepts are lost in its box, colliders are the minimum rectangle (an L-shaped house's yard is solid). Past
  7 km a far town: every building a plain whitewashed box (its rectangle a quarter bigger), merged per 2 km tile (349
  meshes, ~10 triangles a building, made at load), the chunks and boxes cross-fading by a per-pixel dither over
  6.5-7 km; it reads as white specks at 14 km. But in this DEM no point of the pass road sees the town, Die Top
  included (the front ridge is in the way); the ridge 1.8 km west of it (-13250, -5500) does. The Tab map and minimap draw the footprints, pale cream
  under the roads, from 0.08 px a metre (the minimap's 2.4 km range, the Tab map from ~12 km across; it now zooms to
  1.5 km, where its 32 m texels go blocky). Tank and shed kinds are guesses by size.
- No poplars (no model: the trees are the syringa tinted), no lucerne or vine model of their own (grass and
  shrubs), Orchards' and vineyards' rows run along each field's long axis (its minimum bounding rectangle, rasterised as worldRowAngle beside the landuse grid, +16 MB); fruit and olive trees thin at distance like the bush.
- ~~Farm dams and reservoirs aren't water~~ (Inland water, 2026-10-15); the furrows are only wet ground.
- The pass on the 32 m DEM: the ledges are steep batters, not walls (no wall geometry, no parapets); Die Hel's
  descent (the Elands Pass's hairpins) not checked closely.
- The play area's wall is invisible, no fence; ui.cpp fades in "Turn back: edge of the map" over its last 150 m.
- Places: re-running import_places.py for cape/sani here needs their caches (not in this checkout); the saddle
  rule (natural=saddle -> pass) would apply to them too.
- Karoo colours are by eye on one GPU. The mountains' orange in low sun was mostly the soil tint on their earth
  (the 32 m DEM leaves few true rock faces): soil 245/212/182 -> 226/208/194 and rock 108/82/66 -> 104/93/84, a
  weathered grey-ochre at noon, still warm at 17:30. No reddish strata of their own (the bands only shade).

## Inland water (2026-10-15)

Lakes, dams, vleis and rivers from OSM, each at its own level, drawn with the sea's water shader; wading and flooding
in them as in the sea.
- **Import:** `python3 -I tools/import_water.py <map>` reads `.cache/osm/<map>_inland_water.json` (Overpass `out geom`
  of natural=water, landuse=reservoir, waterways) -> `assets/maps/<map>/water.json` (committed, 250 / 760 KB): lakes as
  rings (multipolygons joined, islands by even-odd, 600 m2 up; not wastewater, basins, harbours, river areas, canals,
  wetlands, pools), waterway=river lines with a width (OSM's, else 8 m flowing, 12 m dry) and dry = intermittent or
  seasonal. Swartberg 311 lakes, 94 rivers (48 dry), 940 km; cape 2180 lakes, 159 rivers (12 dry), 373 km. Streams and
  canals left out (the cape's 1900 streams; the leiwater furrows stay landuse.json's wet ground).
- **Levels (world.cpp loadWater):** a lake's is the low tenth of the DEM every 4 m round its shore (none on the maps
  climbs 10 m round half its shore: those would be skipped); a river's is the lowest ground so far down its course (every
  8 m, carried on from a river ending at its start), the water 0.5 m under it, a dry bed 0.8 m.
- **Ground (worldHeight):** by the signed distance to the shore: under the bank's line (1:1 above the water, 1:6.7 under
  a lake, 1:2.5 under a river) to a floor (lakes 0.025 x sqrt(area), 1.5-10 m; rivers 10 % of the width, 0.6-2 m; dry
  beds flat), the cut fading out where the ground stands 6-12 m over a lake, 12-24 m over a river (the 32 m DEM's gorges
  get a slot; a line up a valley side stays hidden); outside, a lip 0.3 m over the water to 2 m, then 1:2 down (dam
  walls, sand spits). Not under a road (fords, causeways), at every LOD. Lakes' distances on a 4 m lattice in per-leaf
  tiles (int16 cm + lake id; a tile deep in one lake a single value): cape 6.8 M nodes (27 MB), Swartberg 1.1 M; rivers'
  segments indexed per leaf. Load: cape 160-200 ms, Swartberg 35-40 ms. Surface: a lake's bed mud, a river's sand.
- **Water:** `waterLevelAt(x, z)` (world.h, main's one call for it): a lake's or flowing river's level, else the sea's,
  else -FLT_MAX. Wading, flooding (sim.cpp), spray and dust (dust.cpp), scenery and the chase camera use it.
- **Drawn:** terrain.cpp builds the quads (worldWaterQuads) into per-km meshes at init, drawn after the sea to 30 km
  with the water program (render.cpp renderWater; fs_water untouched: v_worldPos.y is the surface). Lakes: deep tiles
  one quad, whole cells merged along rows, edge cells with their outside corners sunk 2 m, so the shore is where the
  ground meets the water (the mesh edge hung stair-stepped over Sandvlei's spits before). Flowing rivers: a ribbon 2 m
  past each bank, mitred. The map image and minimap: blue by depth like the sea.
- **Inland pans:** samples under the sea level the open sea doesn't reach from the map's edge (4-connected) are lifted
  to 0.5 m over it at load (the cape's 2345: import_dem.py had made GLO-30's ~0 m flats seabed).
- Tests: Oukloof Dam 6 m deep and flat, 8 cm under its shore's ground; the Defender floods driving into it at 0.88 m;
  28 dry river beds sand and not water; Zeekoevlei 4 m above the sea, not the sea. Moved: the cape's map image +9600
  sea-blue pixels (lakes) and -560 dirt; the N2 drives' worst vertical 0.381 -> 0.372, 1.125 -> 1.135 m/s2 (a canal by
  the N2 near x -6 km is carved inside the drive's 64 m physics tiles: Jolt's heightfield quantises a tile by its
  range); the R407 plan 1.164 -> 1.177 (its 8 m height samples see two town dams' banks beside the road); the ice-wheel
  and elk lines in the third decimal / a cone are codegen (the same with the old early return in wade()).
- Numbers (Medium 1080p, interleaved runs): Oukloof 60 fps GPU 11.0 vs 10.9 ms; Zeekoevlei filling the view 60 fps,
  GPU 15.0 vs 13.0 ms (the alpha-to-coverage water); no new hitches (spikes 3-4 in both). Load +0.1 s on each map.

Gaps:
- No depth tint of a lake's bed (fs_terrain's is the sea's level only): the bed is mud under the water's 60-100 %
  cover. No flow, current or waves of their own on rivers; levels are guesses from a 32 m DEM (a dam's real level
  varies; intermittent dams are drawn full).
- Rivers in gorges are slots with 1:1 walls; where OSM's line runs up a valley side of the DEM the river is hidden
  (puddles where it's partly cut). Confluences meet at whichever is nearer, a small step in the water between them.
- ponytail: all water meshes resident, one detail at every range; LakeNode's 16-bit ids (65534 lakes a map).
- Streams, canals and furrows aren't water; bridges over rivers now have water under them where the river is mapped.

## Overlanding (direction, 2026-10-13)

The user: "I'm definitely thinking overlanding. Most of the other types have been overdone." Trail
challenges, waypoint runs and recovery puzzles are taken; the essence here is endurance, "sometimes
even boredom", in the spirit of Flight Simulator and Euro Truck Simulator.

### The loop
Plan a route on the Tab map -> load the truck (fuel, water, spares, recovery gear: weight and space)
-> drive the stages while fuel, water and daylight run down -> make camp at dusk, or push on in the
dark -> resupply at towns and farm stalls -> things go wrong (punctures on sharp rock, overheating
crawling in low range, a flooded engine). What the sim already makes honest: fuel from the engine's
torque x rpm, payload as real mass and centre of gravity, tyre pressure, surfaces, wading, time of day.

### Time: real, Flight Simulator style (not ETS's 1:20 map and ~15x clock)
The maps are real 1:1 terrain, so time stays 1:1 by default and the player sets the pacing:
- **Autopilot on roads** (the user's idea; parked 2026-10-13, risky hands-off: a puncture with nobody driving): the existing pure-pursuit follower (`courseAutopilot`)
  on a road polyline, so tar and gravel transit can be handed over and off-road is always hands-on.
  It drops out and wakes you at junctions you didn't plan through, low fuel, a fault or anything in
  the way. Needs roads: OSM (M7 stage 7) becomes part of this direction.
- **Sim rate** 1x-4x (physics ~0.05 ms a step, 4x ~3 ms a frame), allowed only when it's safe
  (on autopilot, or on easy ground).
- **Sleep at camp** skips the night, only once camp is made.
- **Save and resume mid-journey.**
- The boredom worth having is good company: wind, the engine settling into a cruise, light moving
  over the mountains, maybe a radio. Content effort goes there rather than into time tricks.

### First slice (cape map)
1. ~~**Fuel**~~ ✅ (2026-10-13): `engine.fuelTank` (Defender 75 L, verify; LC79 SA single cab 180 L as
   2 x 90 L per SA dealer listings, Australian trucks have 130 L, verify) and `engine.displacement` (2.4,
   4.5 L). Burnt from the engine's indicated work: (brake torque + the curve's motoring drag + a base
   friction of 2.4 bar FMEP x displacement) x omega / (0.42 x 42.6 MJ/kg), 0.835 kg/L; cut on overrun
   (above idle + 250 rpm, throttle off) and at the limiter, so torque is untouched (test numbers identical).
   Measured (vehicle_test, flat strip, rock as tarmac): Defender steady 80 km/h in 6th 9.5 L/100 km (real
   ~9-11; 11.1 combined), idle 0.87 L/h (~0.6-1.0); LC79 80 km/h in 5th 12.5 L/100 km (real ~12-14
   combined), idle 1.41 L/h (~1.2-1.8); coasting in gear 0. Dry: torque fades over 1 s, it stops and
   won't crank; dashboard E-1/2-F bar in the speedo, LOW FUEL lamp under 10 %, "OUT OF FUEL"; HUD stats
   line shows L and L/h. R (restart) refills, shift-R doesn't; `t:f<litres>` event. Kerb mass already
   counts a full tank, so the body doesn't lighten as it burns (63 kg of 2 t; skipped).
2. **Payload:** load items (jerry cans, water, tent, recovery kit) as masses at positions on the body,
   chosen before setting off; mass and centre of gravity follow (jerry cans empty as you drive).
3. **Places:** real fuel stations from OSM (amenity=fuel, imported with the place names) on the map.
   Refuelling: stop close by and press a button (at most a short cutscene later), nothing fancier.
   Towns as map labels.
4. **One journey:** Cape Point to Bloubergstrand off-tar where possible; running dry is a real failure.
5. **Save/resume** of the journey state (position, fuel, load, time of day).
Then: roads from OSM and the road autopilot, sim rate, camp and sleep, faults, water and food.
Drive anywhere (see Ideas) is worth it once this loop is fun and a map starts to feel small.

### Traction control strength (2026-10-13)
Owner: the Puma's ETC is "far less effective in axle twisters. The amount of torque the brakes can hold
back is limited", and "a little momentum will have the traction control carry you through, but if you
stop dead in an axle twister and try to take off, it struggles a bit." ETC now brakes through a
modulator: pressure ramps over `aids.tcRampTime` (0.7 s) to at most `aids.tcMaxTorque` (900 Nm a
wheel), and lets a wheel flail to `aids.tcMinSlip` 1 m/s of tread speed before it bites. Then the user:
"still probably too strong". Severe twister now: creeping at part throttle it stops; at 6 km/h with full
pedal it carries through; stopped dead at the worst spot and floored it takes ~7 s to make 8 m (3 s
elsewhere). The cap alone is a switch (600 Nm never gets going there, 1200 needs nothing); the slip and
ramp are what make it struggle. One wheel on ice climbs 8.5 m in 5 s (was 10.9). Tune by feel.

### Virtual ECU ✅ (done 2026-10-13)
The user: a per-vehicle "virtual ECU" in the vehicle JSON; the Puma's fly-by-wire pedal doesn't map 1:1
to fuelling, and low-range first has a crawler; a 1960s Land Rover passes the pedal straight through.
Today the ECU is implicit in `drivetrain()` (idle governor, speed limiter, fuel cut). Planned shape:
```json
"ecu": {
  "pedalMap": {"high": [[0,0],[0.5,0.4],[1,1]], "low": [[0,0],[0.5,0.25],[1,1]]},
  "idleRpm": 750,
  "crawl": {"range": "low", "gears": [1, "R"], "rpm": 1100, "moving": true},
  "speedLimitKmh": 132
}
```
- Puma behaviour (owner reports, no Land Rover spec found; verify): idle raised to ~1100 rpm in
  low-range 1st and reverse, only while moving (stationary stays ~750-800); low range switches the
  pedal to a long-travel map for gentle off-road power; any pedal input overrides the crawl
  (defender2.net post5030/post468462, aulro.com "idle jack dangerous low range reverse puma").
- LC79 (VDJ79, 1VD-FTV): drive by wire too, but no crawl/idle-up found for the manual (Toyota's
  Crawl Control is on autos like the 200/Prado, not the 79); the factory pedal map is lazy, little
  output in the first ~30 % of travel (70seriesstore.com, aftermarket marketing - verify); no low-range
  map found. So: one pedalMap with a soft start, no crawl, no limiter (speedLimitKmh 300 today).
- No `ecu` block: the pedal is the throttle/fuel rack, no limiter or crawl; idle from the engine's
  idle screw/mechanical governor (`engine.idleRpm`), so a clumsy clutch stalls it. ABS/TC stay in `aids`.

Built: `ecu` block read whole by `readEcu` in sim.cpp (what it leaves out isn't fitted: straight pedal, no
crawl, no limiter; no block = mechanical, `VehicleParams::ecu` false). `ecu.idleRpm` is the same field as
`engine.idleRpm` (ECU files keep it in `ecu`, saving moves it there); `speedLimitKmh` moved from `engine`
to `ecu` (0 = none; the old key now warns as unknown). `simPedalDemand()` maps the pedal (straight without
an ECU); the limiter caps the demand. Crawl: pedal, brake and handbrake released, in a crawl gear/range,
and with `moving` the wheels turning the engine faster than idle - 200 rpm (where the auto clutch starts
biting from their side, ~1 km/h in the Puma's low 1st); the governor then targets `crawl.rpm`. The brakes
cancel it because through the auto clutch the governor's full torque in low out-pulls them. Mechanical
engines use the same proportional idle governor (a mechanical diesel's governor holds idle too). The
governor's full fuel under idle doesn't save it from a load past the curve: in manual the clutch can drag it
under `engine.stallRpm` (see Drivetrain, load stalls); the crawl, pedal released, never lifts the clutch.
HUD top line shows "crawl" after the rpm (`SimStatus::crawl`).
- Puma pedal maps (guess, tune by feel): high `[[0,0],[0.25,0.15],[0.5,0.4],[0.75,0.7],[1,1]]`, low
  `[[0,0],[0.25,0.08],[0.5,0.2],[0.75,0.45],[1,1]]` (half the demand at mid pedal); idle 750, crawl
  low [1, R] 1100 moving, limiter 132.
- LC79 (guess, tune by feel): `[[0,0],[0.3,0.08],[0.5,0.3],[0.75,0.65],[1,1]]`, idle 650, no crawl, no limiter.
- Tests: Puma low 1st crawls at 2.64 km/h (1100 rpm through 5.443 x 3.269 x 3.54: 2.65), low R at 2.91
  (2.93), idles 750 stopped in gear and in neutral, brakes stop it; LC79 in 4L 1st idles along at 650.
  Moved numbers: partial-throttle runs only (moguls with TC -51.0 -> -53.9 m, RTI 517 -> 507, crest
  grounding 1015 -> 809 steps, auto-box hunt 4 -> 3 shifts, LC79 top speed 158.3 -> 157.5 from changed
  state before its wheelspinning run); full-throttle figures (0-100, limiter, climbs) unchanged.

## Roads, autopilot and traffic (plan, 2026-10-13)

From OpenStreetMap, per map, imported offline like places. Stored as a network, not lines: junctions
shared between ways, and per way class, surface, name, oneway, lanes, maxspeed (OSM tag, else a
per-class default), bridge/tunnel; stop / give_way / traffic_signals nodes; `map.json` driving side
(left for South Africa and Lesotho). Cape Town's suburban streets are filtered out at first.
1. **On the map** (done 2026-10-13): `tools/import_roads.py <map>` writes `assets/maps/<map>/roads.json`
   (format in the tool's header: graph nodes at junctions / dead ends / attribute changes / map-edge cuts,
   edges with their polyline simplified to 1 m (3 m before smooth curves), positions to 0.1 m, shared way attributes: ref, name, class, surface
   paved|gravel|dirt, oneway (a -> b), lanes, maxspeed (OSM's, else an SA per-class default), bridge,
   tunnel, roundabout, layer (a bridge's, else 0; added for stage 4); stop / give_way / signals / mini-roundabout
   controls with their edge).
   Which roads, per map in `map.json` `"roads"`: `"classes"` (default motorway, trunk, primary, secondary
   + their links: works anywhere on earth), `"refs"` (a regex on ref tokens, any road class:
   `^[NMRP][0-9]` on the SA maps, because the class rule alone misses 141 km of the cape's M routes tagged
   tertiary / unclassified, some gravel), `"include"` (refs, names or `way/<id>` on top; unused so far:
   at Sani the pass, the border post and Lesotho's A14 / A31 are all primary, and OSM has no P318).
   Cape: 2297 km, 9374 nodes, 11266 edges, 2747 controls, 610 KB (210 KB gzipped); Sani: 16 edges. Since
   smooth curves (1 m, 0.1 m): cape 9389 nodes, 11285 edges, 849 KB (314 KB gzipped); Sani 9 KB.
   `worldRoads()` loads it with the map (~30 ms on the cape); the maps draw it as chains (edges of one
   style and route joined through junctions, built at load): casings, then gravel tan, numbered routes
   yellow, N routes / motorways / trunks orange-red, route shields when zoomed in. `map.json`
   `"driveOn"` (default left). Open: other countries' route numbering (refs) — the class rule is the
   fallback; urban speed defaults (60) aren't told apart from rural yet.
   *Zero-length loops (2026-10-17):* a closed way touching the network at one node (Outa Lappies Circle) came out
   of the importer as a node-to-itself edge with no points: Douglas-Peucker measured every point against a zero-length
   chord. smoothRoads made each a one-point edge and buildShape read past its buffers, so the road heights round the
   7 on Swartberg, and the ground and buildings levelled on them, came from whatever memory followed, new each load
   (vehicle_test's buildings.bin check failed now and then by up to 150 m; found with AddressSanitizer). The loader
   now drops zero-length self-loops (controls remapped) and the importer keeps a loop's shape. Swartberg's roads.json
   isn't regenerated yet: a fresh fetch also re-traces the R328 and loses 2 street controls (check those first).
2. **In the ground** (done 2026-10-13): `world.cpp` "roads in the ground".
   - *Profile* at load (on the pool, cape 11266 edges in ~75 ms, Sani 3 ms): each edge resampled every
     ~4 m; the DEM under the centreline low-passed (a 52 m box twice), grade-limited (motorway/trunk 8 %,
     other sealed 12 %, gravel/dirt and names with "Pass" 25 %) as the closest profile within the grade
     (mean of the highest one under it and the lowest over it), then kept within 4 m of the ground 16 m
     either side at up to twice the grade (30 % at most), else midway. Edges are profiled twice: free,
     then pinned (a ramp over the edge) to junction heights = the mean of the free profiles' ends, so
     connected edges meet. Tunnels don't carve; bridges span (stage 4: not carved, their approaches are).
   - *Carving* (`roadSample`): segments indexed per 64 m cell (those within half width + 25 m, by true
     distance); inside the half width (lanes x 3.5 m / 2 + shoulder 2.5 m freeways, 1 m other sealed;
     gravel 2.75 m a lane + 0.5 m; lanes from OSM, else 1 oneway / 2) flat at the profile, then a smoothstep
     back to the ground over a batter of 2.25 x the cut/fill + 1 m (~1:1.5), capped at 25 m, never narrower
     than 1.5 x the caller's spacing; carving fades out from 16 to 64 m spacing (none on the coarse LODs).
     Overlaps (junctions, a hairpin's legs, parallel carriageways): the strongest influence carves, to the
     roads' heights weighted by influence / distance^4. Detail noise: none sealed, 35 % on gravel.
   - *Surface:* `kTarmac` (mu 1.0, rolling 0.012, no sinkage or dust, map colour dark grey) inside the
     half width of sealed roads, gravel/dirt on unpaved ones; `worldSurface(x, z, false)` is the ground
     without roads; `worldRoad(x, z, spacing)` the road share of a spacing-wide footprint. Terrain: a 7th
     blend weight in the vertex's spare float, tarmac = the gravel texture's grain, grey and dark
     (stage 3 replaced it); unpaved roads took the earth texture so they show on Sani's scree.
     No grass (fading back over 2 m past the edge), no scenery within 3 m of the edge; trees beyond are fine.
     The Tab map keeps the natural surface (roads are drawn over it).
   - *Numbers:* cut/fill at the centreline (cape) median 0.2 m, 99 % 2 m, 99.9 % 6 m, max 41 m (Chapman's
     Peak, below); Sani max 9 m. worldHeight ~120 ns on a road vs ~100 off (vehicle_test); a 65 x 65
     physics tile 0.40 -> 0.5-0.6 ms on roads, 0.9 ms in the city centre; a leaf render node's world calls
     0.68 -> 1.0-1.1 ms (1.6 city). Cape Medium driving the N2: 60 fps, GPU 9.8 ms (9.8 before), High 30
     capped, 19.1 ms (19.9); no new hitches (the spikes left are scenery colliders and bgfx stalls, both
     builds), no physics tile stalls while driving. Memory ~8 MB on the cape (4 MB the cell offsets).
   - Tests: flat across the N2's lanes (0 cm), continuous round 400 junctions/seams (a bisection step
     test), N2 grade 1.1 %, Chapman's 11 %, Sani 26 % (25 % + gravel bumps), tarmac / gravel where tagged,
     a Defender at 100 km/h on the N2 (0.13 m off the line, 0.4 m/s^2 vertical at speed), up Chapman's
     at 50 and Sani's switchbacks at 25 km/h, a worldHeight microbenchmark.
   - Screenshot spawns (`--map cape`, `OFFROAD_EVENTS` `t:x,z,heading`; a teleported truck sits in
     neutral and rolls on a grade): N2 straight across the Cape Flats `-5583,3964,65`; M3 `18983,2767,12`;
     N1 interchange by the Waterfront `17831,16539,90`; Chapman's Peak `25977,-45,123`, its cliff
     section `27064,-1470,171`; Sani (`--map sani`) switchbacks `-447,-204,136`, `-1210,-856,63`.
   - Gaps: OSM's line and the 32 m DEM disagree by tens of metres on Chapman's Peak's cliff section (the
     centreline "drops" 100 m in 180 m): the road there sits on 20-40 m fills and steepens to 24-35 %; its
     gallery (tunnel, 185 m) isn't carved, so it is cliff. (Grade-separated crossings without a shared
     node blended into a ramp between the two profiles, which launched both cars ~9 m on the N2 at ~(-3670, 4870):
     fixed by stage 4's bridges.) The Copernicus DEM is a surface model: in the city the roads cut
     ~10 m through building bumps. No camber, no per-way width tags, (tarmac has no texture of its own: stage 3's paint, below),
     worldSlope is still the DEM's (the road's own surface wins on it, the batters keep the DEM's rules).
3. **Visible** (done 2026-10-13): drawn by the terrain shader, not ribbons (`fs_terrain.sc`, `terrain.cpp`).
   - *Method:* every terrain vertex carries its nearest road's frame (`worldRoad`'s `RoadPoint`: cm across,
     + on the kerb side by `driveOn`; dm along, wrapped at 3240 m, a multiple of the dash periods) and a code
     (lanes, oneway, unpaved, half width x 8, a 0-7 junction fade). Distance from a straight line is linear,
     so the interpolated frame is exact per pixel at every LOD: crisp edges and lines at 1080p, no z-fighting,
     the geomorph and the shadow cascades for free, no extra draw calls or meshes. Lines are box-filtered by
     the pixel footprint (`fwidth`), dashes go to their mean once a pixel spans a period, so far roads fade to
     their mean colour without shimmering. "Nearest" is the most inside road (distance past its edge), so a
     link doesn't take a freeway's shoulder. Where a triangle spans two frames (junctions, carriageways whose
     surfaces overlap) the frame's gradient isn't ~1: no markings there and the road's extent falls back to
     the blend weights. Ribbons were the alternative: they'd need to follow the carving at whatever LOD and
     morph is drawn (or bias against it), their own shadows and junction sorting.
   - *Look:* asphalt from the gravel texture's grain, grey, in noise blotches, oil down each lane's middle.
     SA markings: yellow edge line on the kerb side (both edges of a two-way road), white on a oneway's median
     side, white lane lines 3 m in 12, a two-way road's centre 3 m in 9 (solid on 4+ lanes); none within
     2.5 half widths + 5 m of a junction (3+ edges; the paint, below, replaced this). Paint is retroreflective: it adds the headlights' light
     back at night. Gravel roads: compacted tan wheel tracks down the crown, loose stones between and along
     the edges (the twin-rut look; OSM tracks aren't imported, so no separate track style).
   - *Numbers:* the vertex stays 40 bytes (normal as int16 x4, frame int16 x2): at 52 bytes it cost 0.6-0.9 ms
     GPU on its own (every 8 bytes ~0.35 ms here). The road shading itself ~0.1 ms. Cape Medium driving the N2:
     GPU 9.41 vs 9.18 ms (9.09 vs 8.89 in another pair), 60 fps; High 18.0-18.3 vs 17.8, 30 capped; the N1
     interchange (Medium, driving) 10.26 / 10.33 vs 10.02. No new hitches (scenery colliders and bgfx stalls,
     both builds; one run showed 4 bgfx stalls of 60 ms, not reproduced in two more). Node builds: one more
     hypot per vertex.
   - Tests: the N2's frame 3 m either side of the line (across +/-3 m, along, half width, no junction).
   - Gaps: (the kinks at OSM's vertices on bends: smooth curves, below); (grade-separated crossings blending into one surface,
     their lines bent across it: stage 4's bridges); (parallel one-lane ramps that overlap, the N1's Waterfront bridges, lost some
     dashes: gone since stage 4, their decks have their own frames; on the ground beside them both median lines show);
     (junctions unpainted, urban roads with rural yellow edges, tarmac without a texture of its own: the paint, below); no gore
     chevrons or arrows; no wet sheen, no kerbs; right-hand traffic would want the yellow on the median side.
   - *Paint* (done 2026-10-15; `world.cpp` paintRoads / worldRoadMarks, `terrain.cpp` roadStyle, `fs_terrain.sc`).
     *Junction mouths:* at each junction a road meeting another at 30-150 deg stops its lines where the other's surface begins
     (its half / sin + this one's half / tan of the angle, + 0.3 m; at most 2.5 half widths + 5 m, which merges and diverges
     get); the through road (one carrying straight on, of the junction's highest class) has no mouth: its lines run on, and
     the minor road's frame (the most inside one) takes its edge line across the mouth, so that breaks there by itself. The
     frame's along is now m from the nearer mouth (min of the two ends: mirrored halfway on an edge with two; an end with
     none from 6 m before its node, below), so lines end crisply square to the road at it and dashes are laid out from it, as painters do.
     *Stop and give-way lines:* a solid white bar 0.5 m deep across the approaching lanes (kerb side; a oneway's all) at the
     mouth, the lines ending in it: on a minor road (lower class, or a T's stem), a give-way (0.6 m dashes in 0.9) into a
     roundabout; OSM's stop / give_way / traffic_signals within 40 m of the end win, signals at the node itself give every
     approach a stop line, a stop or give_way at the node goes to the minor roads. None at merges (another road within 30
     deg), on a oneway leaving, on gravel. Cape 1845 stop and 151 give-way lines, Swartberg 735 and 1.
     *Built up:* an edge is urban with 4+ buildings and 30 a km (centres within 50 m of its line; houses on both sides run
     ~100 a km): no edge lines, lane and centre lines kept (SA's yellow edges mark rural roads and freeways). Never motorways
     or trunk roads. Cape 805 of 2320 km, Swartberg 42 of 824 (Prince Albert's Church Street and the R407's entry to town).
     *Tarmac:* the wheel paths either side of each lane's oil line 13 % darker (their mean once a pixel spans the lane), and in
     14 % of 6 m lane cells a box-filtered rectangle of patching, newer (darker) or older (paler), square to the road.
     *Encoding:* the vertex stays 40 bytes: lanes 0 now means no lines (town streets and yards), the style byte's top 3 bits
     carry the line at the mouth ahead (0 none, stop / give way x kerb side; passed apart from the code, as it flips halfway
     along a road), the half-width byte's top bit urban (half x 8 fits 7 bits, widest 118).
     *Numbers:* paintRoads at load ~20 ms on the cape (one pass, the urban count most of it), 2 ms Swartberg. GPU, interleaved A/B of the old and new fs_terrain (same C++), Medium,
     the machine under outside GPU load (other builds; ~27 fps from the CPU side): N2 13.50 / 13.36 vs 13.59 ms (min), the
     N1 Waterfront ramps 14.08 / 15.08 vs 14.29 / 14.31, a Cape Flats T junction 19.12 / 19.26 vs 19.64 / 19.05: within the noise.
     *Seams at nodes (2026-10-15):* Prince Albert's Church Street where gravel streets meet it showed a pale patch with a
     stepped outline and soft blocky steps along the tarmac's far edge (not the ground: worldHeight smooth there, under 0.3 m
     in 1 m, no pad near). Two paint causes. (1) An end without a mouth (the through road, two edges joined, a dead end)
     counted along from the edge's a end, so at every node a road carries on through, along jumped by an edge's length
     (Church Street 0.4 -> 69 m): fs_terrain dropped the frame in each triangle across the seam, its edge the 3x3-blurred
     weights' (soft, blocky) and no lines there. Now such an end counts from 6 m before its node (the middle of a centre
     line's gap), so the two edges mirror into one pattern: nodes with an along jump on a road (12 m round them, same
     way, > 3 m in 1 m) 627 -> 211 of 831 on Swartberg, 3638 -> 2100 of 9107 on the cape (the rest real mouths). (2) Near a minor road's mouth its frame (the most inside) owns vertices on the
     through road's tarmac, and the frame's unpaved bit painted gravel over them, out to the frame's triangle-stepped
     boundary: the colour is now the blend weights' (worldRoad's surface, tarmac where both cover), the frame's only where
     they fade out, so a gravel street's mouth fades onto the tarmac like spilt dust. 142 of 831 Swartberg nodes had a
     gravel frame on tarmac (or the reverse), the cape 2. Test: Church Street's verge across the seam, along steps 0.98 m
     (was 69). Left: a corner's few triangles where two roads' frames meet still take the blurred weights' edge.
     *Tests:* the N2's frame has no mouth and isn't urban; Klipfontein Road Ext's T into New Eisleben Road has a stop line,
     its mouth 19 m on, the through road none; Prince Albert's Church Street urban, the R407 3 km south not.
     *Screenshots* (Medium, 10:30): Prince Albert's Church Street `--map swartberg` `-10243,8395,12`, a gravel street into it
     `-10207,8417,-77`; the T `--map cape` `5374,9073,71`; the N2 `-5583,3964,65`; the ramps `17831,16539,90`, `17829,16640,180`.
     *Gaps:* urban is per edge (a farmstead on a short edge counts as town; OSM's place polygons if that shows); the stop
     line sits square to the approach (a skewed junction's mouth isn't); no "STOP" lettering, yield triangles, gore chevrons,
     turn arrows or a solid centre line before the stop line; the through road's centre dashes run across the mouth (as in
     SA) but at a crossroads of equals both have mouths; a stop or give_way at a junction node goes to the minor roads.
   - *The look (2026-10-17; the user: "the roads are quite a mess visually in places")*, `fs_terrain.sc`. *Gores:* between a
     ramp and its freeway (the N1 at (14843, 17137), the M5 interchange) a muddy streak ran up to the nose, sometimes inside
     the asphalt: another road's surface came in through the 3x3-blurred blend weights as a soft 0.75-1 ramp, a metre or
     two of verge smeared over the tarmac. Now it is the weight's 0.55 contour, a pixel wide (as the frame's own road and a
     proving ground's tarmac were), the weight itself only once a pixel spans the blur (far off, and a narrow road on a
     coarse level): the verge wedge between the two is crisp down to the nose, and a wedge narrower than ~a metre is paved.
     *Asphalt:* the gravel grain's 15 m copy in 2 m blotches of wear, squared, read as camouflage from a few metres up; now
     the grain fine and low in contrast (the texture at 2.25 and 5.7 m, two unrelated repeats, +-15 %), weathered +-12 %
     over 20-70 m, the wheel paths and patches as before (the patches 0.82 / 1.12, were 0.7 / 1.2 on the mottle).
     Sheets (`tools/ctl.py circle`, High): `.cache/ctl/nose0.png` -> `nose1.png`, `gore0.png`. Gaps: no painted gore
     (chevrons, the solid edges converging to the nose: it would want both roads' frames at a vertex), no nose barrier.
   - *Smooth curves* (done 2026-10-14; the user: "I think we need to do something about the angular roads").
     Every bend was a chain of straight segments: corners in the edges, the lines and the carving. Fixed once in
     the shared geometry: at load (`world.cpp` `smoothRoads`, before the profiles) every corner of every edge
     becomes a circular arc tangent to both its segments (constant curvature, as roads are laid out, and what
     the road driver will follow; no Catmull-Rom overshoot), sampled to a 10 cm chord error (pieces of
     sqrt(0.8 R): ~2 m at R 5 m, 6 m at 50, 20 m at 500). Its tangent length is at most half of each segment
     (all of one that ends at a junction) and keeps the arc within the road's half width of OSM's vertex, so
     hairpins stay as tight as OSM draws them. Nodes where exactly two edges meet (attribute changes, a ring's
     start) are rounded like any vertex and move to their arc's middle (both edges end there, the tangent runs
     on); junctions (3+), dead ends and map-edge cuts stay put, each edge leaving on its own tangent. So
     carving, surface, keep-clear, the markings' frame (dashes evenly spaced along the curve) and the maps all
     see one centreline. Load, not import: roads.json stays OSM's data and the curve can be retuned without
     Overpass; the importer instead keeps more of the shape: Douglas-Peucker 1 m (was 3 m: a curve's chords cut
     it by up to 3 m, and so would the arcs), positions to 0.1 m (whole metres zigzag a bend's short segments
     by up to ~10 degrees, which the arcs would follow). The maps thin the chains back to 1 m (a quarter pixel
     at their closest zoom).
     *Numbers:* cape segments 20290 -> 82892, cell entries 156k -> 379k (~+4 MB, ~12 MB for roads); roads at
     load (smoothing, profiles, index) ~73 -> ~88 ms (the 1 m data alone ~78). roadSample now
     skips segments past the widest batter their profile range allows before touching the profile (exact),
     and keeps the half width in the segment. worldHeight on the N2 line (vehicle_test) 117-119 -> 118-130 ns
     (unsmoothed 1 m data 115-122); across a Chapman's Peak bend 165-174 -> 210-221 ns (+30 %: a bend's
     dense arcs, ~15 segments listed and ~5 in reach vs 7 and 3): a physics tile there ~0.7 -> ~0.9 ms on
     the pool. In game (Medium, interleaved A/B, the machine under outside GPU load): N2 drive GPU 12.0 / 10.6
     (main) vs 11.3 / 11.1 ms, Chapman's 11.0 / 10.4 vs 10.7 / 9.9; spikes are bgfx stalls and scenery
     colliders in both, no physics tile stalls. Maps: minimap roads 0.065 -> 0.075 ms a frame, Tab map
     0.67 -> 0.81 ms. Corner off its neighbours' chord (cape, worst): OSM 27 m -> 0.40 m, through attribute
     nodes 186 m -> 0.40 m; furthest from OSM's line 3.9 m (a freeway's sharp vertex, within its half width).
     Screenshot pairs: Chapman's dog-leg (25977,-45) is now one sweep; the N1 loop ramp is round, not an
     octagon; overhead bends (26320,1605), (27065,-1559).
     *Tests:* every point of every cape edge within 0.5 m of its neighbours' chord, also through the
     attribute-change nodes; junctions unmoved; within 9.6 m (the widest half width) of OSM's line; the
     stage 2-3 tests unchanged (Chapman's / Sani found by length now: the arcs changed the point counts).
     *Gaps:* a bend's cost in roadSample (above; arcs as primitives instead of their samples would bring it
     back if it matters); (junction approaches keep OSM's own last segment: stage 4's junction fillets round the
     corners they make with the crossing road);
     OSM's own noise (a 1 m wobble mapped as points) is followed, not faired; a vertex turning back on itself
     (> 177 deg) stays a point, and a sharp V where two ramps join only gets the half-width-capped arc.
4. **Details:** bridges and junction geometry (done 2026-10-15, below), kerbs, junctions' paint, signs. No tunnels.
   *Bridges and grade separation* (`world.cpp` separateGrades / buildBridges, `terrain.cpp`, `sim.cpp` updateBridges; the
   user: "The overpass/intersections are indeed quite broken").
   - *Data:* every crossing of two edges without a shared node on the cape (444) and Swartberg has a bridge or tunnel
     flag on one of them, so the flag decides; OSM `layer` (imported for bridges only: elsewhere it would just split
     edges) orders the cape's 3 bridge-over-bridge crossings. roads.json regenerated from the cached Overpass data
     (cape +4 nodes where a bridge's layer changes; Sani's has no layer and needs none).
   - *Profiles:* a bridge isn't carved: its deck runs straight between its ends (a node between two spans sits on the
     line between the bridge's ends; a bridge's own DEM ends don't vote in a junction's height where a road on the
     ground meets it). Over each road it crosses it crests to clear it (5.5 m over freeways, 5 m over others, plus a
     1.2 m slab) across that road's width / sin(crossing angle) + 12 m, falling away at half its grade. Where that is
     higher than the deck's ends, they rise, and the roads from them ramp down at half their grade until they meet
     their profile (the approach embankments; a ramp terminal rises with its bridge, the next node too if a ramp
     reaches it), relaxed over the graph; a few rounds, as a lifted road may itself pass under a bridge. The roads
     under keep their own profiles. The lifted profiles are rounded into ~50 m vertical curves (two 24 m boxes),
     continued through each node into the edge that carries straight on (within 30 deg), so both sides of a bridge's
     end, and the through road at a ramp terminal, round the same curve. Ground under a deck is capped below its slab
     (the DEM is a surface model: it has the bridge in it; the approach's fill nose, a spill-through abutment, meets
     the deck's surface at its end and drops to the underside within 4 m), the cap rising 1:2 past the parapets and
     3:10 past the ends so the ground has no step. Roads blend by influence^2 / d^4 now (was influence / d^4): a
     batter that barely reaches fades in (a road 6 m off at 1 % took a third from an embankment 13 m off).
   - *Geometry:* per bridge, quads at every profile sample: the road surface (drawn by fs_terrain with the road's frame
     and style, so the approach's asphalt and markings run on), a 1.2 m slab, a 0.4 x 0.9 m concrete parapet each side,
     the ends closed; piers every <= 30 m (moved up to 12 m to stand clear of the roads below, else left out: the
     N2's go in its median and verge), an abutment wall at each end where the ground falls away. A 1.5 m lip past each
     end on along the end's slope, 25 cm under it: a tyre (one deepest contact each) took the slab's edge flush with
     the road for a wall (the title's Corolla stopped dead on Chapman's Peak's bridge). Concrete is vertex-coloured
     (fs_lit), merged per 1 km tile, drawn within 6 km, casting shadows on the roads below.
     *Concrete (2026-10-17):* the piers were flat wall slabs and the decks plain boxes. A pier is now a crosshead (0.7 of the
     deck's width, 1.2 m deep and thick) on round columns (16-sided, 0.6 m radius, a pair under a two-lane deck, one under a
     narrower ramp's; a wall still where there's under 2.2 m of room, and the abutments); the slab's edge beam stands 0.2 m
     proud of the parapet's face, so the deck has a shadow line along it. Parapets only where the deck stands clear: none
     from either end in while it is within 1 m of the ground 2.5 m out from its edge (an approach at grade has none), nor
     where a parapet's foot is on another road's surface or on another deck at about its height: two one-lane bridges side by
     side (the M5's and its link's over the N1 at (15540, 16970), 9 m apart and 8.5 m wide) laid their inner parapets, lips
     and ends across each other's lanes. Without one the slab keeps its 0.4 m ledge at road level. Same mesh for the
     colliders. Sheets: `.cache/ctl/m5n1_0.png` -> `m5n1_2.png`, `top.png` -> `top2.png`, `spine.png`.
   - *Physics:* one static MeshShape per bridge (deck, parapets, piers; tarmac or the road's surface), local to its
     corner, added within 2 tiles of the look-ahead and dropped past 3 of the truck, like the ground tiles; the ground
     under it stays the heightfield. simPlace sits on a deck where one spans (world.h worldTopHeight), simRecover and
     simApplyParams on whatever the truck was on; the title's path reads the decks; no scenery under or within 3 m.
   - *Numbers (cape):* 634 bridges, 191 over roads, 2239 roads ramped up to them; 125k quads (GPU 2.3 MB of decks,
     ~15 MB of concrete; ~10 MB of meshes kept for the colliders). Roads at load ~90 -> 110-120 ms (the crossing
     search and the geometry on the pool; 200 single-threaded). Spine Road over the N2 (the repro): its ends were 2 m
     over the N2 by the DEM, now 5.7 m clear, the junctions either side raised with it. Medium at the overpasses and
     the N1 Waterfront interchange: 60 fps, GPU 9.7-10.6 ms (the N2 drive measured 9.4-12 ms before). Swartberg: 38
     bridges, all over rivers and gullies (none over a road): decks at their approaches' heights on short piers.
   - *Tests (vehicle_test):* the N2 through the repro at 110 km/h, Defender and Corolla: on their lane, upright, body at
     most 1.26 / 0.72 m over the road (a launch would show), 0.9 / 1.3 m/s^2 vertical; the N2's grade under the bridge
     2.9 %; the deck's least clearance over it 5.7 m; the Defender over the deck at 80 km/h, 8.7 m over the N2's ground,
     worst 4.3 m/s^2 (at the ramp terminals; 2.7 since the junction geometry, below). The stage 2-3 tests unchanged, but the continuity round junctions
     skips the ground under or within 3 m of a deck (abutment fill meeting the road below, steep by design) and
     Chapman's Peak got gentler (worst 34 -> 12 % over 20 m: its 31 m bridge on the cliff section followed the cliff
     face; now its deck runs straight).
   - *Screenshots* (`--map cape`, Medium, 10:30): the N2 under Spine Road `-3829.5,4797.8,64.9` (and `-3757.2,4832.0,64.1`),
     the deck `-3681.4,4883.5,-21`, the Waterfront ramps `17831,16539,90`; Swartberg's R353 over the river north of
     Prince Albert `-10312,13791,-15`.
   - *Gaps:* (ramp terminals lifted with a bridge blended their ramps' slopes into the through road, and a lower road
     wasn't kept clear of a lifted one's batter: junction geometry, below); the deck is straight between its ends and its crests (no camber, no curve in a long viaduct's
     profile beyond the vertical curves); no bearings, abutments only where the ground falls away (big blank walls); two
     decks overlapping at slightly different heights show one's slab side across the other;
     a road crossing a railway (not imported) gets no clearance; bridges over
     water have water under them inland only where OSM maps the river (Inland water); the colliders and meshes are built for
     every bridge at load (streaming if a map has thousands).
   *Junction geometry* (`world.cpp` buildJunctions, roadHeight, roadSample; done 2026-10-15): the road geometry's rough
   edges at junctions and beside lifted roads.
   - *Fillets:* at every junction (3+ edges) each corner between two neighbouring roads (15-150 deg; not beside a bridge
     or tunnel) is rounded to a kerb radius: towns 6 m, tertiary 8, primary / secondary 10, freeways and their ramps 15
     (the smaller of the two), x tan(half the angle) under 90 deg so a merge's nose stays a nose, and cut to the straight
     each road leaves the node on (bending into the corner by up to 1 m overlaps the fillet, away from it 15 cm). The
     circle tangent to both roads' edges; in the kite node - tangent - centre - tangent the road edge is the arc: tarmac
     (worldRoad's cover and surface), carved (its batter from the arc), its height the two roads' surfaces blended by
     the angle round the centre (each road's own on the radius to its tangent point, so nothing steps there), faded in
     from the kite's sides. The markings' frame (RoadPoint) bends round the arc: |across| - half is m past the arc.
     Indexed in the segment cells as a point at the centre reaching the node. Not where the edges cross behind the node
     (a wide road on into a narrow one).
   - *Through roads and approaches:* at a junction the two edges that carry straight on (within 30 deg, the widest pair)
     are the through road; every other edge is an approach, which near the node is the through road's surface (out to
     the through road's half width / sin(angle) + 1 m, then a 12 m fade into its own profile), so where their surfaces
     overlap they agree. And every edge's profile carries on past its ends at its end slope (up to 8 m) and every
     segment's past its vertices (up to its half width + 2 m, faded back off the road 4 m out): a segment ending at a
     node or a vertex held its end's height, so a point a lane's width off the line took a flat landing (half the
     road's own weight) there, the ramp terminals' bump (27 m/s^2 over 4 m at 80 km/h in Spine Road's lanes, a firm
     4.7 in the Defender's body) and a cm-sized flat spot at every vertex of a graded road.
   - *Batters off surfaces:* on a road's surface (strongest influence ~1, eased in from 0.9) other roads' contributions
     weigh x (influence / strongest)^16, so a lifted road's batter no longer tilts the lanes of one beside it (the N1's
     carriageways at (2150, 20218), one 5 m above the other a few metres off: 2.1 m across the lower one's lanes ->
     9 cm); between the two the slope steepens instead, like a retaining wall.
   - *Numbers (cape):* 4055 fillets, 3942 approaches (Swartberg 1352 / 727). Every road's lanes against its centre
     (every 5 m away from its ends where the lanes' frame is its own, 291k samples): over 5 cm 18725 -> 10153, over
     20 cm 7159 -> 5369, within 100 m of a bridge 825 -> 430 (the rest are OSM overlaps: links merging, widths that
     touch, Settlers Way's link 10 m above its lanes). Roads at load 127-134 -> 139-152 ms (interleaved, a busy machine);
     worldHeight unchanged on the N2 and off the roads, +10-15 % across a Chapman's Peak bend (the approaches' and the
     fillets' checks, the 48-entry blend buffer). The continuity check round 3000 nodes (vehicle_test's is 400): the
     same 17 steps as before (building pads, bridge caps) and one new, two 1.5 m batters crossing at a link junction
     (20298, -7881).
   - *Tests (vehicle_test):* Spine Road's lanes (+-1.75 m) through both ramp terminals, curvature over 4 m at 80 km/h:
     1.6 m/s^2 (was 27); the Defender over the deck 4.7 -> 2.7 m/s^2 (bound 5 -> 3); the corner between Spine Road and
     its ramp: tarmac 3.3 m past where the edges cross on the bisector, a 10.0 m radius, on two more rays its edge
     within 2 cm of the arc; the N1 beside its other carriageway 5 m up, 9 cm across its lanes (was 2.1 m). Other road lines
     moved a little (Chapman's at 50 1.4 -> 0.8 m/s^2; the road drivers' worst off lane within 2 cm; the parked truck's
     wheel loads, the title's Chapman's drives by < 1.5 m); continuity round 400 nodes still 0 steps but the steepest
     slope there 9.3 -> 15.8 (the wall between Strand Street and its lifted link at (20058, 15992), 7 m in ~0.5 m).
   - *Screenshots* (Medium, 10:30, scratch roadgeo/): Spine Road's terminals `-3651,4804,-21` and `-3712,4963,159` (the
     corners rounded), the N1 `2150,20216,96`, Strand Street `20062,15990,40` (the wall), the Waterfront ramps (unchanged).
   - *Gaps:* walls where two roads' surfaces nearly touch at different heights are steep terrain, sawtoothed by the 1 m
     mesh (Strand Street; retaining-wall meshes like the bridges' abutments if they matter); overlapping surfaces (OSM's
     widths, merging links) still blend; a Y with no straight-on pair has no through road (its edges blend as before);
     fillets only on the straight a road leaves the node on (a short first segment shrinks them), none at bridge ends;
     an approach takes a ~12 m vertical curve into the through road's surface; bridge ends keep a small slope kink
     (separateGrades corrects each edge's ends linearly: Spine Road's deck ends ~3.8 m/s^2 over 4 m at 80 km/h).
5. **Road driver** (done 2026-10-15), shared by the player's road autopilot (un-parked, the user: "we need it either
   way") and AI traffic (`roaddriver.cpp`, a `RoadDriver` each; the player's is `roadAutopilot()`).
   - *Route:* Dijkstra by travel time (length / the way's maxspeed, capped at 120) over directed edges, so oneways hold
     and a route never turns straight back along the edge it came in on (no U-turns: a destination behind on a road
     with no way round gets "No route"). From where the truck is (within 6 m of a road's line), the way it faces, to the
     road nearest the point picked (within 1 km).
   - *Lane:* each leg's centreline moved to the kerb-side lane, (lanes / 2 - 0.5) lanes over (3.5 m, 3 in town, 2.75
     gravel; a farm track's middle), on `driveOn`'s side; at each node the last few metres either side are cut and the gap
     bridged by a quadratic Bezier through where the two lanes' lines meet, so a junction turn is one smooth curve (a
     straight chord's kinks were cut by pure pursuit: 1.4 -> 1.1 m off). Then a point a metre.
   - *Speed:* the way's limit; bends at 2.5 m/s^2 lateral on tarmac, scaled by the surface's grip (worldSurface: gravel
     0.6 / 0.9) and by the grip a descent already uses (a 27 % gravel descent into a bend rolled the truck at 40 km/h);
     crests at 3 m/s^2 of lift (8 m-spacing ground, no gravel bumps: at 56 km/h over a Swartberg crest it went light and
     ran off); braking for all of it at 1.5 m/s^2. Stop signs (OSM `stop` on a leg's far end) and the end are live
     targets: it stops, stands 2 s, goes on. Junction turns slow by their curvature (~15-25 km/h for a right angle).
   - *Driving:* course.cpp's pure pursuit (lookahead 4 + 0.6 v m: 6 + 0.6 v cut the junction curves by ~1 m) and cruise
     control, a firm full brake once the target is zero (the cliff section's 30 % let a proportional brake creep).
     The throttle is proportional plus a held part integrating the error within 2 m/s of the target (proportional
     alone settled where its error paid for the drag: 114.4 km/h for 120 in the Defender, 116.1 the Corolla; now 119.8-120.1).
   - *Hands back* (a message over the view): arrived (handbrake on, route cleared), any pedal, the wheel or the handbrake,
     low fuel (< 10 %), off the route by 6 m, the engine stopped or flooded, water over 0.3 m, stuck 5 s, or something
     unplanned (rolled, facing more than 60 deg off the route at speed).
   - *Player:* right-click the Tab map (not a drag) routes there: "Route: 2.5 km, about 3 min", drawn blue on both maps
     with a ring at the end; P (real maps) re-plans from where the truck is and drives it, P again or any control takes
     over; the dashboard strip shows "AUTOPILOT  2.1 km to go". `OFFROAD_EVENTS` `t:dx,z` sets a destination and engages.
     Driving a route yourself it works like a satnav (ui.cpp uiFollowRoute): more than 25 m off it re-plans from where
     the truck is ("Recalculating"; off a road it keeps the old route and tries every 2 s), the end clears it ("Arrived").
   - *Numbers (scratch harness, Defender):* cape Spine Road over the N2 bridge and on through two junctions, 2.5 km in
     162 s, worst 0.82 m off the lane's middle; the N2 east 10.9 km at 115 km/h, nothing past 0.7 m; Chapman's Peak 2.5 km
     to its cliff section, arrives; two routes through stop signs (Kloof Road, New Eisleben Road), stop, wait, arrive; the
     Swartberg Pass 8.9 km (gravel, switchbacks) in 15.5 min, worst 0.77 m.
   - *Test (vehicle_test):* the Spine Road route driven to "Arrived", within 1 m of its lane's middle throughout; the
     Defender and the Corolla settled within 1.5 km/h of 120 down the N2 straight.
   - *Screenshots* (Medium, 10:30): `--map cape` `OFFROAD_EVENTS="20:-3502,4416,-21 22:d-4219,6283"`: the route on the Tab
     map and minimap, left lane onto the N2 bridge, parked on "Arrived"; `--map swartberg` `20:-12230,566,-90
     22:d-11020,-4390`: the pass in the left wheel track.
   - *Gaps:* no punctures or faults are modelled, so none to hand back for; traffic signals and give-ways are driven
     through (no other traffic, no signal state); stop signs without a node shared with the leg's end, or tagged on the
     crossing road's edge, are missed; no U-turns, so no route back the way you face; the start must be on a road; no
     lane changes (always the kerb lane, so a freeway's slow lane, and a two-lane oneway ramp's left lane); turn lanes,
     roundabout yielding and junction priority aren't modelled; speeds come from OSM's maxspeed or the class default
     (urban 60 not told from rural).
6. **AI traffic** (own milestone): many road drivers spawned round the player, gaps, giving way.

## Graphics: breathtaking (plan, 2026-10-13)

The user: "This GPU is weak by today's standards. We shouldn't design around that." High / a future
Ultra target modern GPUs (reference: the user's RX 6700 XT, Windows 11 — needs the Windows port, see
below); this Mac is the floor: Low/Medium stay playable here (Medium ~60 fps), no new hitches.
Ultra's target (2026-10-17): 1080p at 30 fps or better on the Windows box's Radeon 8060S at the worst of the N2
bench (spike_bench.py n2, noon, OFFROAD_VSYNC=0; Khayelitsha's buildings). Ultra is meant for cards like an
RTX 5080 (~2.5-3x the 8060S: 60+ at 1440p), but nobody here has one, so the 8060S floor and the RX 6700 XT
in between are what get measured. The 8060S shares its memory bandwidth with the CPU: an effect that only
blows the budget there (TAA, AO, reflections, big shadow maps) may be bandwidth-bound, not dear on a
discrete card; check before cutting it. Starting point: High runs 93 fps there.
Today: HDR + eye adaptation, a soft-knee tonemap, cascaded shadows, sun x cosine + one ambient
constant, uniform exponential fog. In order of payoff:
1. **Atmosphere** — done 2026-10-13. Hillaire 2020: transmittance (as optical depth, so half floats
   keep a low sun's blue) and multiple-scattering tables built on the CPU per map (sky.cpp, ~0.14 s),
   sky view (192 x 108) and aerial perspective (32 slices of 32 x 32, quadratic out to the view
   distance) rendered from them on the GPU (atmosphere.sh) only when the sun moves ~0.01 degree, the eye
   5 m, or the haze changes. Earth's Rayleigh / Mie / ozone, the eye's altitude (Sani Top's sky is
   darker, its sun whiter); the sky dome, the sun's disc with limb darkening, and every lit surface
   (terrain, scenery, grass, water, truck, dust) take aerial perspective instead of the uniform fog,
   fading into the sky over the view distance's last quarter. View distance is now the far plane:
   24 / 30 / 80 km (Low / Medium / High; was 24 km on all), so Table Mountain shows from the Flats
   and the Hottentots Holland beyond. map.json "haze" scales the aerosols (default 1, Hillaire's very
   clear day; the Cape 5). Twilight is lifted to the old model's brightness (the physical sky at
   -6 degrees is a thousandth of midday's) and the eye adapts up to 5.6 stops in it, 3 at night;
   moon, stars and airglow are the old flat terms on top. Midday exposure keeps sunlit ground as
   bright as before, so the physically darker sky light deepens the shade only.
   GPU (cape N2, 1080p): Low 4.6 -> 4.6 ms, Medium 9.1 -> 9.5, High 17.9 -> 19.5 (80 km view).
   Gaps: the pipeline is gamma-space (sRGB textures used as linear, nothing encodes the output), so
   the physical sky shows ~2.2-gamma darker and bluer than it is (deep navy 90 degrees from a high
   sun) — item 4 should make it linear (done, item 4); ~~far pale-rock faces (the "rock" texture on steep slopes) read
   as snow at 20+ km now that the fog no longer hides them~~ (fixed, item 5); no god rays, no moonlit
   scattering (moon light is flat), the sea grid ends at 80 km.
2. **Sky-lit ambient** — done 2026-10-13: L1 spherical harmonics of the sky (48 directions marched on
   the CPU, ~0.09 ms a frame) and a grey ground (albedo 0.2, lit by the sky and a quarter of the sun:
   a face looking down mostly sees its own shade), so shaded faces get blue sky light and up beats
   side beats down (sky_test). **Terrain sky visibility**: per vertex, 8 horizons from 4 samples out to
   540 m, 1 - sin^2 averaged, carried as the terrain normal's length (no extra bytes). Gap: the
   horizons themselves would also shadow far hills past the cascades at a low sun (needs 8 bytes a
   vertex, ~0.35 ms here).
3. **Clouds** — done 2026-10-14 (not the tablecloth). A tiling RGBA weather map (sky.cpp, 512^2 over
   32.8 km, each channel ranked so its values are uniform: coverage c covers a share c of the sky;
   thickness = (map - 1 + c) / c): R the flat layer's Worley cells ~2 km apart plus value-noise clusters,
   G the volumetric clouds' puffs of three sizes (1.4 km to 300 m) summed and crowded by a few km of
   Perlin noise, B how tall they grow; and a 128^3 RGBA noise (Nubis's base shape, Perlin-Worley worn by
   finer Worley, then Worley at three sizes), both generated off the main thread the first time (~0.6 s on
   every core) and cached in `.cache/clouds.bin` (9 MB: a header with sky.cpp kCloudVersion, bumped with
   the generator, and the sizes; written to a temp file and renamed), read in ~5 ms before the first frame
   after that; sky_test checks the round trip and that a stale or short file is refused. Generated (no
   cache), they and their shadows fade in over 1.5 s when they come up (u_clouds[3].x), and High's march
   takes no history while it has none (not even a 0 x NaN from a new target). They drift on one wind
   (the south-easter, ~10 m/s to the north-west, real clock); the noise also evolves slowly. One pass
   (fs_clouds, view kCloudView after the atmosphere tables) into a float target fs_sky lays over the sky,
   sun, moon and stars: **High** marches the layer (1.5 km thick from map.json "cloudBase", default 1500 m
   above sea level; Sani 4200) at half the screen's size, 40 steps over the curved Earth (the layer meets
   the horizon), after Nubis: G's coverage, narrowing with height up to a top set by B and the clump's
   core, thresholds the base shape (2 km period), so clumps rise in turrets of different heights off a
   flat base, then a 4x finer copy's Worley erodes billows above and wisps at the base (each cell one
   smooth dome made rows of lampshades, mushrooms from below, the user's "odd" clouds), 4 light steps towards the
   key light, Wrenninge's 3 scattering octaves on a two-lobe phase, ambient from the sky SH (down to up
   with height), Hillaire's energy-conserving step; each ray jittered (interleaved gradient noise x golden
   ratio) and blended 1:4 into last frame's, reprojected by direction (the clouds are km away). **Low and
   Medium** draw a flat layer at a quarter of the screen's size: the weather map where the ray meets a
   third of the way up, worn by a 1.9x copy, shaded by the thickness there and towards the sun, a forward
   silver lining. Both lit by the sun outside the air through the transmittance table at the cloud's
   height (red undersides at sunset, still lit a little after the ground's sunset), or the moon, then the
   aerial table in front (aerialAir, split out of aerialPerspective) and a fade into the sky 30-60 km out.
   **Cloud shadows** on every preset: lighting.sh sunVisibility (so terrain, scenery, impostors, grass and
   the truck) times one weather-map tap where the ray to the key light crosses the layer's lower quarter,
   up to 90 % of the direct light. map.json "clouds" (0..1, default 0.35, the Cape 0.35), a "Clouds"
   setting (Off / Flat / Volumetric; preset Flat on Low and Medium, Volumetric on High). sky_test: coverage
   0 leaves sky and sun as they were, 0.35 covers 35 % of the sky, the shadow under a cell lets 10 % through
   (both the flat and the volumetric cells; the shadows follow High's cells there).
   GPU (cape N2 12:30, 1080p, median of 15 s, two interleaved A/B rounds): Low 5.17 -> 5.34 ms, Medium
   10.3 -> 10.5, High 19.65 -> 20.85 (at coverage 0.7 looking up: +1.2 ms still). No new hitches (spike
   bench n2: the only big ones are ~1 s bgfx::frame stalls that the old build shows too, the machine
   loaded by other builds). With the Nubis shapes, High's clouds cost 1.2 ms over Clouds off (21.7 ->
   22.8; the domes cost 0.6), Medium unchanged.
   Gaps: no tablecloth on Table Mountain (needs the terrain's height in the cloud pass); clouds seen from
   below only (no flying above them); cloud shadows are the cells' shape, not the eroded volume, and the
   weather map has no mips (far shadows alias a little); the flat layer's edges show the quarter-res
   staircase at 720p; dusk clouds away from the sun are dark against the lifted twilight sky (the direct
   light isn't lifted, the sky is); overcast doesn't dim the ambient; one wind on every map.
4. **Tonemap/post:** AgX or ACES, bloom; TAA plus MetalFX/FSR upscaling (quality on any GPU, fixes
   grass shimmer). First half done 2026-10-13: **linear light** — colour textures sampled as sRGB
   (textureCreateRgba8's srgb flag; glTF metal-rough, the HDR target, tables and shadow maps stay linear),
   vertex colours, the paint, foam, grass, foliage and seabed constants and the biome tints (by eye on the
   old screen) through a 2.2 power (lighting.sh toLinear, or precomputed); glTF base colour factors are
   linear already. **Tonemap** (fs_tonemap): AgX's curve (Wrensch's fit of Blender's sigmoid) on the
   brightest channel with the hue kept, run towards white as it compresses (Khronos PBR Neutral's path to
   white), then 2.2-encoded into the UNORM backbuffer, so ImGui (drawn after it) is unchanged. True per
   channel AgX was tried first: it greyed the noon sky (the sky sits ~3 stops over the ground, in AgX's
   shoulder, which squeezes blue and red together) and a saturation look on top turned the straw ground
   rust-orange (its toe crushes blue in the darks). sky_test checks a CPU copy (0 -> 0, rising, mid grey
   to mid screen, 4 not white, sky stays blue, sunset glare warm towards white). **Exposure** retuned
   (sky.cpp, the old eye adaptation kept): ~1.1x the old light at midday (sunlit N2 ground within ~10 %
   of the old screen; the shade, the truck's back and the sky lift from navy to light blue), down to a
   quarter in the twilight (fitted so a mid albedo shows as before), 2.5x at night so the headlights
   light the road as before; the airglow and moonlit sky are a twenty-fifth of the old values and the
   moon's own light 9x its sky (nearer daylight's sky:sun share), so the moonlit ground, the night sky
   and the headlit road all match the old screen within a few levels; night hues (moon, airglow) linear.
   **Bloom** (fs_bloom, Jimenez 2014): 6 levels down from the HDR target (dual-filter taps, Karis-
   weighted on the first so glints don't flicker), 3x3 tents added back up, 5 % mixed in before the
   exposure; RG11B10F where renderable. A "Bloom" setting (preset: on for Medium/High, off on Low).
   GPU (cape N2 12:30, 1080p): Low 4.7 -> 4.6 ms, Medium 9.8 -> 10.1, High 19.6 -> 20.1; no new hitches
   (40 s drive: the one spike is the old scenery cell stream).
   **TAA** done 2026-10-15, an "Anti-aliasing" choice beside Off and MSAA 2x/4x/8x (Medium and High's since
   the ambient occlusion, graphics 6, which needs its depth):
   the scene's projection jittered along Halton(2, 3) over 8 frames (the scene view only: shadows, clouds
   and UI unjittered); fs_taa, between the scene and the bloom, reprojects the history by depth (nearest
   of five) and last frame's view-projection (camera motion only, across origin jumps), clips it to the
   3x3's variance box in YCoCg (Salvi, clipped towards the centre), samples it Catmull-Rom (5 taps), and
   blends at 0.9, less the further outside the box it fell; all in HDR weighted by 1 / (1 + luma). The
   tonemap adds a light unsharp mask, held in the neighbours' range. MSAA is off under it (the depth
   readable instead). The screen-door fades (fs_lit's far town, fs_foliage, fs_impostor) walk their
   dither by the golden ratio per frame under TAA, so a fade resolves to a blend. Cuts reset the history:
   the renderer sees the eye jump over 4 m or turn 12 degrees in a frame, or the field of view change
   (teleport, respawn, map load, the title's director). GPU at Medium, 1080p: Cape roadside off 9.8,
   MSAA 4x 10.8, TAA 10.7 ms; Prince Albert off 11.1, MSAA 4x 12.6, TAA ~11.8 (the resolve ~0.6 ms, the
   readable depth and sharpen ~0.25). The restio stems' sparkle and the fynbos' cut-out edges calm; edges
   as clean as MSAA 4x. Gaps: no per-object motion vectors, so the truck (a chase camera keeps it still on
   screen while the world moves under it) relies on the clip: no trail seen at 40 km/h, but its rolling
   wheels soften; same for swaying grass. Upscaling (MetalFX/FSR) still open, TAA's jitter and history
   are its base. The flat cloud layer's quarter-res stair-steps are untouched (not scene geometry).
   **Lens flare, depth of field, motion blur** done 2026-10-15 (settings "Motion blur", "Depth of field", "Lens
   flare"; presets: Low none, Medium flare + motion blur, High all three; the title has both blurs whatever the
   settings). After TAA's resolve, before the bloom: fs_velocity (each pixel's blur from its depth, the last frame's
   unjittered view-projection and a 180 degree shutter, half length clamped to 1.5 % of the screen's height; the
   truck's body box and its four wheel cylinders (renderMotionObject) go back through their own last transforms, so
   the chased truck stays sharp and the wheels blur round, as far as the eye sees their face: edge on, a turning
   tread smeared the tyre past its outline), then depth of field, then motion blur (fs_motion: McGuire 2012's
   reconstruction over 16 px tiles' neighbourhood maximum, 14 taps along it and the pixel's own blur, Jimenez 2014).
   Depth of field (fs_dof): a thin lens's circle, blur x |1 - focus / distance| (renderSetFocus), at half size,
   Gustafsson's golden-angle gather (a sharp thing keeps its edge in front of a blurred background), laid over the
   full-size scene. The title's director focuses on the car with a blur per shot (long lens 0.6 % of the height at
   infinity, roadside and wheel 0.5, drone and chase 0.2, wide none; 1.2 % on the long lens read as a tilt-shift
   toy); the game focuses on the truck at 0.15 % (High). Both need the scene's depth, so not under MSAA (as the AO).
   Lens flare: fs_flare meters the scene over the sun's disc (the moon's at night, at 0.3) into one texel, so a hill,
   the truck, a cloud or the screen's edge dims it as it dims the disc, in every AA mode, no read back; fs_tonemap adds
   six tinted ghosts on the line through the centre, a faint ring and a six-point star, in the sun's light before the
   exposure. GPU, Medium 1080p (two interleaved rounds, the median of 12 s): cape spawn (parked) off 13.9 ms, flare
   within the noise, motion blur +0.8 (~0.55 of it the velocity pass), depth of field +1.3 (High only); N2 at 110 km/h motion blur
   +1.2; title (Medium, seed 3) 9.1 -> 10.4 with both (motion blur ~1.2, depth of field ~0.2 in its wide shot). Gaps:
   no blurs under MSAA; nothing else moves on its own (the camera's blur only); the truck's shadow on the road
   smears with the ground at speed (it moves with the truck); no bokeh shapes or highlights' brightening; the long
   lens shows the road's LOD-wavy edges at 250 m (there without the effects too).
   The sunset is a softer orange than the old clipped yellow-white
   band; the Cape's haze 5 reads paler now that the sky shows at its real brightness. ~~Far shrub LODs
   (ShrubFar / impostors 30-150 m) read near-black since graphics 1-2 (the sky-lit ambient)~~ (fixed
   2026-10-14: they were the impostors, lit by one normal leaning towards the eye, which got no sun at all
   looking towards it, and the sky's real ambient alone is dark; fs_impostor now lights the card as a clump
   of two-sided leaf cards, like the mesh it stands in for: Flats into the sun, impostors-only vs meshes-only
   mean 55 -> 80 vs 75 (sRGB), sun behind 98 -> 94 vs 95). Bright textures (Sani's sand) sit in the curve's shoulder, ~5 % darker than before. The title's
   below-horizon band is the horizon's colour, now orange at dusk instead of dark red.
5. **Terrain materials:** normal maps, height-based blending, macro variation, cliff strata, detail
   beyond the 32 m DEM; wet/dusty states. First part done 2026-10-14: **the mountains** (fs_terrain
   mountainRock). The rock texture is now grain only, over the map's own rock colour (map.json "rock",
   sRGB; the Cape's warm grey sandstone 78/70/60, Sani's brown basalt 80/72/64, default rock.jpg's own
   mean so the proving maps are unchanged), so far faces converge on that instead of the grit's pale mean
   lit 3x brighter than the fynbos (the "snow" at 20 km, and Sani's pale hilltops). Scree (gravel on
   slopes over ~15 degrees) takes the rock's colour with the gravel's grain: it was orange-cream and read
   as sand dunes on Chapman's Peak and Table Mountain's flanks; gravel roads and flat gravel unchanged.
   Triplanar sharpened (|n|^4). Macro variation from a 256^2 tiling value-noise texture made at startup
   (render.cpp, stage 6; four channels at 150 / 37 / 19 m cells), so its octaves are mip-filtered rather
   than shimmering: lichen-dark to fresh-pale reaches, clumps of the ground's cover on the gentler rock,
   dark runoff streaks down steep faces (side-projected, anisotropic). **Strata**: flat beds in three
   octaves (23 / 6.5 / 1.9 m) by world height, warped tens of m by the noise, a dark line under each bed,
   each octave faded out once a pixel spans it (map.json "strata": Cape 1, Sani 0.4). The rock branch only
   runs where there is rock. A first version with in-shader value noise cost +1.7 ms on Medium at N2
   (register pressure on the whole terrain shader, not the rock pixels); the texture taps cost ~0.1.
   GPU (cape N2 12:30, 1080p, medians): Low 5.16 -> 5.2 ms, Medium 10.3 -> 10.4, High 20.2 -> 19.7 (noise);
   Chapman's Peak from Noordhoek (mountain a third of the screen) Medium 11.2 -> 11.4. Spikes (spike_bench
   n2 / chap, Medium) within run-to-run noise.
   Gaps: strata are albedo only (no ledge normals or relief; parallax on High would pay on near cliffs);
   rock/scree classes still come from DEM slope alone, so the Cape's fynbos-covered steep slopes are bare
   rock and blotchy weight edges show at mid range; no height-based blending between materials, normal
   maps, sub-DEM detail or wet/dusty states yet. Strata thickness is the same on every map (only strength
   is keyed).
6. **Density:** thicker fynbos, more species and colour, rock fields; SSAO, contact shadows, SSR.
   **SSAO** done 2026-10-15 (render.cpp, ao.sh, fs_aodepth / fs_ao / fs_aofilter): darkens the ambient only, never
   the sun. No depth prepass (the fynbos' overdraw would double): after the scene, this frame's depth is halved
   into metres, McGuire's scalable AO takes 6 spiral taps per half-res pixel (1.2 m radius, the (r^2 - d^2)^3
   falloff, so the truck against far ground or the sky casts no halo; faded out 150-300 m), then a 3x3 bilateral
   blur and a 0.9 blend into its own history (camera-reprojected, depth-checked, so TAA's jitter and the spiral's
   per-frame turn average out). The lit shaders (shade, shadeGlossy and its sky reflection, grass, impostors)
   read that next frame through last frame's view, one bilinear tap kept only where its depth agrees, and
   multiply the sky's light by it. Needs the scene's depth readable: TAA or anti-aliasing Off (bgfx's Metal
   backend never resolves an MSAA depth), so Medium and High moved from MSAA 4x to TAA; Low has neither.
   "Ambient occlusion" setting (greyed under MSAA), OFFROAD_AO for measuring runs. GPU (1080p, 12:30, AO off
   -> on, medians of two 50 s runs each): Medium + TAA Prince Albert 12.87 -> 13.11, Cape N2 11.49 -> 11.53;
   High + TAA Prince Albert 23.47 -> 23.64. The bushes, the truck's underside and wheel arches and building
   bases in shade sit on the ground now; at noon the sunlit side barely changes (by design). Gaps: one frame
   late and reprojected by the camera alone, so the AO round the moving truck trails ~0.5 m at 100 km/h (not
   visible at 36 km/h) and disocclusions go without AO for a frame or so; silhouettes get none in a 1-2 px
   rim (the depth check); the normal is the 2x2 quad's (cheaper, a touch blotchy at edges, the blur hides
   it); no AO on water or dust; a cut (teleport, title shots) shows a frame without it.
   **Reflection probe** done 2026-10-16 (render.cpp renderProbeFace, lighting.sh reflection): an RGBA16F cube, 128^2 a face
   with mips, round the truck's centre (the floating origin's frame like the scene), one face a frame in turn (two on High;
   "Reflections" setting Sky / World / World, faster; presets Low / Medium / High, OFFROAD_REFLECTIONS for measuring runs),
   views kProbeView + k before the scene. Drawn into it: the terrain and its roads from the nodes already resident at Low's
   LOD (terrainDrawProbe, no requests), the built building chunks within 1 km (plain mesh), the impostors of the 2 m and
   taller scenery within 300 m; no truck, grass, small fynbos, water, dust, clouds or post, no shadow maps (from the truck's
   middle the ground below is its own shadow: the rims went black) and no AO. Cleared to alpha 0, so shadeGlossy shows the
   sky model where the probe saw only sky (and until all six faces of a new place are in, after a jump of 20 m); bgfx's
   auto mips box-filter after each face, the lookup at mip sqrt(roughness) x 7, z-mirrored (faces drawn by right-handed
   cameras, Metal/D3D top-left origin: GL would need the faces flipped). With the probe the reflection is dimmed by
   1 - roughness / 2 (the sky-only path keeps its (1 - roughness) x 0.6, Low unchanged). Water keeps its own sky path (SSR
   is a separate task). Look: paint, chrome, rims and glass reflect the road, scrub and buildings; the Puma's sides at
   golden hour go from sunset-orange (the sky, wrongly, below the horizon) to the dark road, silver rims read darker grey.
   Cost (cape N2 drive, 1080p, spike_bench n2): GPU Medium 18.8 -> 20.1 ms, High 29.7 -> 32.2; CPU ~0.3 ms a frame (worst
   2 ms); no new hitch source (Medium's extra spikes are 25-34 ms GPU-bound frames, one 106 ms bgfx stall in one run, not
   repeated). Gaps: no parallax (it's the truck's middle, so a bumper sees the road a metre off), up to 6 frames stale
   (~2.8 m at 100 km/h), box-filtered mips not GGX-prefiltered, no clouds in it (the sky fallback has none either), lakes
   and sea show their beds in it, the truck never reflects itself.
   **Ghosts round the moving truck at dusk** fixed 2026-10-16 (on main too since the AO): at speed, side on or chasing, the
   Defender's sides carried a row of wheel-arch copies and the road behind it trails of its wheels, worst at dusk (the sky's
   light, which the AO dims, is then most of the light). Two causes: (1) the AO, a frame late and reprojected by the
   camera alone (lit lookup and fs_aofilter's 0.9 history), so the truck read the AO of the parts that were at that spot
   last frame, and the ground's shade it left accumulated behind it; now the truck's points find theirs through its own
   motion (ao.sh aoMoved, u_aoMotion from motionMatrices, set before each truck draw: main sets the body's motion object
   before drawing it) and the ground within reach of it keeps 0.3 of its history instead of 0.9; (2) TAA: ground the truck
   uncovered this frame (inside one of its boxes last frame, u_taaThen) took the truck as history, which the clip let
   through on dark tarmac; it takes none now. The rims' orange at dusk is the sky in them (main shows it too).
Not planned: ray tracing / full GI (bgfx has no RT; cheap tricks get ~90 %).

**Windows port** (for the reference GPU): bgfx/GLFW/Jolt/miniaudio/ImGui are portable and shaders
already compile per backend; expect MSVC fixes, the spirv-first shader-dep assumption in
CMakeLists.txt, an `access()` from unistd.h in main.cpp, and D3D depth/texture-origin quirks
round reversed-Z. Done (2026-10-16): CI builds and tests on Windows, and the Windows box (Radeon 8060S, integrated, on an EVO-X2) builds it
locally (VS 2026 + Ninja, as CI) and runs it: tests pass, renders right, 60 fps vsync with the GPU at
~4 ms on the cape. The cape's buildings there: tools/fetch_ms_buildings.py, then import_buildings.py.
D3D11 vs D3D12 on the 8060S (2026-10-17, `OFFROAD_TIME="2026-10-17 12:00" OFFROAD_VSYNC=0 OFFROAD_RENDERER=d3d11|d3d12
python -I tools/spike_bench.py build/offroad.exe n2 2`, two runs each, they agreed): D3D11 93 fps (frame 10.7 ms,
gpu 10.5), first live frame 4.4 s; D3D12 62 fps (frame 15.5 ms though gpu reads 5.4: the time goes outside the
GPU's, bgfx's D3D12 backend), 8.2 s. bgfx's default, D3D11, stays. Vulkan still dies at the first scenery.
Vulkan's crash fixed (2026-10-29; Linux needs Vulkan). Under the Khronos validation layer (Vulkan SDK, `VK_INSTANCE_LAYERS=
VK_LAYER_KHRONOS_validation`) it named four faults D3D11 shrugs off: the sky tables' passes (and the clouds) drawn in the
splash's frames before renderSetAtmosphere made the tables; the water's scene-copy samplers unbound under MSAA; fs_lit's
building material arrays bound only for buildings; and bgfx's own Vulkan resolve of a cube's face (the probe's auto mips)
running six layers from the face, past the cube's six (patched at configure time in CMakeLists.txt). A sampler a shader
declares but has nothing for gets s_blank (1x1 zero). Validation clean on the title and driving the Cape under AA off,
MSAA 2x and TAA.
Then on the same N2 bench (preset 2, OFFROAD_VSYNC=0, two runs each, alternated): D3D11 87.1 / 86.9 fps, first live
frame 5.9 s; Vulkan 88.4 / 88.0 fps, 9.0-9.1 s. A tie in play; gpu reads 5.3 ms against D3D11's 11 (bgfx's timers, as
D3D12's). The slower start is likely Vulkan building its pipelines with no cache (render.cpp's bgfx callback answers
cacheRead with nothing).

## Buildings (long-term goal, 2026-10-13)

The user: "an amazing long term goal". Hand-made icons, not a city: the Cape Point lighthouse, Sani
Mountain Lodge at the top of the pass, a farm stall or two (overlanding resupply points), placed as
scenery with colliders. Later, maybe: procedural buildings extruded from OSM footprints (levels or a
per-type height, simple roofs, per-type textures), streamed per cell, ground levelled under them by the
same carving as roads; rural first, towns after roads. A recognisable Cape Town is out of scope.
First pass done on the Swartberg map (2026-10-15, procedural from footprints; see that section). The
hand-made icons are still to come.

**Cape experiment (2026-10-15): all 1.2 M of Microsoft's footprints on the cape. It works.** Medium 1080p
on the dev Mac: 57-60 fps in the suburbs, the city bowl (Kloof Nek, Signal Hill) and driving the N2 past
Gugulethu; 47-48 at the worst spot, the N2 by Khayelitsha (24,000 buildings drawn whole + 25,000 far boxes);
Low 60 there. Baseline cape without them: 60 fps, GPU 12 ms.
- Import: `python3 -I tools/import_buildings.py cape` (needs .cache/buildings/cape_ms.geojsonl, which
  `python3 -I tools/fetch_ms_buildings.py cape` writes: 4 tiles, ~120 MB down, 455 MB out; no streets box,
  so no OSM, never fetches: --fetch for that) -> 1,212,111 buildings (1,156,004 houses, 44,138 shops, 11,969
  sheds), 105 MB of JSON, ~2 min, 1.6 GB. Not committed (gitignored): generate it. The town test stops at the
  7th neighbour (counting all of a city's took 12 min); Swartberg's output byte-identical.
- Load: 4.5 s to the loading screen's 80 % (1.8 without); reading 2.6 s (a line at a time: the file as one Json
  tree was ~2 GB), levelling + the road drop 0.3 s (270 dropped on a road), indexing 44 ms. RSS ~3 GB (1 GB
  without), mostly the far tiles' buffers (Metal keeps a CPU copy). A binary file would save ~2.5 s.
- What broke and the fixes: (1) everything within 7 km whole: map.json `"buildingRange": 2000` (chunks whole
  within 2 km on a city map). (2) The far boxes, all built at load (~800 MB): far tiles built on the pool within
  the far plane like the chunks. (3) Far boxes cost ~0.15 ms a thousand on the Vega 20 (vertex-bound, ~6 ns a
  vertex, not fill: AA, discard and VRAM made no difference): on a city map a tile draws its biggest first and
  only those ~4.5 px across or more (kSpeck; a town map still draws all, Prince Albert from 14 km), vs_lit clips
  far boxes inside the near range (the 2 km tiles round the eye drew theirs whole, all discarded), boxes on 12
  shared-normal vertices instead of 20, and the plain chunk mesh (past 450 m) without the dusty wall band. (4)
  The minimap tested every building a frame (ui ~15 ms): an index by minZ, binary-searched (sorted once, an
  80 ms hitch on the first frame). (5) The pads: levelled to the nearest building, they stepped the ground
  where two batters met, everywhere in a city (vehicle_test's junction seams failed): batters now blend by
  inverse distance, exact on footprint and apron.
- Spikes driving the N2: 38 in 92 s, most at load; the minimap's sort, screenshots, one 70 ms OS input stall.
  Colliders fine (the 120 m ring, 15-90 boxes).
- The look: from Kloof Nek the bowl reads as a city down to Table Bay; the CBD is low (no heights in the data,
  everything 1 storey; towers flat), the plaster and iron Karoo palette. No suburban streets in roads.json, so
  suburbs are unbroken fields of houses; the streets show only as the bare gaps the footprints leave (straight
  rows in the planned townships, nothing in the informal settlements).
- A fuller solution: streets (OSM residential, the gap the footprints imply); heights (Overture/OSM levels, a
  CBD that stands up); a far suburb merged into blocks or impostor tiles instead of boxes (the speck cull
  thins it past ~2-3 km); per-chunk range by density (Khayelitsha's ~10,000 a km2).
- The Cape palette (done): map.json `"buildingPalette": "cape"` (world.h capePalette; buildings.cpp wallColour,
  roofColour). Houses: red, brown and buff face brick or white, cream, grey and sand plaster under terracotta,
  red-brown, brown and charcoal/grey concrete tile (fs_lit's plaster material, no ridges), a quarter iron. Small
  houses (under 40-70 m2, per building: the townships, a suburb's backyard rooms) grey block or painted plaster
  under iron, galvanised, rusted, red, green or blue. Big blocks (over 250 m2: flats, the CBD) plaster under grey;
  shops, sheds and churches grey iron. Swartberg's colours untouched (same hashes, same results).
- Tech debt paid (2026-10-15): (1) buildings.bin next to buildings.json (gitignored): the buildings as read,
  before the levelling, written at the first load (temp file, renamed, as clouds.bin), the JSON's size and
  mtime in its header; the cape reads in ~0.4 s instead of ~2.8 (80 % of the loading screen at 3.2 s, was
  4.6; a busy machine, so rough). vehicle_test checks Swartberg's round trip and a torn file refused. (2) The
  minimap's minZ index made at load (world.cpp worldBuildingsByZ, ~70 ms in "indexed"): the first frame's ui
  6 ms, was 78. (3) A city's far tiles keep only the boxes the kSpeck cut can ever draw (nearer than the fade
  they're clipped): RSS ~2.2-2.3 GB after load, was ~2.7.

## Road visuals (2026-10-17)

- **Markings at merges:** where roads' surfaces overlap, the widest owns the frame (worldRoad), so a ramp no longer
  paints its yellow edge line across the freeway's lanes; between equally wide pieces the most-inside still wins.
- **Bridge concrete** takes fs_lit's concrete block material (vertex alpha 160), textured along each face.
- **Retaining walls** (src/walls.*): along motorways, trunk and primary roads, sampled every 2 m each side, where
  the ground falls 1.5 m+ steeply onto another road, a concrete wall stands just past the foot of the step (its
  parapet 0.9 m over the upper road, a shoulder over the fill), with colliders. The 1 m terrain drew that step as a
  dark saw-toothed face (the M5 beside its link to the N1). Cape: ~200 walls, ~0.6 s at load on every core.

## Animals (first slice, 2026-10-17)

Direction: a Snowrunner / Pokemon Snap hybrid, so the world needs animals worth finding and photographing.

- **Skinning** (`src/skinned.*`, `shaders/vs_skin.sc`, `vs_shadow_skin.sc`, `skin.sh`): the first skin of a GLB, its
  meshes with 4 bones a vertex, its clips (translation, rotation, scale; linear or step, a cubic spline's values taken
  linearly). Poses blend any number of clips by weight on the CPU (rotations sign-aligned and normalised), and go to
  the shader as 3 rows per bone, up to 128 bones. Bounds come from the bind pose, so a model's junk hierarchy
  (Sketchfab's Z-up and 0.01 wrappers, the gazelle's sitting 900 units off the origin) cancels out: it's scaled to
  `height` and its floor's centre put on the ground. A colour-by-emission material (the hare) uses the emissive map
  as albedo. No motion vectors for the limbs (TAA sees the camera's motion only).
- **Animals** (`src/animals.*`, `assets/animals/animals.json`): species per map, spawned by 256 m cells 4 deep round
  the truck (the same animals each time a cell comes in), in groups on ground that suits them (slope, dry, landuse,
  clear of roads and buildings). Calm: graze, idle, short walks round the group. A truck nearer than the alert
  distance: stop and face it. Nearer than the flee distance: run straight away (a hare jinks), steering round what
  it can't stand on, until past the calm distance. Both distances grow with the truck's speed, and shrink for a
  parked truck (so a photographer can wait for them). Clips blend by speed (walk into run, played at the rate that
  matches their ground speed) and by state. Drawn within 600 m, shadows within 60 m.
- **Models** (CREDITS): no rigged kudu exists under a usable licence (2026-10-17 search: kudu, nyala, impala,
  springbok, eland, gazelle). The hare is bluekiwi.dog's (idle, walk, run only); the springbok is planeta-elefante's
  gazelle (23 in-place clips, among them a pronk, drinking, lying down). Alternates found: WildMesh_3D's doe and
  pronghorn (realistic, 50+ clips, root motion baked in, spec-gloss materials), Pneshik's rabbit (has "eat").
- **Measuring:** `tools/ctl.py` (README, Remote control): `animals at`, `animals tame`, `look animal`, `spin`. The
  camera, screenshot and graphics-override environment variables (OFFROAD_CAMERA, _SHOTS, _AA, _AO, _REFLECTIONS,
  _POST, _CASCADES) went when the remote came in (2026-10-17); older entries here still name them.

Next: the springbok's pronk when it starts to flee, drinking at dams, lying down at midday, dawn and dusk activity;
a kudu (commission or make one); photo mode and scoring; LODs (the hare is 7k triangles); positional sounds.

## On foot (first pass, 2026-10-17)

F gets out beside the driver's door (the right: South Africa's) and back in within 4.5 m of the truck. The person is a
Jolt CharacterVirtual capsule (0.3 m radius, 1.8 m, its own object layer: the ground's tiles, the scenery's and the
buildings' colliders, the truck's body, cones) moved once a frame outside the truck's fixed steps: 1.5 m/s walking,
5.5 running, 0.7 crouched, 40 degree slopes, 0.45 m steps, a 0.7 m jump; not into water over 0.7 m nor past the play
area's edge. The ground's tiles are kept round it as round the truck, and the world's focus (scenery and buildings'
colliders, grass, the shadows' centre, the animals' worry) is it while it's out. Mouse look with the cursor captured
(released in the menu, the map, an unfocused window), the pad's sticks; a dot replaces the dashboard; the near plane
comes in to 0.1 m (renderSetNear) or a door 0.3 m off is cut away.

The truck carries on as left: handbrake off and it rolls away down a slope (deliberately; the user: "It would be so
funny if somebody got out of the truck but forgot to engage the handbrake"). Animals treat a person as 70 % of a
truck's distances, and creeping as standing still: crouched, a scrub hare grazed on to ~16 m, watched from ~15 m
and ran at ~7 m (ctl stalk test).

Next: a body (arms holding the camera, a shadow), footsteps, a camera to take photos with, climbing onto the truck,
opening its doors, swimming.

## Story mode (first slice, 2026-10-17)

The direction set: a Snowrunner / Pokemon Snap hybrid with a story. The title's Story (src/story.*, driven by
main.cpp through storyUpdate's input and output) runs stages in order, each with its map:
- **Opening:** a black card standing in for the cutscene to come (Space).
- **The camera store** (`assets/maps/store`, a flat obstacle-format map; the room built by story.cpp round the origin,
  interior only, no shadows indoors as there are no lamps yet): no vehicle (the truck is parked 160 m off and not
  drawn), on foot, R4,000. The tutorial's steps advance by doing them: walk, look at a camera on the counter, E buys it
  (a used phone R900, a budget smartphone R2,200 with 2x zoom, a used compact R3,400 with 5x optical zoom), raise it
  (right mouse), take a photo (left mouse; the springbok on a plinth is the subject), then F at the door.
- **Leaving Cape Town, "The Adventure Begins"** (src/departure.*): the Corolla spawned on the N1's outbound
  carriageway (15340, 17035, heading -97), launched at 80 km/h (simLaunch: already driving as the picture comes up)
  and the road autopilot sent towards Paarl (-15555, 28678), 18:00, the low sun behind it in the west. 43 s of
  authored shots round the smoothed car, as the title's director films (its depth of field and motion blur):
  departure (a 15 degree lens on a roadside camera 25 m up the road and 4.5 m up, looking back at the car coming
  with Devil's Peak and the city behind), a wheel rig, head-on (a long lens in the lane, the frame 3.5 m tall at the
  car), the road ahead (behind and above, drifting back; OFFROAD in Cinzel), tracking (side on at 12 m, 22 degrees),
  the pass (low on the verge as it flashes by with Table Mountain behind, panning after it), the crane (drawing back
  5 m/s and up 0.9: the sight line flattens until the road and the mountains open up over the car, tilted to keep it
  just under the middle, clear of the 2.39:1 letterbox; "The Adventure Begins"), the fade. Fixed cameras are planted
  where the car will be (straight on at its speed) and raised until they see it. No HUD (uiSetCutscene); Space skips.
  `tools/ctl.py "story n1"` goes straight there. Next: music, a shot with the sun in the lens, sound design.
- **To be continued**, then the title.

The photo camera (main.cpp, on foot): raising it narrows the view to the camera's (PhotoCamera wide and tele fov), the
wheel zooms, the mouse slows with the zoom, and the shutter writes the frame (the HUD hidden for it) to
photos/photo-<date>-<time>.tga; a flash after. Free roam has the store's compact. No scoring or album yet.

## Ruts: deformable soft ground (plan, 2026-10-24)

Owner: "not going for full on SnowRunner." Tyres leave ruts in mud and sand. The ruts last for the session (not
saved), the next pass feels them, and the eye sees them.

Not in scope:
- mud pushed around as material, spoil heaps, water pooling in ruts, snow
- ruts on other surfaces (wet dirt included)
- the bodies feeling the ruts (the hump between them is real)
- saving them

**What others do.**
- *Spintires/MudRunner:* a high-res heightmap per terrain block where a body has pressed in, pushed down along Y
  and drawn in place with its own shader (the developer's description).
- *Batman: Arkham Origins* (GDC 2014): an ankle-high orthographic capture of what touches the snow, accumulated
  into a heightmap per surface (about 2 MB, under 1 ms of GPU). On consoles relief mapping fakes the depth; on PC
  tessellation moves vertices.
- *Rise of the Tomb Raider:* "deferred deformation", the dent rebuilt in the snow's own pass.
- *Terramechanics:* the multi-pass effect matters on soft soil. Reloading follows a stiff line,
  p = p_u - k_u (z_u - z), back up to the pressure the soil last carried (RecurDyn's form of Wong's repetitive
  loading). It only sinks further past that, so a second pass sinks less and rolls easier.

**What's here already.**
- *Tyres:* they aren't bodies. Each collides a cylinder with the ground and builds its own contact (sim.cpp
  tyreForces).
- *Sinkage:* Bekker with n = 1, `z = fz / (width x patch x k)`. It's only used for the compaction cost, b k z^2 / 2
  of thrust, and the HUD. The wheel isn't lowered and nothing is remembered.
- *Soft ground:* only mud and sand have a soilStiffness.
- *Ground:* 64 m Jolt heightfield tiles at 1 m, and a terrain mesh at 1 m.

**Design.**
1. *Rut field* (new rut.cpp/h):
   - Sparse 2 m x 2 m chunks of 5 cm cells (40 x 40, 3.2 KB), created only where a tyre has pressed.
   - One value per cell: sinkage below the original ground, uint16 in 0.1 mm. With n = 1 the pressure the soil
     last carried is k x depth, so it needs no separate store. (A hole dug by wheelspin then counts as compacted,
     which is fine.)
   - A km of two-track is a few MB, so no memory cap. Cleared on map load.
   - The physics thread owns it. Changed chunks go into a dirty list that the renderer copies at the frame
     boundary.
2. *Tyre contact* (tyreForces). One state, so it can't dig itself in:
   - **Read.** The cells' depth under the patch: its mean, and its left half against its right half. Where the
     patch straddles a mud/grass border, only the soft cells count.
   - **Contact.** The cylinder hits the undented ground as now, and its penetration grows by the mean depth, so
     the contact sits that much lower.
   - **Sink.** The soil yields only where this load's Bekker sinkage z_b = fz / (width x patch x k) exceeds the
     cell's: new depth = max(old, z_b). The load doesn't grow as the wheel sits lower, so it can't run away. The
     compaction cost is paid only on the increment, which gives the multi-pass effect: pass 2 sinks less and
     needs less thrust.
   - **Digging.** Wheelspin adds depth (slip ratio x a per-surface rate per second), so a spun wheel digs in
     where it stands.
   - **Cap.** Depth is capped at 0.4 x the wheel radius.
   - **Order.** Reads come before writes; a tyre never reads what it wrote that step.
   - **Tramlining.** An explicit sideways force, not a tilted normal: the patch's left-half minus right-half mean
     depth, low-pass filtered (~50 ms), x fz x a gain, clamped. A wheel in a rut is held, and it climbs out with
     steering and grip. (A normal taken from a 5 cm max-written grid at 1 kHz would shimmy.)
3. *Drawing:*
   - **Texture.** An R16 texture of rut depth, 2048 x 2048 at 5 cm (about 100 m across), scrolled toroidally with
     the camera. Dirty chunks upload as rectangles (split in up to 4 where the wrap cuts them), with a full upload
     after a respawn or teleport.
   - **Shader.** fs_terrain: a normal from the depth gradient, and a darker, wetter, smoother tint in the rut floor,
     faded past ~50 m. No vertex displacement on a 1 m mesh.
   - **Parallax.** Screenshot from the real chase camera before adding any. At a grazing angle it can't draw the
     rut's edges, and the wheel bottom will look sunk into flat ground either way, so it's probably not worth it.
4. *Telemetry and tests:*
   - **Telemetry.** ctl state gets each wheel's rut depth and this step's new sinkage.
   - **New checks, on the proving ground's mud and sand troughs:**
     - Pass 2 sinks less and needs less thrust than pass 1.
     - A wheel spinning in place digs in over 5 s and stops at the cap.
     - Steered gently across a rut, the truck is held, then climbs out, with no oscillation in the steering
       telemetry.
     - A static rut matches Bekker's depth for the load.
   - **Regression.** Every existing check off mud and sand stays bit-identical, deterministic replay included.

**Steps** (each lands with its checks):

| # | Step | Est. |
|---|---|---|
| 1 | Rut field, tyre read and write with the max() state, cap, increment-only compaction, telemetry, debug lines (F3 view) | 1.5 d |
| 2 | Slip digging and the tramlining force; their checks | 0.5-1 d |
| 3 | Drawing: the scrolled texture, frame-boundary copy, fs_terrain normal and tint | 1-1.5 d |

Risks:
- **Rut steering feel.** A gain too high makes mud twitchy; tune it on the checks and by driving.
- **Shifting numbers.** The existing mud/sand numbers (the Bekker sink, the troughs) will move, and get
  re-baselined with the reason.

Reviewed by Fable (2026-10-24): one sinkage state with max() rather than lower-then-sink-again, a sideways force
rather than a normal tilt, no parallax until it's been looked at from the chase camera, depth-only cells, 2 m chunks,
no collision changes, the threading and toroidal-upload details.

Sources: [Spintires dev on deformation (DSOGaming)](https://www.dsogaming.com/?p=49549), [rendering and simulation
in an off-road driving game (GameDev.net)](https://gamedev.net/tutorials/programming/general-and-gameplay-programming/rendering-and-simulation-in-an-off-road-driving-game-r3216),
[Deformable Snow Rendering in Batman: Arkham Origins, GDC 2014](https://www.slideshare.net/colinbb/gdc2014-deformable-snow-rendering-in-batman-arkham-origins),
[Rendering Techniques in Rise of the Tomb Raider, SIGGRAPH 2015](https://history.siggraph.org/learning/labs-rd-rendering-techniques-in-rise-of-the-tomb-raider),
[RecurDyn: soil unloading/reloading](https://functionbay.com/documentation/onlinehelp/Documents/contactparameterbetweensoilgroundandshoe.htm),
[multi-pass effect on soft soil (Shibly)](https://yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-03087d5e-2c1d-4101-ae8f-6919123aa1fd/c/shibly_Analysis_of_the_effect_of_soft.pdf).

## Tyres (damage, first slice, 2026-10-26)

Damage starts with the tyres (user's call). Each tyre has its own pressure, tread (12 mm new, 1.6 the legal limit),
leak and ruin; per session, nothing saved yet (`simResetTyres` on `uiLoadVehicle` and R, a debug reset).
- *Wear:* the patch's sliding work (|fx x slip speed| + |fy x lateral speed|) x the ground's abrasion (rock 3, gravel 2,
  dirt and tarmac 1, sand 0.5, mud 0.3), more aired down at speed. `kWearPerJoule` 2e-7 mm/J: the road autopilot on the
  cape's roads measured 0.9-1.8 mm per 1,000 km a tyre, ~6,000 km a set: 10x a real A/T, the user's choice. Tread in
  double: a step's wear is under a float's resolution at 12 mm.
- *Grip:* bald loses kBaldGripLoss of the surface's mu (mud 40 %, sand 25 %, dirt 20 %, gravel 15 %, rock 10 %), a touch
  more on dry tarmac; ruined, 60 % of it.
- *Cuts:* a chance a metre on firm ground (`kCutsPerMetre`: rock ~1/150 km briskly, gravel ~1/1,500, tarmac ~1/20,000) x
  load^2 (capped at 4), speed, pressure^2 and worn tread. A slow leak, 0.0005-0.003 bar/s.
- *Pinches:* from the tyre's deflection, not its load (the damping term spikes on a road seam that hardly squashes it),
  on rock, gravel and dirt only: past 0.4 x the radius (the rim box's strike), up to 30 % by 0.6 x, scaled from nothing at
  4 m/s to full at 14 (crawling doesn't pinch). A sidewall cut, 0.15-0.4 bar/s: flat in 7-19 s (flow ~ root of the
  pressure). Both log to stderr with where and how hard. First tuned from 0.25 x on any ground at up to 50 %: a leak every
  few km on the Swartberg's tar (the user). The world has no potholes or kerbs, so a squash that deep on tarmac is the
  road's profile, not a hazard.
- *Flat:* under 0.4 bar for 1 km ruins it. `[ ]` is the onboard compressor, pumping a leaking tyre back up too;
  shortcut: always fitted, an unlockable upgrade later (the user).
- *HUD:* the four tyres from above beside the inclinometer; the dash's TYRES line flashes TYRE LEAK.
- *Spawns:* every drop (a spawn, R, the map's double-click, an event) and a vehicle switch leave it parked, engine off
  and handbrake on (main.cpp `park`, on `simPlacements` changing); the automated drivers start it themselves, the road
  autopilot waiting on the brakes while it cranks.
- *Gaps:* no spare or plug kit yet (next). The cut rates are targets, not yet driven on rock. The road autopilot jumps a
  crest where an on-ramp at (15665, 17056) near the cape spawn meets the road (airborne at 29 km/h, landing squashes the fronts 0.63 x
  the radius; a pinch most runs before tarmac was left out): the road profile there wants fixing.

## Scree: steep ground loose (2026-10-27)

"Too easy to drive up mountains" (the user). Steep had been easier: past 31 degrees worldSurface gave rock, the
grippiest surface (0.9), so the climb's limit (~atan mu) rose with the slope. Now 22-40 degrees is `kScree` (grip 0.6,
drop 0.5 so it ploughs once it slips, soil stiffness 2e6 so it gives a little and spinning digs ruts, the rut field's
third surface), rock only past 40 and on Sani's high plateau edges. Tyres: abrasion 2.5, a cut one in ~400 km, no pinch
(it gives). It draws as gravel (fs_terrain already turns that to scree on steep normals), gravel's dust, gravel's
crunch; biome kinds that grow on gravel grow on scree (the slopes keep their bush).
- *Climbs by gravity tilted on the flat* (vehicle_test, low range, centre locked, flat out 12 s, m gained): dirt 20/25/30
  deg 70/13/-9; rock 25/30/35 64/12/-10; scree 20/25/30 13/2/-8, aired down to 1.2 bar 33 at 20. So scree goes at 20,
  crawls at 25 and slides at 30; airing down earns the gentle ones.
- *Holes, ruts and runnels* ("the landscape is overall just too smooth", the user; then "for all offroad terrain"): in
  microRelief, Worley in 10 m cells, ~12 % a hole (1.8-3.6 m across, 0.15-0.4 m deep) and ~12 % a rut (3-8 m long, ~1.6 m
  across, 0.1-0.25 m deep, any way round), both up to half as deep again on scree-steep ground, and ~1 % a deep rut on the open ground (a washed-out old track,
  6-12 m long, ~2 m across, 0.35-0.55 m deep, gone by ~8 degrees); and erosion runnels
  (world.cpp `runnels`) down the fall line, 2-2.8 m wide, ~7 m apart, 0.1 m deep from ~2 degrees (none on the dead flat:
  no downhill) to 0.5 by ~27, meandering, in stretches; each 48 m cell lays them across the DEM's downhill at its centre,
  blended between four. All off road like the rest of the micro relief, x the map's roughness. kMicroMax 0.45 -> 0.95 and
  the tiles' bounds margin + kRunnelMax for the deeper lows. ponytail: no ledges yet; the old noise gullies stay.
- *Seen* (terrain.cpp cavity, fs_terrain): each 1 m-level vertex carries its height under its four neighbours' mean in the
  normal's spare int16; hollows lose sky and darken, crests lighten, faded with the geomorph. The grounds height-blend
  (texel brightness over the texture's mean as height), stones (gravel grain in the earth's colour) patch the open dirt
  and crests, silt the hollows. Pebbles (Swartberg biome "pebbles", "quartz", "ferricrete", "shale": one stone, four tints, 14 + 10 + 8 + 8 % of cells; tools/prepare_pebble.py: the boulder at 60
  triangles, 4-10 cm, cell 1 m, drawn to 5 px, thinning): ~+0.8 ms on the plain at eye height, +0.3 on the pass
  (v-sync and the cap off, 14.1-15.1 / 9.2 ms against 13.3-14.3 / 8.9); no spikes driving at 110 km/h. Swartberg only so
  far; at 3 px and 12 cm they were +3 ms.
- *Ride* (tools ride.py: the Defender at 45 % throttle 15 s, RMS of the wheels' travel change every 50 ms, largest):
  Swartberg Pass slope (-11060, -4290) 6.3 mm / 39-46 mm without them, 8.2-8.4 / 49-52 now; the Karoo plain at
  (-17600, -9600) 13.5 / ~105 mm, holding 23 km/h.

## Deliberately deferred

- Deformable terrain / mud ruts — planned above (ruts only, not a soil sim).
- Winch, tire flex/visual deformation, damage, multiple vehicles, multiplayer, menus.
- Full terramechanics (Bekker-Wong with shear) — only if simple sinkage drag feels wrong.

## Risks

- **Low-speed tire stability** is the hardest problem here; budget real time for M3.
- **Solid-axle constraint stiffness** in Jolt at 1 kHz — if links go soft, fall back to a
  custom axle-as-generalized-coordinate model (articulation angle as one DOF).
- **bgfx shader workflow** (`$input/$output` varyings, `shaderc` per backend) has a learning
  curve; get it right in M0 so it never bites again.

## Ideas

### Import cars from Automation (user idea, 2026-10-14; not on the roadmap)

Automation (the car-company game) exports to BeamNG.drive as a mod zip: a `.dae` body mesh plus `.jbeam`
JSON(ish) files (nodes and beams, the engine's torque curve, gearbox and final drive ratios, mass, brakes,
tyre sizes, suspension geometry and spring/damper rates) and a materials file. A `tools/import_automation.py`
could turn one into `vehicles/<name>/vehicle.json` + `sound.json` + a game-ready `.glb` (Blender headless, as
`tools/prepare_corolla_model.py` does, whose source was itself a BeamNG export):
- Mesh: drop the jbeam-flexbody split into one rigid body + Wheel_* nodes; pick the default parts config.
- Physics: map what our model has (mass and CoG from the node masses, wheelbase/track from wheel nodes,
  torque curve, ratios, tyre size, spring rates -> ride frequency, drive layout, ABS/TC) and print what it
  can't (jbeam is a soft-body truss; ours is rigid body + axles, so chassis flex and damage are dropped).
- Needs: jbeam's relaxed JSON (comments, trailing commas, missing commas), the "slots" part tree, and
  Automation's per-export file names. Engine sound: map its cylinder count/layout to our synth.

Not committed to; parked here until wanted.

### Drive anywhere (sketched 2026-10-13, not on the roadmap)

Requested: "if the player drives to the edge of the map it could load in the next area from geospatial
data automatically so you could effectively drive around the whole world". Viable: the precision
(Jolt doubles, camera-relative rendering) and the streaming (physics tiles, LOD nodes, scenery cells,
all sampled from `worldHeight`) are built. Missing: data in pages instead of one map, recentring the
coordinates as you go, derived data (sea, wetness, biome) without a whole-map pass, and fetching.

#### Decisions
- **Regions, then the world.** A region is a few hundred km square in ONE conformal projection
  (transverse Mercator about its centre: scale error < 0.1 % at 200 km, so no seams between pages and
  no curvature fix inside it). The whole world is regions handed over at their overlap (stage 6), not a
  global projection. Poles and the date line are out of scope.
- **Pages:** 16 km squares of the region's 32 m grid (513² samples, sharing the edge row with the
  neighbour): `height.r16` (+ per-page offset in the manifest) and `wet.r8` (flow accumulation, computed
  over the whole region offline so rivers cross pages). ~0.8 MB a page; all-sea pages aren't stored.
  A region-wide overview grid (256 m) is always resident, so far LOD nodes and the map never wait.
- **worldHeight keeps its signature.** Map coordinates become region-local minus a page-snapped
  *rebase origin*; worldHeight/Surface/Wetness look the page up in an LRU cache (5 x 5 around the
  truck, prefetched along the velocity, loaded on the worker pool) and fall back to the overview if a
  page isn't in yet (physics never sees the fallback: a missing page under the truck loads inline,
  counted like a tile stall).
- **Rebase:** when the truck is > 8 km from the origin, shift it by whole pages: Jolt bodies, physics
  tiles, LOD node cache, scenery and grass cells (keyed by global page/cell index, so only the offset
  changes, nothing rebuilds), dust, trail, camera, replay. Float map coordinates then stay within
  ~12 km (1 mm steps), as on the cape today. Scenery hashes on global cell index so it doesn't reshuffle.
- **Data stays out of git:** regions live in `.cache/regions/<name>/` (gitignored), built by the
  importer; git holds only `assets/regions/<name>/region.json` (projection, page list, biome, rainfall,
  sea level, spawns). Disk is tight (~6 GB): the first region is ~110 MB plus ~400 MB of DEM tiles
  that are deleted after the build.
- **Biome per region first** (one biome.json, as maps have now); land-cover-driven biomes later.

#### Stages
1. **Region importer.** `tools/import_region.py <name> <lat> <lon> <size_km> [--sea] [--rainfall]`:
   GLO-30 tiles -> one TM grid -> sea/seabed (as `--sea` now) -> flow accumulation -> pages + overview +
   region.json. First region `wcape`: 192 km centred (-33.70, 19.00): Cape Point to Ceres, Worcester and
   Hermanus (12 x 12 pages, ~half sea). Check: pages stitch exactly (shared edges equal), cape map
   heights match within a sample where they overlap.
2. **Paged world.** `worldLoad` takes a region; page cache + overview fallback behind worldHeight /
   worldSurface / worldWetness / worldAltitude; quadtree root = the region (256 km, 12 levels; far plane
   stays 20 km so only near nodes matter); edge wall at the region edge. Done when the cape spawn plays
   as today from the region (same fps, no hitches) and a scripted 30 km drive streams pages in.
3. **Rebase.** As above, one function `worldRebase(dx, dz)` fanning out to each system's shift hook.
   vehicle_test: parked across a rebase (no jump, no velocity change, replay still deterministic);
   a teleport 150 km out holds still. Done when Cape Point -> Ceres drives with no hitch or wobble.
4. **The game around it.** Minimap/Tab map from the overview (plus per-page images as they load), sun
   latitude from the truck's position, spawn list per region on the title screen, loading only the
   pages round the spawn (seconds, not the whole region).
5. **Fetch on demand (optional).** ponytail first cut: the game runs the importer for the next ring
   of pages as a background process (needs the Python venv), not a C++ COG/HTTP reader. A real reader
   (libtiff + deflate, NSURLSession) only if it ships beyond this Mac. Bandwidth is no issue (one
   1° tile per ~45 min at 150 km/h).
6. **The world.** Regions on a fixed grid overlapping by one page; at the overlap hand the truck over
   to the next region's projection (position, and heading rotated by the meridian convergence),
   rebasing as in stage 3. Biomes from ESA WorldCover / Köppen classes mapped to biome.json files;
   needs a plant library per climate (desert, forest, tundra...) — the real limit, content not code.
   Seabed from GEBCO. OSM roads streamed per page (M7 stage 7) fit the same pages.

#### Risks
- Things that assume one map with fixed bounds (map image, edge wall, scenery cell indices, the
  procedural maps sharing the code path): grep `worldMap().size` before stage 2.
- The flow-accumulation wetness is global; per-region is fine, cross-region rivers will be cut at the
  handover (stage 6).
- Disk: a whole country is GBs. Keep only the pages near the truck once fetching exists.

### Gameplay loop: exploration + the journey (sketched 2026-10-13, undecided)

The user leans to exploration ("definitely exploration but I also like the journey") but hasn't
decided. The journey is how you get to new places; exploring is why you set off.

1. **Pick somewhere unvisited.** The Tab map shows what you know; the rest is hints (a pass name,
   a track, a peak).
2. **Plan it:** fuel range, daylight, fuel stops, where to camp.
3. **Drive it:** long road stretches (autopilot, sim rate), then the hard bits where the physics matters.
4. **Discover:** stopping near a viewpoint / pass / campsite / peak / lighthouse logs it in a journal
   (date, time, distance, a screenshot) and fills in the map round it.
5. **Kit widens the range:** long-range tank, jerry cans, roof tent (sleep anywhere), recovery gear.

Stakes are the world, not a score: running dry, nightfall, a puncture far out, stuck alone.
Data: OSM `tourism=viewpoint`, `tourism=camp_site`, `mountain_pass=yes`, `natural=peak`,
`man_made=lighthouse`, via `tools/import_places.py`. Smallest slice: import them, "discovered" within
~100 m when stopped, a journal list, greyed icons on the Tab map until visited.
Open: a reason to go that isn't a checklist; jobs (deliveries to remote lodges) could layer on if
exploring alone feels thin. Other loops considered: pure journeys (ETS-style), jobs/contracts,
trail mastery (MudRunner's ground, "overdone").
