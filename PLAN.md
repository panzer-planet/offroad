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

## Next up

- **Large maps and a LOD system** (requested): the 512 m single-mesh terrain and per-object draws
  won't scale. Terrain in chunks with distance LOD (geomipmapping or clipmaps) and skirts; physics
  heightfield per chunk, loaded around the truck; object LODs (mesh LODs, then billboard impostors
  for distant trees) chosen by screen size; instanced drawing for scenery; streaming chunks of
  terrain + scenery in and out; shadow cascades so near shadows stay sharp over a big map.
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
