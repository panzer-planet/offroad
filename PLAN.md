# Offroad — plan

Goal: a desktop 4x4 sim where the truck behaves like a real truck on rocks, mud, sand and water (articulation,
traction, low-range crawling), on real terrain, rendered with bgfx. Its direction is **overlanding**: journeys
where fuel, daylight, load and the ground matter, in the spirit of Flight Simulator and Euro Truck Simulator
("sometimes even boredom"), not trail challenges or recovery puzzles.

This file is the short version: the design, where things stand and what's next. [NOTES.md](NOTES.md) holds the
detailed, dated record (measurements, fixes, why things are the way they are); the section names below match
its headings. [README.md](README.md) covers building, running and the tools.

## Core decisions

| Concern | Choice | Why |
|---|---|---|
| Rendering | **bgfx** (bgfx.cmake, FetchContent) | Metal on macOS, Direct3D 11 on Windows (bgfx's default there: faster than its D3D12 here); shaders compiled per backend at build time. |
| Window / input | **GLFW** | Small, gamepad API built in. |
| Rigid bodies | **Jolt Physics**, double precision | Heightfields, casts, constraints, deterministic; doubles for 64 km maps. |
| Vehicle model | **Our own code** on Jolt | Tyres, axles, drivetrain are where "accurate" lives. |
| Debug UI | **Dear ImGui** + **ImPlot** | Live plots of slip, load and torque instead of tuning by feel. |
| Audio | **miniaudio**, synthesised engine/tyre/wind/water | Samples are on the roadmap (the synth has hit its ceiling). |
| Terrain | heights from a function: a Copernicus GLO-30 crop in git plus deterministic detail noise | One `worldHeight` for physics, render and scenery at any LOD. |
| Data | imported offline from OSM, Copernicus and Microsoft's footprints by `tools/`, committed as JSON | Reproducible, no network at run time. |
| Build | CMake ≥ 3.24, C++20; macOS (Clang) and Windows (MSVC, Ninja) | CI builds and tests both. |

Not planned: ray tracing / full GI (bgfx has none; cheap tricks get ~90 %), multiplayer.

## Layout

```
src/main.cpp        window, loop, fixed 1 kHz physics step, title / loading / drive states, camera, measuring hooks
src/sim.*           Jolt world, the vehicle (tyres, axles, drivetrain, aids, wading, chassis flex), physics tiles
src/world.*         maps: DEM + noise heights, surfaces, roads (profiles, carving, bridges, paint), water, buildings'
                    ground, places, landuse; the worker pool
src/terrain.*       CDLOD terrain quadtree, water meshes; src/scenery.*, src/grass.* plants; src/buildings.*
src/render.*        bgfx: lighting, shadows, atmosphere, clouds, water, post (TAA, AO, bloom, blurs, flare), probe
src/chassis.*       the Defender's live axles and suspension links; src/model.* glTF loading and drawing
src/ui.*            HUD, dashboard, maps, menus, telemetry; src/title.* the title's cinematic; src/sky.* sun, moon, sky
src/roaddriver.*    routes and the road autopilot; src/course.* pure pursuit; src/proving.* obstacle maps
src/audio.*, dust.*, settings.*, json.h
shaders/            .sc programs and shared .sh includes
vehicles/<id>/      vehicle.json + sound.json per vehicle
assets/             maps, models, textures, scenery
tests/              vehicle_test (headless physics and world), sky_test, scenery_test
tools/              importers, model and texture prep, benchmark (see README)
```

## Where things stand

**Physics** (NOTES: Physics model, Drivetrain types, Tyre model, Drivetrain losses, Chassis flex, Virtual ECU).
Fixed 1 kHz step. Chassis as one Jolt body, or two halves on a torsion spring for a ladder frame. Solid axles as
their own bodies on SixDOF joints (heave + roll), coils, bump stops and straps as forces; independent suspension
per axle as an option (the Corolla). Tyres: carcass deflection with relaxation length into a combined-slip Magic
Formula, a spring at standstill (holds on 30 degrees), per-surface drop past the peak; tyre pressure changes the
patch. Surfaces dirt, rock, gravel, mud, sand, tarmac with Bekker-style sinkage. Drivetrain solved as velocity
constraints: clutch, gearbox, transfer box with low range, centre diff, axle diffs and lockers, permanent or
part-time 4WD or FWD, auto or manual box, losses, bearing drag, load stalls. Per-vehicle ECU (pedal maps, idle,
crawl, limiter). ABS and traction control as brake modulators. Wading with buoyancy, drag and intake flooding.
Fuel burnt from the engine's indicated work.

**Vehicles** (NOTES: Vehicle definitions, Land Cruiser 79, Toyota Corolla). Defender 110 Puma (the reference),
Land Cruiser 79 single cab V8 (real tyres and wheelbase since 2026-10-17), Corolla AE101. Every number in `vehicle.json`, sourced or marked "verify";
validated against published figures in `vehicle_test` (0-100, top speed, braking, turning circle, RTI, fuel,
elk test). The Defender's model has a real ladder chassis with axles, coils, links and prop shafts that
articulate with the sim (NOTES: Core decisions, "Defender underside").

**World and maps** (NOTES: M7, Cape Peninsula map, Prince Albert and the Swartberg Pass, Proving ground map).
Heights from a function sampled on worker threads by physics tiles (64 m, 1 m spacing), a CDLOD render quadtree
(far plane up to 80 km) and scenery. Floating origin for the renderer, doubles in Jolt. Maps: `cape` (64 km,
sea, 1.2 M buildings to generate), `swartberg` (64 km, a town with every street and building, the pass),
`sani` (16 km), plus the `proving` and `elk` obstacle maps and the procedural `testground`. A play area wall
near each real map's edge with a visible curtain. Micro relief (gullies, hummocks) on the real maps.

**Roads** (NOTES: Roads, autopilot and traffic). From OSM: profiled to grade limits, carved into the ground with
batters, painted in the terrain shader (SA markings, junction mouths, stop and give-way lines, urban edges),
smooth circular-arc curves, bridges and grade separation with decks, piers and colliders, junction fillets.
A road driver: Dijkstra routes by travel time, lanes, speeds from bends and crests, stop signs; it's the
player's road autopilot (plan on the Tab map, P to drive) and the base for AI traffic.

**Water** (NOTES: Cape Peninsula map, Inland water). The sea (depth-aware shading, refraction, surf and swash) and
OSM lakes, dams and rivers at their own levels, carved into the ground; spray, wakes, a wet line on the body.

**Scenery and buildings** (NOTES: M7 stages 4-5c, Fynbos, Buildings). Per-map biomes of instanced plants with LODs,
impostors, wind and a triangle budget; dense grass. Buildings from footprints: per-chunk meshes at three levels
of detail (close: frames, sills, gutters, stoeps; detailed: windows, doors, chimneys, burglar bars; plain), far
boxes past the range, textured materials (brick, plaster, block, tile, iron) tinting a palette per map, the ground
levelled under each, box colliders near the truck.

**Rendering** (NOTES: Graphics: breathtaking, Time of day). Linear HDR with an AgX-style tonemap and eye
adaptation; Hillaire atmosphere and aerial perspective; real sun and moon; sky-lit ambient (L1 SH) and terrain
sky visibility; cascaded shadows; flat or volumetric clouds with shadows; bloom; TAA (or MSAA); SSAO; a reflection
probe round the truck; motion blur, depth of field and lens flare; terrain materials with strata; headlights.
Presets Low / Medium / High; full screen.

**Platforms and budgets.** macOS on the dev iMac (Radeon Pro Vega 20) is the floor: Low and Medium 60 fps, High 30
(capped there). Windows on the EVO-X2 (Radeon 8060S, integrated) runs Direct3D 11: High ~93 fps uncapped on the
Cape's N2 bench. The user's RX 6700 XT is the mid reference. Vulkan crashes at the first scenery; D3D12 works but
is slower than D3D11 here.

**Animals** (NOTES: Animals). Skinned, animated models; scrub hares and springbok on the Swartberg map that graze,
look up at the truck and run from it. The direction is now a Snowrunner / Pokemon Snap hybrid: animals to find and
photograph on the journeys. Story mode's first slice: the opening placeholder, the camera store tutorial (R4,000, a
first camera, a first photo), leaving Cape Town on the N1 (placeholder), to be continued (NOTES: Story mode). On foot (F): first-person walking, running, crouching and jumping round the truck
(NOTES: On foot).

**Game** (NOTES: Overlanding, M7 stage 6). Title screen with a cinematic on Chapman's Peak, map and vehicle select;
Tab map and minimap with places, fuel stations, roads and buildings; the trail; time of day real or fixed; fuel
with running dry; the road autopilot. No refuelling, payload, journey, save or camp yet.

## Roadmap

In order unless the user says otherwise:

1. **Overlanding, first slice** (cape map; NOTES: Overlanding).
   - **Refuelling** at the 460 imported fuel stations: stop close by, press a button.
   - **Payload:** jerry cans, water, tent, recovery kit as masses on the body, chosen before setting off; jerry
     cans empty as you drive.
   - **One journey:** Cape Point to Bloubergstrand, off the tar where possible; running dry is a real failure.
   - **Save and resume** mid-journey: position, fuel, load, time of day.
   - Then: sim rate (1-4x, when safe), camp and sleep, faults (punctures, overheating), water and food.
2. **Ultra preset** (NOTES: Graphics: breathtaking). Target: 1080p at 30 fps or better on the 8060S at the worst of
   the N2 bench (`spike_bench.py n2`, noon, `OFFROAD_VSYNC=0`; Khayelitsha's buildings). Meant for RTX 5080-class
   cards; the 8060S and the RX 6700 XT are what get measured. The 8060S shares memory bandwidth with the CPU, so an
   effect that only blows the budget there may be bandwidth-bound, not dear on a discrete card. Also a "Native"
   resolution option (rendering is capped at 1080p today, so full screen on a bigger monitor is stretched).
3. **Wildlife and photography** (NOTES: Animals): more behaviours and clips, a kudu, photo mode with scoring and an
   album. The scorer is deterministic and gives its reasons as facts from the game, not pixels: the subject and its
   keypoints in frame or cut (horns, feet), its share of the frame, distance, the light (golden hour, against the
   sun), the horizon's tilt, motion blur, the camera's quality. The money comes from those alone; the editor's note
   is written from them (canned sentences first, a model's voice later: Ideas, AI as flavour).
4. **Sample-based engine sound:** recorded loops crossfaded and pitched by rpm and load, synth turbo and clatter on
   top; `sound.engine.type` selects it.
5. **Hand-made landmarks** (NOTES: Buildings): the Cape Point lighthouse, Sani Mountain Lodge, farm stalls as
   resupply points.
6. **AI traffic** on the road driver: spawned round the player, gaps, giving way.

Smaller items, any time:
- **Vehicles:** front-wheel self-steer (steering compliance, caster), load sensitivity of mu and the Magic
  Formula's E term; the V8 short-shifting or feathering so 2H launches on dirt don't sit on the limiter; per-axle track and ride frequency (the LC79's
  treads and leaves); the Corolla's strut geometry (camber, roll centre, torque steer).
- **Proving ground:** a twister sized for the LC79's wheelbase, station 10 (see-saw, tilting platform, timed lap).
- **Graphics:** grass shadows on High; a headlight shadow map; eye adaptation from the image; Vulkan's crash;
  terrain normal maps, height blending and wet/dusty states; window textures on buildings.
- **Title and loading:** terrain behind the title menu.
- **Damage (later):** dents first, then damage that matters (a bent tie-rod pulls, a holed sump leaks).

## Known gaps

The ones that matter most; each area's full list is at the end of its NOTES section.
- No positional audio; the engine synth sounds artificial.
- Roads: urban speed limits aren't told from rural; no lane changes, U-turns or traffic signal states in the road
  driver; OSM and the 32 m DEM disagree on Chapman's Peak's cliff section.
- Water: the seabed is made up (no bathymetry); no current; no flooding of the cab over time.
- Buildings: one storey everywhere (no heights in the data); suburbs without their streets on the Cape; L-shaped
  houses get flat roofs and rectangle colliders.
- The physics view and the rear body don't show the chassis flex; the Defender's exhaust clips its rear coil.
- Exposure is metered from the sky model, not the image.

## Deliberately deferred

- Deformable terrain and mud ruts (GPU heightfield edits plus collision rebuilds).
- Winch, tyre deformation, multiplayer.
- Full terramechanics (Bekker-Wong with shear), unless the simple sinkage feels wrong.

## Ideas (not on the roadmap)

- **Drive anywhere:** regions in one conformal projection, 16 km pages streamed round the truck, rebasing, then the
  world as regions handed over at their overlap (NOTES: Drive anywhere, with stages and risks).
- **Exploration loop:** pick somewhere unvisited, plan, drive, discover viewpoints, passes and campsites into a
  journal; kit widens the range (NOTES: Gameplay loop).
- **Import cars from Automation** via its BeamNG export (NOTES: Import cars from Automation).
- **AI as flavour** (local models: Whisper, an LLM, Kokoro; Lemonade on the EVO-X2's NPU). Rules: never load-bearing
  (each has a canned fallback and the game is whole without it); gated by the hardware found at launch (the iMac,
  the floor, gets the fallback); an optional download; grounded (no fact leaves the model that didn't enter it as
  game state); logged, capped and tested with seeded snapshots; Steam's AI disclosure and the models' licences
  checked. In order, each useful without AI:
  1. **The photo editor's note: built** as **Marlene** (an engine codename, src/marlene.h): the scorer's facts as plain
     observations to a local model through Embeddable Lemonade (ai/lemonade, git-ignored), a reply in the voice of
     assets/marlene/persona.json (a stand-in picture editor: who speaks is undecided), checked (no numbers, other
     animals or invented history; else the canned note) and read aloud by Kokoro. The scorer, never the model, sets
     the price. On the EVO-X2's XDNA2 NPU Mistral 7B with example replies won the prompt experiments of 2026-10-18
     (4 s and 17 words a reply, the closest to the facts), Llama 3.1 8B a close second; Gemma 3 4B copies examples,
     Phi-4-mini rambles, gpt-oss 20B takes 50 s and ignores the moods; a sketch of the character turned models into
     caricatures, and a second checking pass made replies worse. Windows only; a GPU/CPU model when there's no NPU.
  2. **The field journal:** an event log (crossings, recoveries, first sightings), which save and the exploration
     loop need anyway, written up as the trip's diary at the end of a journey, and at camp once there is one.
  3. **Commissions:** a client's brief ("a black-backed jackal, golden hour, near the pan") as JSON against a
     schema, every field checked against the species and biome tables; the model only adds the client's voice.
  4. **The radio ranger:** hold the PTT, speak, a ranger answers in character over VHF static (the latency is the
     radio's "stand by"). Answers only from tools into the world: animals seen, roads, places, water depth on a
     crossing against the vehicle's wading height; each kind of question is a tool to build. Kokoro likely has no
     South African voice. Last, as an experiment on the EVO-X2.
