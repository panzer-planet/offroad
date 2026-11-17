# Offroad

A desktop 4x4 simulator where the truck behaves like a real truck on rocks, mud, sand and water: solid axles
that articulate, open and locking diffs, low range, tyre pressure, wading. It's set on real terrain: the Cape
Peninsula, Sani Pass, and Prince Albert with the Swartberg Pass, from elevation data and OpenStreetMap. C++20 on
[bgfx](https://github.com/bkaradzic/bgfx), [Jolt Physics](https://github.com/jrouwe/JoltPhysics), GLFW, Dear
ImGui and miniaudio; it runs on macOS (Metal) and Windows (Direct3D 11).

The direction is overlanding: long journeys where fuel, daylight and the ground matter. See [PLAN.md](PLAN.md)
for the design and roadmap, [NOTES.md](NOTES.md) for the detailed engineering record (measurements, fixes and
the reasons behind them), and [CREDITS.md](CREDITS.md) for the models, textures and data.

## Vehicles

| Id | Vehicle | Drivetrain |
|---|---|---|
| `defender110` | Land Rover Defender 110 Puma, 2.4 TDCi (the reference truck) | permanent 4WD, LT230, lockable centre diff |
| `landcruiser70` | Toyota Land Cruiser 79 single cab, 4.5 V8 | part-time 4WD (2H / 4H / 4L), diff lockers |
| `corolla` | Toyota Corolla 1.6 (AE101) sedan | front-wheel drive, independent suspension |

Every number lives in `vehicles/<id>/vehicle.json` (and the engine sound in `sound.json` beside it), hot-reloaded
and editable in the params panel (F1).

## Maps

| Name | What | Data |
|---|---|---|
| `cape` | Cape Peninsula, 64 km: Cape Point to Bloubergstrand, the Cape Flats, the sea | in git, except its buildings (below) |
| `swartberg` | Prince Albert and the Swartberg Pass, 64 km, every street and building | in git |
| `sani` | Sani Pass, 16 km | in git |
| `marion` | Prince Edward Islands, 64 km | in git |
| `oxford` | Oxford, England, 16 km: every street in the city, 70,000 buildings, the Thames and the Cherwell | in git |
| `proving` | proving ground: axle twister, RTI ramp, side slopes, steps, rock garden, mud and sand | `obstacles.json` |
| `elk` | ISO 3888-2 elk test lane | `obstacles.json` |
| `testground` | procedural hills | none |
| `enclosure` | a 30 x 30 m pen of hares and springbok, for trying the photo scorer (`--map` only) | none |

The title screen's Story starts the game proper (below); Free roam picks a map and vehicle to drive (`--map <name>`
and `--vehicle <id>` skip the title).

**Story** (first slice, `src/story.*`): a placeholder card for the opening cutscene; the camera store (`store`, interior
only, no vehicle: R4,000 to buy a first camera, a short tutorial, then F at the door); leaving Cape Town on the N1 in
the Corolla at golden hour (for now the road autopilot and the chase camera, letterboxed; Space skips); "to be
continued". Nothing is saved yet.

The Cape's 1.2 million buildings (Microsoft's footprints, 105 MB) aren't committed. Generate them once (Python 3,
no packages needed):

```
python3 -I tools/fetch_ms_buildings.py cape    # ~120 MB download into .cache/buildings/
python3 -I tools/import_buildings.py cape --fetch  # assets/maps/cape/buildings.json, ~2 min (--fetch: the CBD towers' heights from OSM, once)
```

Without them the Cape has no buildings; the first load after importing writes `buildings.bin` beside the JSON,
a cache that makes later loads fast.

## Building

You need CMake 3.24 or newer and a C++20 compiler. The first configure downloads bgfx, GLFW, Jolt, ImGui, ImPlot
and miniaudio (bgfx's checkout is ~700 MB), and the first build compiles bgfx's shader tools (~1200 steps);
later builds only recompile the game.

**macOS** (Xcode command line tools):

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/offroad
```

**Windows** (Visual Studio 2022 or 2026 with the C++ workload, plus Ninja; from a "x64 Native Tools" prompt, or
after calling `vcvars64.bat`):

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
build\offroad.exe
```

The game finds its files in the source tree it was built from, so run the binary from anywhere, but keep the checkout
where it was built; a packaged copy finds them beside itself instead.

**A copy to share:** `python3 -I tools/package.py` builds a Release with the C++ runtime linked in (no Visual C++
Redistributable needed) and zips it with the assets and vehicles into `dist/offroad-<platform>-<commit>.zip`
(~90 MB with the Cape's buildings; `--no-cape-buildings` leaves them out). Unzip and run `offroad.exe`; settings
stay in its folder.

**Releases:** pushing a tag `vX.Y.Z` (`git tag v0.1.0 && git push origin v0.1.0`) runs `.github/workflows/release.yml`:
it packages Windows and macOS (Intel) zips, `offroad-windows-v0.1.0.zip` and `offroad-macos-v0.1.0.zip`, with the
Cape's buildings generated on the runner (left out, with a warning in the job summary, if that fails), and publishes
them as a GitHub Release with generated notes; a tag with a `-` (`v0.2.0-rc1`) makes a pre-release. Run by hand
(Actions, release, Run workflow) it only builds the zips as workflow artifacts. A manual run on `main` also fills the
caches (footprints, dependencies, compiler) that later tags start from. GitHub Actions has to be unblocked on the
account (billing) first.

## Running

```
offroad [--map <name>] [--vehicle <id>] [--spawn <x> <z>]
```

`--spawn` places the truck at map coordinates in metres from the map's centre. Graphics settings (presets Low /
Medium / High / Ultra, anti-aliasing, shadows, clouds, reflections, full screen and so on) are in the pause menu (Esc)
and saved in `params/settings.json`.

Controls (keyboard; a gamepad works too, and the pause menu lists everything):

| Key | |
|---|---|
| W / S, A / D | throttle / brake (reverse when stopped), steer |
| Space | handbrake |
| I | engine on / off |
| L | low range |
| C | centre diff lock; 2H / 4H on a part-time 4WD |
| X / Z | rear / front diff lock, where fitted |
| M, Q / E | manual / auto box, shift down / up |
| B / T | ABS / traction control |
| [ / ] | tyre pressure down / up |
| H | headlights: low, high, off |
| N | sound on / off |
| V | reset the camera |
| Tab | map (right-click it to plan a road route; P drives it on autopilot) |
| + / - | map zoom, minimap range |
| R, Shift-R | restart, right the truck where it is |
| 1-9 | proving ground: drop at a station |
| F1 / F2 / F3 | telemetry and params panels / save the last 30 s to CSV / physics view |
| F11 | full screen |
| F | get out (beside the driver's door) / back in (within reach of the truck; pad: R3); the handbrake stays as you left it |
| on foot: mouse, W A S D | look, walk; Shift runs, Ctrl crouches (animals let you get closer), Space jumps |
| on foot: right mouse, wheel, left mouse | raise the photo camera, zoom, take a photo (into `photos/`) |
| E | in Story: buy what you're looking at |
| Esc | pause |

On foot, the mouse cursor is captured for looking around. It is released in the pause menu, main menu and map,
and when switching to another window.
Double-clicking a location on the full map fast-travels with the vehicle. On foot, you arrive beside its driver's
door and remain in first-person mode.

## Tests

```
ctest --test-dir build --output-on-failure
```

`vehicle_test` (headless physics against published figures: weight distribution, ride frequency, 0-100,
braking, turning circle, diff behaviour, wading, the road and building geometry, determinism; ~80 s),
`sky_test` (sun, moon, atmosphere, clouds, tonemap), `scenery_test`, `photo_test` (the photo scorer) and
`marlene_test` (Marlene's text handling). GitHub Actions builds and tests on
Windows and Intel macOS (`.github/workflows/build.yml`).

## Data and tools

Everything in `assets/` that's committed can be regenerated by the tools; their header comments say how and
from what. The importers use only Python's standard library, apart from `import_dem.py` (numpy, tifffile).
The model and texture tools run in Blender, headless:
`blender --background --factory-startup --python tools/<tool>.py`.

| Tool | Writes |
|---|---|
| `import_dem.py` | a map's `height.r16` and `map.json` from Copernicus GLO-30 |
| `import_roads.py` | `roads.json`, the road network from OpenStreetMap |
| `import_places.py` | `places.json`: towns, peaks, passes, fuel stations |
| `import_water.py` | `water.json`: lakes, dams and rivers |
| `import_landuse.py` | `landuse.json`: orchards, vineyards, fields, furrows |
| `fetch_ms_buildings.py`, `import_buildings.py` | `buildings.json` from Microsoft's footprints and OSM |
| `prepare_defender_model.py`, `prepare_landcruiser_model.py`, `prepare_corolla_model.py` (Blender) | the vehicles' `.glb` from their Sketchfab downloads (not in git) |
| `add_defender_chassis.py` | the Defender's chassis, axles and links, added to its `.glb` after the above |
| `fix_landcruiser_geometry.py` | the LC79's real tyres and wheelbase, applied to its `.glb` after the above |
| `prepare_building_textures.py` (Blender) | the buildings' materials in `assets/textures/buildings/` |
| `spike_bench.py` | a scripted run of the game, summarising frame rate, GPU time, frame spikes and load time |
| `package.py` | a zip of the game to share (see Building) |
| `ctl.py` | drives a running game over its control port: launch it, move the camera, drive, press keys, take screenshots (see below) |

Downloads are cached in `.cache/` (gitignored).

### Remote control

`OFFROAD_CONTROL=<port>` makes the game listen on 127.0.0.1 for commands, a line each; `tools/ctl.py` speaks it
(port 7878 unless `OFFROAD_CONTROL` says otherwise) and turns screenshots into PNGs in `.cache/ctl/`:

```
python3 -I tools/ctl.py launch --map swartberg --spawn -10265 11500
python3 -I tools/ctl.py "hud 0" "look animal 0 5 90 1 35" "wait 1" "shot springbok scale=2" "spin round"
python3 -I tools/ctl.py "drive 0.5 0.2" "wait 3" state "key l" "event r" quit
```

`python3 -I tools/ctl.py --help` lists the commands: the camera (orbit, a fixed point, beside an animal), the pedals,
key taps (the F1 panels too), any `OFFROAD_EVENTS` event, settings for the run (`set antiAliasing 0`, `set sound 1`, not saved), animals, pause,
the HUD, screenshots and contact sheets.

### Measuring switches

Environment variables for what has to be set before the game starts (most are read in `main.cpp`; `OFFROAD_MONTH`, `OFFROAD_FORCELOD` and `OFFROAD_TITLESEED` in grass.cpp, scenery.cpp and title.cpp); everything
else (camera, screenshots, settings, animals) is the remote's, live:
`OFFROAD_CONTROL=<port>` (the remote, above), `OFFROAD_STATS=1` (a stats line a second and every frame spike),
`OFFROAD_PRESET=0-3` (a preset, not saved), `OFFROAD_VSYNC=0` (with a preset: no vsync or frame cap), `OFFROAD_TIME="2026-10-17
12:00"` (the clock; the default is real time at the map), `OFFROAD_DRIVE="throttle steer"`, `OFFROAD_EVENTS` (scripted
teleports, routes, keys, for `spike_bench.py`), `OFFROAD_WINDOW="x y w h"` (an unfocused window),
`OFFROAD_RENDERER=d3d11|d3d12|vulkan|metal|opengl`.
