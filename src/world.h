#pragma once

#include "sim.h"

#include <cfloat>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// The ground as a function of position, for every consumer (physics tiles, render nodes, scenery).
// A map is the procedural "testground", a proving-style map (obstacles.json) or assets/maps/<name>/ from
// tools/import_dem.py: a 32 m DEM crop plus deterministic detail noise. See NOTES.md, M7.
struct MapInfo
{
	const char* name = nullptr; // null until worldLoad
	float size;                 // m across, kLeafSize << levels; the map spans -size/2 .. size/2
	float spawnX, spawnZ, spawnHeading; // heading in degrees from +Z towards +X
	bool real;                  // DEM map: no course or markers (the testground's)
	float lat = -29.5856f, lon = 29.2871f; // centre, degrees (map.json), for the sun; the procedural maps borrow Sani's
	float utcOffset = 2.0f;     // map.json "utcOffset": its clock, hours ahead of UTC (SAST); else round(lon / 15)
	bool winterRain = false;    // map.json "rainfall": "winter" (the Cape) greens in winter; else summer rain
	bool evenRain = false;      // "rainfall": "even": rain all year (Marion), the same greenness in every month
	bool sea = false;           // map.json "seaLevel": water up to that height, to the horizon
	float seaLevel = 0.0f;      // m, the same scale as worldHeight
	bool driveLeft = true;      // map.json "driveOn": "left" (the default) or "right"
	float altitude = 0.0f;      // m above sea level of height 0 (map.json "heightOffset"), for the air's thickness
	float haze = 1.0f;          // map.json "haze": the air's aerosols, 1 = a clear day (sky.h Atmosphere)
	// The mountains' rock seen whole, linear (map.json "rock": [r, g, b], sRGB 0-255; default rock.jpg's own
	// mean), and how strongly it shows flat-lying beds on the steep faces (map.json "strata", 0-1; fs_terrain).
	float rock[4] = {0.184f, 0.150f, 0.113f, 0.0f};
	// The ground's own colour: a tint on the earth and gravel textures (map.json "soil": [r, g, b], sRGB 0-255 over
	// the textures' own, 255 each by default), and the share of flat dirt drawn bare rather than grassed
	// (map.json "bareGround", 0-1: the Karoo's 0.8; the grass field itself is the biome's "grass").
	float soil[3] = {1.0f, 1.0f, 1.0f};
	float bareGround = 0.0f;
	float grassLine = 1e9f;     // map.json "grassLine": worldGrassLine
	float clouds = 0.35f;      // map.json "clouds": the share of the sky the cumulus cover (0..1); past 1 overcast,
	                           // the thinnest of it (c - 1) / c thick (Marion's 1.8: grey, a break now and then)
	float cloudBase = 1500.0f;  // map.json "cloudBase": their base, m above sea level
	// The drivable part (map.json "playArea": [[x0, z0, x1, z1], ...], boxes in the map's metres, x0 < x1): the edge
	// wall (sim.cpp) holds the truck inside their union; the rest is scenery. Without it, the square 100 m inside the
	// map's edge (proving-style maps too); empty on the testground (its road tests run past the edge). playEdges: the union's outline, the stretches of the boxes' sides no other
	// box covers, as [x0, z0, x1, z1] (worldPlayEdge: the edge wall, the "turn back" message, the barrier curtain).
	std::vector<float> playArea, playEdges;
	float roughness = 1.0f;     // map.json "roughness": the off-road ditches and hummocks, 0 none .. 2 (world.cpp microRelief)
	// map.json "buildingRange": m from the eye the buildings are drawn whole (buildings.cpp), plain boxes past it; a
	// city's thousands a km2 want it short (the cape's 1.2 M).
	float buildingRange = 7000.0f;
	// map.json "buildingPalette": "cape" for face brick and tile roofs, townships' block and iron (buildings.cpp);
	// "england" for brick and Cotswold stone under slate and clay tile, no bars; else the Karoo's plaster and iron.
	bool capePalette = false, englandPalette = false;
};
// A map label from assets/maps/<name>/places.json (tools/import_places.py, OpenStreetMap): rank 0 shows
// on the whole map, higher ranks as the view closes in; the file lists them most important first, then
// every fuel station (kFuel, the refuelling points).
struct Place
{
	enum Kind { kTown, kPeak, kPass, kCape, kIsland, kBay, kArea, kFuel } kind;
	std::string name;
	int rank;
	float x, z;
	int ele; // m, peaks; 0 if unknown
};
// The road network from assets/maps/<name>/roads.json (tools/import_roads.py, OpenStreetMap; the format is
// described there): graph nodes at junctions and way ends, edges between them carrying the polyline (both
// ends included, a oneway runs a -> b) and its way's attributes, and the junction controls on them. The
// polylines are smooth curves (world.cpp smoothRoads: OSM's corners rounded into arcs at load), and a node
// where just two edges meet sits on its arc, up to a road's half width from OSM's point.
struct RoadWay
{
	std::string ref, name, highway; // ref "N2" or "M65;R44"; highway the OSM class ("primary", "motorway_link")
	enum Surface { kPaved, kGravel, kDirt } surface;
	bool oneway, bridge, tunnel, roundabout;
	int lanes, maxspeed; // lanes 0 if unknown; km/h, OSM's or a per-class default
	int layer;           // a bridge's OSM layer (0 untagged): of two crossing bridges the higher is on top
};
struct RoadEdge
{
	int a, b, way;
	std::vector<float> xz; // x0, z0, x1, z1, ...
	float minX, minZ, maxX, maxZ;
};
struct RoadControl
{
	enum Kind { kStop, kGiveWay, kSignals, kMiniRoundabout } kind;
	float x, z;
	int edge;
};
struct Roads
{
	std::vector<float> nodes; // x, z per node
	std::vector<RoadWay> ways;
	std::vector<RoadEdge> edges;
	std::vector<RoadControl> controls;
};
// A building from assets/maps/<name>/buildings.json (tools/import_buildings.py, OpenStreetMap and Microsoft's
// footprints): its footprint, kind and storeys. The ground is levelled under it to base (the mean of the ground
// round its footprint, at load), so it neither floats nor sinks; buildings.cpp draws and collides them.
struct Building
{
	enum Kind { kHouse, kShop, kShed, kChurch, kTank } kind;
	int levels;            // storeys, 1-60 (7 and up: a tower, buildings.cpp)
	std::string name;      // OSM's, "" mostly
	std::vector<float> xz; // footprint, counter-clockwise seen from above: x0, z0, x1, z1, ...
	float minX, minZ, maxX, maxZ;
	float base;            // m, worldHeight's scale: its floor
};
// mapDir holds <name>/map.json + height.r16 (+ places, roads, buildings, landuse, water .json), or obstacles.json
// (+ water.json) for a proving-style map; ignored for "testground". False if the files are missing.
bool worldLoad(const char* name, const char* mapDir);
void worldUnload(); // also stops the worker pool
const MapInfo& worldMap();
// The signed distance from (x, z) to the play area's outline (MapInfo playEdges): + inside, - outside; the nearest
// point on it in *nx, *nz. FLT_MAX on a map without one.
float worldPlayEdge(float x, float z, float* nx = nullptr, float* nz = nullptr);
// The water's surface at (x, z) (worldHeight's scale): a lake's or flowing river's where there is one (or the sea's, if
// higher; inland water below), else the sea level on a map with one, else -FLT_MAX. Under water where the ground is lower;
// wading, flooding, the effects (dust.cpp), scenery and the camera all ask here.
float waterLevelAt(float x, float z);
const std::vector<Place>& worldPlaces(); // empty without places.json
const Roads& worldRoads();               // empty without roads.json
const std::vector<Building>& worldBuildings(); // empty without buildings.json
// worldBuildings' indices by minZ (made at load), and the most any spans in z.
const std::vector<uint32_t>& worldBuildingsByZ(float* tallest);
// m from (x, z) to the nearest building's wall, negative inside one; reach if none is nearer than that.
float worldBuildingDistance(float x, float z, float reach);
// Cultivated land from assets/maps/<name>/landuse.json (tools/import_landuse.py, OpenStreetMap) on an 8 m
// grid: a Landuse in the low bits, | kNearWater within ~12 m of a canal, furrow, stream or river.
enum Landuse { kWild, kFarmland, kOrchard, kOlive, kVineyard };
constexpr int kNearWater = 8;
int worldLanduse(float x, float z);
// The direction an orchard's or vineyard's rows run at (x, z): radians from +x towards +z, 0..pi, along the
// field's long axis; -1 outside them.
float worldRowAngle(float x, float z);
// Inland water from assets/maps/<name>/water.json (tools/import_water.py, OpenStreetMap): lakes, dams and vleis each at a
// level from the ground round its shore, rivers along their course; worldHeight carves their beds (a dry river's, sand, too).
// Their surface for drawing (terrain.cpp): quads, 4 corners each (x, y, z per corner), in map coordinates.
void worldWaterQuads(std::vector<float>& xyz);
// The whole map as an n x n ABGR image, north up and west left: hill-shaded surface colours, the
// sea tinted by depth, faint contours. Built on the worker pool and drained: call it at load. dirt, if
// given, colours the dirt (thread-safe; spacing is the texel size) in place of its kSurfaces colour.
void worldMapImage(int n, uint32_t* abgr, uint32_t (*dirt)(float x, float z, float spacing) = nullptr);

constexpr float kLeafSize = 64.0f; // m: a physics tile, and the finest render node

// Ground height. spacing is the caller's sample spacing: detail noise with wavelengths under
// 2 x spacing is left out, so a coarse LOD mesh doesn't alias the 1 m bumps and the geomorph fades
// them in; the road carving's edges widen to 1.5 x spacing and fade out from 16 to 64 m. Physics
// samples at 1 m. Pure and thread-safe.
float worldHeight(float x, float z, float spacing = 1.0f);
// The DEM alone at (x, z): no roads carved, no detail noise (for measuring the roads against it).
float worldDemHeight(float x, float z);
// Rise over run of the DEM (no detail noise): what surface and texture choice are based on, so
// every LOD level agrees and the ground under the tyre is what's drawn.
float worldSlope(float x, float z);
// On a road (within its half width) the road's: tarmac, gravel or dirt. roads = false gives the ground as
// it would be without them (the terrain's blend under a road's edge, the map image).
Surface worldSurface(float x, float z, bool roads = true);
// 0..1 how much of a spacing-wide footprint round (x, z) is road surface: at 1 m, 1 on the road and 0 off
// it; wider footprints (coarse LODs) reach spacing / 2 past the edge with the road's share. surface, if
// given, gets that road's. Roads stage 2 (NOTES.md): worldHeight carves the roads into the ground.
// at, if given, gets the road whose edge is nearest (the most inside one where they overlap) within
// reach of its batter: the terrain draws its lanes and markings from it (roads stage 3).
struct RoadPoint
{
	int edge = -1;      // worldRoads().edges index, -1 if none in reach
	float across = 0.0f; // m from the centreline, + on the left of travel (a -> b)
	float along = 0.0f;  // m from the edge's a end
	float half = 0.0f;   // m: the flat road either side (lanes and shoulders)
	// Paint (fs_terrain): m along the road past the nearer junction mouth (where the roads it meets begin; negative
	// inside it, mirrored halfway between two); an end without one (the through road, a node joining two edges, a dead
	// end) counts from 6 m before its node, so the frame runs on through it (FLT_MAX only with no edge).
	float mouth = FLT_MAX;
	int stop = 0;        // within 50 m of that mouth, the line across the lanes coming to it: 1 stop (solid), 2 give way
	                     // (dashed); negative at the a end (those lanes are kerb side for b -> a travel, not a -> b)
	bool urban = false;  // built up: no yellow edge lines (SA's mark rural roads and freeways)
};
float worldRoad(float x, float z, float spacing, Surface* surface = nullptr, RoadPoint* at = nullptr);
// A road edge's half width (m: its lanes and shoulders, as carved), 0 for none.
float worldRoadHalfWidth(int edge);
// at's paint (mouth, stop, urban) from its edge and along (worldRoad's own; the bridge decks' frames, terrain.cpp).
void worldRoadMarks(RoadPoint& at);
// Bridges (roads stage 4): a bridge edge isn't carved into the ground (worldHeight, worldRoad and worldSurface
// are the ground under it) but spans it as a deck at its profile, clearing the roads below. Its geometry, built
// at load, for drawing (terrain.cpp) and colliding (sim.cpp): quads, 4 corners each, counter-clockwise seen
// from outside, in map coordinates; the first deckQuads are the road surface, the rest concrete (slab edges,
// parapets, piers and abutments).
struct BridgeMesh
{
	int edge;
	std::vector<float> xyz;   // x, y, z per corner
	std::vector<float> frame; // per corner: m across (+ left of travel) and m along the edge, as RoadPoint's
	int deckQuads;
	Surface surface; // the road's, for the tyres on the deck
	float min[3], max[3];
};
const std::vector<BridgeMesh>& worldBridges();
// True if (x, z) is within reach m of a bridge's deck edge (scenery keeps clear of what's overhead).
bool worldUnderBridge(float x, float z, float reach);
// What's on top at (x, z): a bridge's deck where one spans it (the highest), else the ground (worldHeight).
float worldTopHeight(float x, float z);
// Metres above sea level (the testground sits at 0) and 0..1 how much water drains past (x, z):
// 0 on ridges, ~0.5 at a small stream, 1 at a river; from the DEM flow accumulation.
float worldAltitude(float x, float z);
float worldWetness(float x, float z);
// 1 where grass grows at (x, z), 0 bare: map.json "grassLine" (m above sea level) thins it out over the 300 m above.
float worldGrassLine(float x, float z);
// Quadtree over the map: level 0 nodes are kLeafSize m, each level doubles; the root is the map.
int worldLevels();
// Height bounds (with margin) of node (level, ix, iz), for culling and LOD distance.
void worldNodeBounds(int level, int ix, int iz, float& lo, float& hi);

// Render LOD selection (CDLOD-style), pure so it can be tested headless.
struct WorldNode
{
	int level, ix, iz;
};
// A level's range is a few node sizes (2 by default, the graphics setting picks 1.5-6, the probe 1); a node draws
// morphed into its parent's shape over the last part of it. Crack-free needs morph start
// >= 0.5 + size / (2 x range) (see NOTES.md); worldMorphStart() keeps 0.05 above that.
float worldSetRangeFactor(float factor); // returns the one it replaces
float worldMorphStart(); // fraction of a node's range
float worldNodeRange(int level);
void worldNodeBox(const WorldNode& node, float min[3], float max[3]);
float worldBoxDistance(const float p[3], const float min[3], const float max[3]);
// Frustum planes (ax + by + cz + d >= 0 inside) from a column-major view-projection, and a box test.
void worldFrustumPlanes(const float* viewProj, float planes[6][4]);
bool worldBoxInFrustum(const float planes[6][4], const float min[3], const float max[3]);
// The nodes to draw from eye: a node splits when it is within its children's range and resident()
// says all four are there (it is called for each child, so the caller can touch and request them).
// viewProj (column-major) culls against the frustum; null means draw everything.
void worldSelect(const float eye[3], const float* viewProj,
	const std::function<bool(const WorldNode&, float distance)>& resident, std::vector<WorldNode>& out);

// Worker pool shared by physics tiles and render nodes; lower priority runs first. Threads start
// on first use. Jobs must not touch Jolt bodies or bgfx: hand results back to the main thread.
void worldPoolPush(int priority, std::function<void()> job);
// Blocks until every queued job has run; call before freeing anything a job may write to.
void worldPoolDrain();
