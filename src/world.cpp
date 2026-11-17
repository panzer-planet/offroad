#include "world.h"
#include "json.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cfloat>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif

namespace
{
	constexpr float kPi = 3.14159265f;

	float smoothstep(float e0, float e1, float x)
	{
		const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
		return t * t * (3.0f - 2.0f * t);
	}

	// ---- testground: the procedural 512 m test map vehicle_test and the course are built on ----

	float gaussian(float x, float z, float cx, float cz, float height, float sigma)
	{
		const float dx = x - cx, dz = z - cz;
		return height * std::exp(-(dx * dx + dz * dz) / (2.0f * sigma * sigma));
	}

	// Off-course patches of soft and loose ground, and how far each reaches (wavy edges added below).
	struct Patch
	{
		float x, z, radius;
		Surface surface;
		float depth; // m the ground dips (mud bog) or, if negative, rises into dunes
	};
	constexpr Patch kPatches[] = {
		{-60.0f, -60.0f, 20.0f, kMud, 0.8f},
		{170.0f, 110.0f, 40.0f, kSand, -1.0f},
		{60.0f, -110.0f, 20.0f, kGravel, 0.0f},
	};

	// 0..1: how far inside a patch (x, z) is, with a wobbly edge so they don't look like circles.
	float patchWeight(const Patch& patch, float x, float z)
	{
		const float dx = x - patch.x, dz = z - patch.z;
		const float angle = std::atan2(dz, dx);
		const float radius = patch.radius * (1.0f + 0.15f * std::sin(3.0f * angle) + 0.08f * std::sin(7.0f * angle + 1.0f));
		return 1.0f - smoothstep(0.7f * radius, radius, std::sqrt(dx * dx + dz * dz));
	}

	float generateHeight(float x, float z)
	{
		const float spawnFlat = smoothstep(15.0f, 35.0f, std::sqrt(x * x + z * z));
		const float rolling = 1.5f * std::sin(x * 0.045f) * std::cos(z * 0.06f)
			+ 0.8f * std::sin(x * 0.11f + 1.3f) * std::sin(z * 0.09f);

		// Alternating humps ~2.8 m apart, roughly wheelbase/track scale, to twist the axles.
		const float edge = std::min({x + 90.0f, -35.0f - x, z + 25.0f, 25.0f - z});
		const float moguls = 0.45f * std::sin(x * 1.12f) * std::sin(z * 1.12f) * smoothstep(0.0f, 5.0f, edge);

		// Big hill with ~31 degree flanks, and a steep one (~42 degrees) that should beat mu = 0.75.
		const float hills = gaussian(x, z, 55.0f, 45.0f, 22.0f, 22.0f) + gaussian(x, z, -40.0f, 70.0f, 12.0f, 8.0f);

		// A bog sits in a dip; dunes ripple up out of the sand.
		float patches = 0.0f;
		for (const Patch& patch : kPatches) {
			const float weight = patchWeight(patch, x, z);
			patches += patch.depth > 0.0f ? -patch.depth * weight
				: -patch.depth * weight * (0.6f + 0.4f * std::sin(x * 0.21f) * std::sin(z * 0.17f + 0.5f));
		}
		return spawnFlat * (rolling + moguls + hills + patches);
	}

	// Rock where it's too steep to hold soil (outside the mogul field), the patches, dirt elsewhere.
	Surface generateSurface(float x, float z, float slopeDeg)
	{
		for (const Patch& patch : kPatches)
			if (patchWeight(patch, x, z) > 0.5f)
				return patch.surface;
		const bool moguls = x > -90.0f && x < -35.0f && z > -25.0f && z < 25.0f;
		return slopeDeg > 28.0f && !moguls ? kRock : kDirt;
	}

	// ---- detail noise: the 1 m bumps the DEM can't see ----

	// Value noise on an integer lattice; salt separates the octaves.
	float lattice(int x, int z, uint32_t salt)
	{
		uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(z) * 19349663u ^ salt * 83492791u;
		h ^= h >> 13;
		h *= 0x5bd1e995u;
		h ^= h >> 15;
		return float(h & 0xffffff) / float(0x800000) - 1.0f; // -1..1
	}

	float valueNoise(float x, float z, uint32_t salt)
	{
		const float fx = std::floor(x), fz = std::floor(z);
		const int ix = int(fx), iz = int(fz);
		const float tx = smoothstep(0.0f, 1.0f, x - fx), tz = smoothstep(0.0f, 1.0f, z - fz);
		const float a = lattice(ix, iz, salt), b = lattice(ix + 1, iz, salt);
		const float c = lattice(ix, iz + 1, salt), d = lattice(ix + 1, iz + 1, salt);
		return (a * (1.0f - tx) + b * tx) * (1.0f - tz) + (c * (1.0f - tx) + d * tx) * tz;
	}

	// Wavelength and amplitude per octave: ~0.3 m lumps at 30 m down to 4 cm pebbles at 2 m.
	constexpr float kOctaves[][2] = {{32.0f, 0.35f}, {16.0f, 0.2f}, {8.0f, 0.12f}, {4.0f, 0.07f}, {2.0f, 0.04f}};
	constexpr float kNoiseMargin = 1.0f; // m: more than the octaves can add up to

	// ---- micro relief: the ditches and hummocks that make the veld a 30 km/h place ----
	// Shaped, not more smooth noise: smooth octaves only make swells you float over. Everything is at
	// least ~1.5 m across, since the physics samples every 1 m (and level 0 of the terrain the same).
	// Up to kMicroMax m either way (the hummocks take the highest and the holes the deepest, not the sum, so overlaps
	// stay bounded: a hole in a gully is the lowest, 0.3 + 0.6 on the steep + the chop).
	constexpr float kMicroMax = 0.95f;

	// slope: the DEM's (rise over run), for the holes and ruts, half as deep again on scree.
	float microRelief(float x, float z, float slope)
	{
		// Gullies: the zero line of a 48 m noise, so they meander and never end in a wall. |n| over its
		// gradient is the distance to that line in m; 3-6 m wide, 0.12-0.3 m deep, in stretches that a
		// third noise switches on, so it's a few gullies a hectare, not a maze. Most samples stop at |n|:
		// the noise changes at most 3 / 48 a m each way (0.09 a m), so past 0.5 the line is over 5.5 m away.
		float gully = 0.0f, clear = 1.0f; // clear: no hummocks in a gully or on its lip (a wall to hit)
		const float n = valueNoise(x / 48.0f, z / 48.0f, 36);
		if (std::abs(n) < 0.5f) {
			const float gx = valueNoise((x + 0.5f) / 48.0f, z / 48.0f, 36) - valueNoise((x - 0.5f) / 48.0f, z / 48.0f, 36);
			const float gz = valueNoise(x / 48.0f, (z + 0.5f) / 48.0f, 36) - valueNoise(x / 48.0f, (z - 0.5f) / 48.0f, 36);
			const float half = 1.5f + 1.5f * (0.5f + 0.5f * valueNoise(x / 20.0f, z / 20.0f, 37));
			const float t = std::abs(n) / std::max(std::sqrt(gx * gx + gz * gz), 1e-4f) / half;
			if (t < 1.8f) {
				const float stretch = smoothstep(0.25f, 0.5f, valueNoise(x / 40.0f, z / 40.0f, 38));
				gully = -(0.12f + 0.18f * stretch) * stretch * (1.0f - smoothstep(0.0f, 1.0f, t));
				clear = 1.0f - stretch * (1.0f - smoothstep(1.0f, 1.8f, t));
			}
		}
		// Hummocks, Worley style: each 7 m cell may hold one (a termite mound, a bush's clump of earth),
		// 2-4 m across and 0.1-0.4 m high, sparser where a broad noise says so.
		constexpr float kCell = 7.0f;
		const int cx = int(std::floor(x / kCell)), cz = int(std::floor(z / kCell));
		const float share = 0.2f + 0.25f * valueNoise(x / 60.0f, z / 60.0f, 31); // -0.05..0.45 of cells
		float hump = 0.0f;
		for (int j = -1; j <= 1 && clear > 0.0f; ++j)
			for (int i = -1; i <= 1; ++i) {
				const int ix = cx + i, iz = cz + j;
				if (0.5f + 0.5f * lattice(ix, iz, 32) > share)
					continue;
				const float px = (float(ix) + 0.5f + 0.4f * lattice(ix, iz, 33)) * kCell, pz = (float(iz) + 0.5f + 0.4f * lattice(ix, iz, 34)) * kCell;
				const float size = 0.5f + 0.5f * lattice(ix, iz, 35); // 0..1, the big ones tall too
				const float r = 1.0f + size, d2 = (x - px) * (x - px) + (z - pz) * (z - pz);
				if (d2 < r * r) {
					const float t = 1.0f - d2 / (r * r);
					hump = std::max(hump, (0.1f + 0.3f * size) * t * t);
				}
			}
		// Holes and ruts, Worley style in 10 m cells, a quarter of them: a hole (a washout, an aardvark's) 1.8-3.6 m across
		// and 0.15-0.4 m deep, or a rut (an old track's, a cattle path's) 3-8 m long, ~1.6 m across, 0.1-0.25 m deep,
		// any way round; up to half as deep again on the steep (scree). And about one a hectare a deep rut, a washed-out old
		// track 6-12 m long, ~2 m across, 0.35-0.55 m deep, on the open ground only (fading out from ~8 to ~14 degrees, short of the scree's
		// deeper holes). The deepest wins where two meet.
		const float open = smoothstep(0.25f, 0.15f, slope);
		const float steep = 1.0f + 0.5f * smoothstep(0.35f, 0.6f, slope);
		constexpr float kHoleCell = 10.0f;
		const int hx = int(std::floor(x / kHoleCell)), hz = int(std::floor(z / kHoleCell));
		float hole = 0.0f;
		for (int j = -1; j <= 1; ++j)
			for (int i = -1; i <= 1; ++i) {
				const int ix = hx + i, iz = hz + j;
				const float pick = 0.5f + 0.5f * lattice(ix, iz, 40); // under 0.12 a hole, under 0.24 a rut, under 0.25 a deep one
				if (pick >= 0.25f || (pick >= 0.24f && open <= 0.0f))
					continue;
				const float px = (float(ix) + 0.5f + 0.3f * lattice(ix, iz, 41)) * kHoleCell, pz = (float(iz) + 0.5f + 0.3f * lattice(ix, iz, 42)) * kHoleCell;
				const float size = 0.5f + 0.5f * lattice(ix, iz, 43);
				float d, r, depth;
				if (pick < 0.12f) {
					d = std::hypot(x - px, z - pz), r = 0.9f + 0.9f * size, depth = 0.15f + 0.25f * size;
				} else { // the distance to a segment through the centre (6 m of it at most, so the 3 x 3 cells still reach it)
					const bool deep = pick >= 0.24f;
					const float a = 3.14159265f * lattice(ix, iz, 44), half = deep ? 3.0f + 3.0f * size : 1.5f + 2.5f * size;
					const float ux = std::cos(a), uz = std::sin(a);
					const float along = std::clamp((x - px) * ux + (z - pz) * uz, -half, half);
					d = std::hypot(x - px - along * ux, z - pz - along * uz);
					r = deep ? 1.0f : 0.8f;
					depth = deep ? (0.35f + 0.2f * size) * open : 0.1f + 0.15f * size;
				}
				if (d < r) {
					const float t = 1.0f - d * d / (r * r);
					hole = std::min(hole, -steep * depth * t * t);
				}
			}
		// And a few cm of chop at 3 m, the shortest the 1 m samples carry without aliasing.
		return clear * hump + gully + hole + 0.05f * valueNoise(x / 3.0f, z / 3.0f, 39);
	}
}

// ---- proving: flat compacted gravel plus the terrain features of assets/maps/proving/obstacles.json
// (troughs and V ditches; the concrete and timber obstacles are meshes, see proving.cpp) ----

namespace
{
	struct Feature
	{
		bool ditch;               // else a trough
		bool hill;                // a mound raised on the ground: length is its radius, depth its height
		float x, z, fx, fz;       // centre, unit heading
		float length, width, depth, edge, tanSlope;
		Surface surface;
	};
	std::vector<Feature> s_features;
	float s_gravel[4]; // x0, z0, x1, z1: compacted gravel inside, grass and rolling veld outside

	// Depth (m, >= 0) a feature cuts at (x, z), and whether (x, z) is on its own surface.
	float featureDepth(const Feature& f, float x, float z, bool& inside)
	{
		const float dx = x - f.x, dz = z - f.z;
		if (f.hill) { // a cosine bell: steepest halfway out, pi/2 x height / radius; its ground the veld's
			inside = false;
			const float r = std::sqrt(dx * dx + dz * dz) / f.length;
			return r < 1.0f ? -0.5f * f.depth * (1.0f + std::cos(kPi * r)) : 0.0f;
		}
		const float v = std::abs(dx * f.fx + dz * f.fz), u = std::abs(dx * f.fz - dz * f.fx);
		if (v > 0.5f * f.length || u > 0.5f * f.width) {
			inside = false;
			return 0.0f;
		}
		if (f.ditch) { // V across, its ends eased out so you can drive round them
			inside = true;
			return std::max(0.0f, f.depth - u * f.tanSlope) * smoothstep(0.0f, 3.0f, 0.5f * f.length - v);
		}
		const float w = smoothstep(0.0f, f.edge, 0.5f * f.length - v) * smoothstep(0.0f, f.edge, 0.5f * f.width - u);
		inside = w > 0.3f;
		return f.depth * w;
	}

	// Metres outside the gravel rectangle.
	float outsideGravel(float x, float z)
	{
		const float dx = std::max({s_gravel[0] - x, x - s_gravel[2], 0.0f}), dz = std::max({s_gravel[1] - z, z - s_gravel[3], 0.0f});
		return std::sqrt(dx * dx + dz * dz);
	}

	float provingHeight(float x, float z)
	{
		float h = smoothstep(5.0f, 60.0f, outsideGravel(x, z))
			* (1.5f * std::sin(x * 0.045f) * std::cos(z * 0.06f) + 0.8f * std::sin(x * 0.11f + 1.3f) * std::sin(z * 0.09f) + 1.0f);
		for (const Feature& f : s_features) {
			bool inside;
			h -= featureDepth(f, x, z, inside);
		}
		return h;
	}

	Surface provingSurface(float x, float z)
	{
		for (const Feature& f : s_features) {
			bool inside;
			featureDepth(f, x, z, inside);
			if (inside)
				return f.surface;
		}
		return outsideGravel(x, z) > 0.0f ? kDirt : kGravel;
	}
}

static MapInfo s_map;
static std::vector<Place> s_places;
static Roads s_roads;
static std::string s_name;
static bool s_proving;
static int s_levels;
// DEM grid of a real map: heights above the crop's minimum, rise/run and curvature per sample.
static int s_demN;
static float s_demSpacing, s_demOffset;
static std::vector<float> s_dem, s_demSlope, s_demCurve, s_demFlow;
// Height bounds per quadtree node, level 0 first.
static std::vector<std::vector<float>> s_boundsLo, s_boundsHi;

static float dem(const std::vector<float>& grid, int ix, int iz)
{
	return grid[size_t(std::clamp(iz, 0, s_demN - 1)) * s_demN + std::clamp(ix, 0, s_demN - 1)];
}

static float cubic(float p0, float p1, float p2, float p3, float t)
{
	// Catmull-Rom: passes through p1 and p2, C1 across cells, so no steps at the 32 m DEM lines.
	return p1 + 0.5f * t * (p2 - p0 + t * (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3 + t * (3.0f * (p1 - p2) + p3 - p0)));
}

static float bicubic(const std::vector<float>& grid, float x, float z)
{
	const float fx = (x + 0.5f * s_map.size) / s_demSpacing, fz = (z + 0.5f * s_map.size) / s_demSpacing;
	const int ix = int(std::floor(fx)), iz = int(std::floor(fz));
	const float tx = fx - float(ix), tz = fz - float(iz);
	float rows[4];
	for (int j = 0; j < 4; ++j)
		rows[j] = cubic(dem(grid, ix - 1, iz - 1 + j), dem(grid, ix, iz - 1 + j), dem(grid, ix + 1, iz - 1 + j),
			dem(grid, ix + 2, iz - 1 + j), tx);
	return cubic(rows[0], rows[1], rows[2], rows[3], tz);
}

static float bilinear(const std::vector<float>& grid, float x, float z)
{
	const float fx = (x + 0.5f * s_map.size) / s_demSpacing, fz = (z + 0.5f * s_map.size) / s_demSpacing;
	const int ix = int(std::floor(fx)), iz = int(std::floor(fz));
	const float tx = fx - float(ix), tz = fz - float(iz);
	return (dem(grid, ix, iz) * (1.0f - tx) + dem(grid, ix + 1, iz) * tx) * (1.0f - tz)
		+ (dem(grid, ix, iz + 1) * (1.0f - tx) + dem(grid, ix + 1, iz + 1) * tx) * tz;
}

// ---- erosion runnels: water's channels straight down the slope, where the DEM is steep enough to cut them ----
// 2-2.8 m wide, ~7 m apart, meandering, in stretches that come and go: 0.1 m deep from ~2 degrees (off the dead flat,
// where there's no downhill to follow), kRunnelMax by ~27. Laid in 48 m cells, each across its own downhill direction (the DEM's at its centre, a frame that stays
// local: one for the whole map would twist away from the slope a few km out), blended between the four round a point.
constexpr float kRunnelMax = 0.5f;

static float runnels(float x, float z, float slope)
{
	const float depth = smoothstep(0.02f, 0.05f, slope) * (0.1f + (kRunnelMax - 0.1f) * smoothstep(0.1f, 0.5f, slope));
	if (depth <= 0.0f)
		return 0.0f;
	constexpr float kCell = 48.0f, kSpacing = 7.0f;
	const float fx = x / kCell - 0.5f, fz = z / kCell - 0.5f;
	const int cx = int(std::floor(fx)), cz = int(std::floor(fz));
	const float tx = smoothstep(0.0f, 1.0f, fx - float(cx)), tz = smoothstep(0.0f, 1.0f, fz - float(cz));
	float sum = 0.0f;
	for (int j = 0; j < 2; ++j)
		for (int i = 0; i < 2; ++i) {
			const int ix = cx + i, iz = cz + j;
			const float ox = (float(ix) + 0.5f) * kCell, oz = (float(iz) + 0.5f) * kCell; // the cell's centre
			const float gx = bilinear(s_dem, ox + 16.0f, oz) - bilinear(s_dem, ox - 16.0f, oz);
			const float gz = bilinear(s_dem, ox, oz + 16.0f) - bilinear(s_dem, ox, oz - 16.0f);
			const float g = std::hypot(gx, gz);
			if (g < 1e-3f)
				continue;
			const float dx = gx / g, dz = gz / g; // uphill
			const float along = (x - ox) * dx + (z - oz) * dz, across = (x - ox) * dz - (z - oz) * dx + 2.0f * valueNoise(along / 16.0f, 0.0f, uint32_t(ix * 7 + iz * 131) + 50u);
			const float k = std::floor(across / kSpacing);
			const int line = int(k) + ix * 1000 + iz * 100000;
			const float off = std::abs(across - (k + 0.5f) * kSpacing), half = 1.0f + 0.2f * (1.0f + valueNoise(float(line), 0.0f, 51));
			const float on = smoothstep(0.0f, 0.35f, valueNoise(along / 25.0f, float(line), 52)); // stretches: about half of it
			const float t = std::max(0.0f, 1.0f - off * off / (half * half));
			sum += (i ? tx : 1.0f - tx) * (j ? tz : 1.0f - tz) * on * t * t;
		}
	return -depth * sum;
}

// ---- roads in the ground (NOTES.md roads stage 2): each edge of roads.json gets a centreline profile
// at load, and worldHeight flattens a ribbon to it, blended back to the natural ground over a batter ----

namespace
{
	constexpr float kProfileStep = 4.0f; // m between an edge's profile samples
	constexpr float kBatterMax = 25.0f;  // m: the widest blend from a road's edge back to the natural ground
	constexpr float kRoadCell = kLeafSize; // m: the segment index's cells (32 m: no faster, 4x the memory)
	struct RoadShape                     // per edge
	{
		float half;           // m either side of the centreline that is flat road (lanes and shoulders)
		float noise;          // share of the detail noise left on it: none sealed, a little on gravel, more on tracks
		float batter;         // m of batter per m of cut or fill: 2.25 (~1:1.5 slopes), a pass's walled ledges 1
		Surface surface;
		float step;           // m between samples of h
		std::vector<float> h; // the centreline's height, a to b
		int join[2] = {-1, -1}; // s_joins at its a and b ends where it's an approach to a through road, else -1
	};
	struct RoadSeg // one polyline segment of an edge
	{
		float ax, az, dx, dz, invLen2, s0, len; // start, direction x length, where it starts along the edge
		float lo, hi;                           // its profile's range, for the node bounds
		float half;                             // its road's (RoadShape::half), so most segments are ruled out here
		int edge;
		bool bridge;                            // neither carved nor drawn on the ground: it caps it (roadSample)
		int fillet = -1;                        // or not a segment but s_fillets' (ax, az its centre, half its reach)
	};
	// An approach's end at a junction with a through road (the two edges there that carry straight on): within reach
	// of the node the approach is the through road's surface, then fades into its own profile over 12 m, so where they
	// overlap both agree (blended, a ramp's slope across the through road's lanes bumped them, ~4 m/s^2 at 80 km/h).
	struct RoadJoin
	{
		float x, z, ux, uz; // the node, and the through road's direction there (edge m[0] leaves along it, m[1] against)
		int m[2];
		bool fromB[2];      // m[i]'s b end is at the node
		float reach;        // m along the approach
		float lo, hi;       // the through road's profile within its reach (for the approach's segments' bounds)
	};
	// A kerb's radius where two roads at a junction meet (a fillet): the circle (centre c, radius r) tangent to both
	// roads' edges in the corner between them. The kite node - tangent point - centre - tangent point bounds it: in it
	// the road edge is the arc (m past it: r - the distance to c).
	struct RoadFillet
	{
		float x, z;               // the node
		float ux[2], uz[2];       // each road's direction leaving it
		float nx[2], nz[2];       // and the normal towards the other road
		float half[2], tangent[2]; // the half widths; m along each road to its tangent point
		float cx, cz, r;
		int edge[2];
		bool fromB[2];
	};
	constexpr float kDeckDepth = 1.2f; // m from a bridge's road surface down to its slab's underside
	struct RoadSample
	{
		float w = 0.0f;     // the strongest carving influence, 1 on a road
		float h = 0.0f;     // the roads' height here, blended by nearness (a junction, a hairpin's two legs)
		float noise = 0.0f; // and their noise share, the same way
		float cover = 0.0f; // worldRoad's
		float edge = FLT_MAX; // m past the nearest road's edge, when carving (FLT_MAX past kBatterMax)
		Surface surface = kDirt;
		RoadPoint at;       // and the nearest road's frame
		float cap = FLT_MAX; // under a bridge's deck, when carving: the ground stays below its slab
	};
}
static std::vector<RoadShape> s_shapes;
static std::vector<bool> s_junction; // per graph node: 3+ edges meet there
static std::vector<RoadSeg> s_segs;
static std::vector<RoadJoin> s_joins;
static std::vector<RoadFillet> s_fillets;
static int s_roadCells;                               // per side, kRoadCell each
static std::vector<uint32_t> s_cellFirst, s_cellSegs; // the segments (and fillets) within reach of each cell

// The road segments within reach of (x, z).
static const uint32_t* roadCell(float x, float z, uint32_t& n)
{
	const int cx = int(std::floor((x + 0.5f * s_map.size) / kRoadCell)), cz = int(std::floor((z + 0.5f * s_map.size) / kRoadCell));
	n = 0;
	if (s_cellFirst.empty() || cx < 0 || cz < 0 || cx >= s_roadCells || cz >= s_roadCells)
		return nullptr;
	const size_t c = size_t(cz) * size_t(s_roadCells) + size_t(cx);
	n = s_cellFirst[c + 1] - s_cellFirst[c];
	return s_cellSegs.data() + s_cellFirst[c];
}

// The profile's height s m along an edge.
static float profileAt(const RoadShape& e, float s)
{
	const float at = std::clamp(s / e.step, 0.0f, float(e.h.size() - 1));
	const int i = std::min(int(at), int(e.h.size()) - 2);
	return e.h[size_t(i)] + (e.h[size_t(i) + 1] - e.h[size_t(i)]) * (at - float(i));
}

// The road's surface at (x, z), s m along edge k (its projection there): its profile, carried on past its ends at
// their slope for up to 8 m (held level, an edge's end blended a flat landing into the road on past a node, a step
// in the slope a lane's width off the line), and an approach to a junction the through road's surface near it.
static float roadHeight(int k, float s, float x, float z, bool joins = true)
{
	const RoadShape& e = s_shapes[size_t(k)];
	const float length = e.step * float(e.h.size() - 1), at = std::clamp(s, -8.0f, length + 8.0f) / e.step;
	const int i = std::clamp(int(std::floor(at)), 0, int(e.h.size()) - 2);
	float p = e.h[size_t(i)] + (e.h[size_t(i) + 1] - e.h[size_t(i)]) * (at - float(i));
	for (const int end : {0, 1})
		if (joins && e.join[end] >= 0) {
			const RoadJoin& j = s_joins[size_t(e.join[end])];
			const float from = end ? length - s : s;
			if (from >= j.reach + 12.0f)
				continue;
			const float t = (x - j.x) * j.ux + (z - j.z) * j.uz;
			const int m = t < 0.0f;
			const RoadShape& through = s_shapes[size_t(j.m[m])];
			const float tl = through.step * float(through.h.size() - 1), d = std::abs(t);
			p += (1.0f - smoothstep(j.reach, j.reach + 12.0f, from)) * (profileAt(through, j.fromB[m] ? tl - d : d) - p);
		}
	return p;
}

// Washaways on an unpaved road (m, 0 or below): where water has crossed it, a gully at an angle, 1.8-3.2 m wide and
// 8-20 cm deep (twice that on the steep), in up to one 50 m stretch in seven on the flat and three in four on the steep;
// and where it has run down it (over 5 %), a scour channel ~2 m wide and 12-30 cm deep meandering 15-40 m along it. The
// deepest wins. Each at least 1.5 m across, as the physics samples every 1 m. Keyed on the edge and the distance along
// it, so the same wherever it's sampled from; each inside its own stretch. s: m along edge k, across: m off its centreline.
static float washaways(int k, float s, float across)
{
	const RoadShape& e = s_shapes[size_t(k)];
	const float length = e.step * float(e.h.size() - 1);
	const auto grade = [&](float at) {
		const int i = std::clamp(int(std::floor(std::clamp(at, 0.0f, length) / e.step)), 0, int(e.h.size()) - 2);
		return std::abs(e.h[size_t(i) + 1] - e.h[size_t(i)]) / e.step;
	};
	float wash = 0.0f;
	constexpr float kGullyCell = 50.0f;
	const int g = int(std::floor(s / kGullyCell));
	const float steep = smoothstep(0.03f, 0.12f, grade((float(g) + 0.5f) * kGullyCell));
	if (0.5f + 0.5f * lattice(k, g, 50) < 0.15f + 0.6f * steep) {
		const float at = (float(g) + 0.5f + 0.3f * lattice(k, g, 51)) * kGullyCell;
		const float skew = 0.18f + 0.33f * (1.0f + lattice(k, g, 52)), turn = lattice(k, g, 53) < 0.0f ? -skew : skew; // 10-40 deg
		const float d = std::abs(s - at - across * turn) / std::sqrt(1.0f + turn * turn); // m from its line
		const float half = 0.9f + 0.35f * (1.0f + lattice(k, g, 54));
		if (d < half)
			wash = -(0.08f + 0.06f * (1.0f + lattice(k, g, 55))) * (1.0f + steep) * 0.5f * (1.0f + std::cos(kPi * d / half));
	}
	constexpr float kScourCell = 80.0f;
	const int c = int(std::floor(s / kScourCell));
	if (0.5f + 0.5f * lattice(k, c, 60) < 0.7f * smoothstep(0.05f, 0.14f, grade((float(c) + 0.5f) * kScourCell))) {
		const float from = (float(c) + 0.25f * (1.0f + lattice(k, c, 61))) * kScourCell, len = 15.0f + 12.5f * (1.0f + lattice(k, c, 62));
		const float ends = smoothstep(0.0f, 6.0f, s - from) * smoothstep(0.0f, 6.0f, from + len - s);
		if (ends > 0.0f) {
			const float centre = 0.6f * e.half * lattice(k, c, 63) + 0.35f * std::sin(s / 9.0f + 3.0f * lattice(k, c, 64));
			const float half = 0.8f + 0.15f * (1.0f + lattice(k, c, 65)), d = std::abs(across - centre);
			if (d < half)
				wash = std::min(wash, -(0.12f + 0.09f * (1.0f + lattice(k, c, 66))) * ends * 0.5f * (1.0f + std::cos(kPi * d / half)));
		}
	}
	return wash;
}

// The roads at (x, z) for a caller sampling every `spacing` m; ground (the DEM height there) only when
// carving, which sizes each batter from the cut or fill.
static RoadSample roadSample(float x, float z, float spacing, const float* ground)
{
	RoadSample r;
	float nearest = FLT_MAX; // the frame's road: m past its edge, or on its surface a rank by its width (below)
	uint32_t n;
	const uint32_t* ids = roadCell(x, z, n);
	// The carving roads' influence, weight (before the sharpening below), height and noise share.
	struct Carve
	{
		float w, weight, h, noise;
	};
	std::array<Carve, 48> carves;
	size_t carving = 0;
	float total = 0.0f;
	// The road surfaces it's on or within 1.5 m of (paint only): the foot of the perpendicular on each centreline, the way
	// it runs, its half.
	struct OnSurface
	{
		int edge;
		float fx, fz, ux, uz, half, d; // d: m from its centreline
		RoadPoint at;
	};
	std::array<OnSurface, 8> on;
	size_t onCount = 0;
	auto carve = [&](float w, float weight, float h, float noise) {
		r.w = std::max(r.w, w);
		if (carving < carves.size()) {
			carves[carving++] = {w, weight, h, noise};
			return;
		}
		r.h += weight * h; // ponytail: past 48 in reach (none seen on the cape), unsharpened
		r.noise += weight * noise;
		total += weight;
	};
	for (uint32_t k = 0; k < n; ++k) {
		const RoadSeg& s = s_segs[ids[k]];
		if (s.fillet >= 0) {
			// A junction's corner: road inside the arc's kite (m past its edge: u), else nothing (the two roads' own).
			const RoadFillet& f = s_fillets[size_t(s.fillet)];
			const float rx = x - f.x, rz = z - f.z;
			float a[2], on[2];
			for (int i = 0; i < 2; ++i) {
				on[i] = rx * f.ux[i] + rz * f.uz[i];
				a[i] = rx * f.nx[i] + rz * f.nz[i] - f.half[i];
			}
			if (a[0] < 0.0f || a[1] < 0.0f || on[0] > f.tangent[0] || on[1] > f.tangent[1])
				continue;
			const float u = f.r - std::hypot(x - f.cx, z - f.cz);
			const RoadShape* e[2] = {&s_shapes[size_t(f.edge[0])], &s_shapes[size_t(f.edge[1])]};
			float along[2];
			for (int i = 0; i < 2; ++i)
				along[i] = f.fromB[i] ? e[i]->step * float(e[i]->h.size() - 1) - on[i] : on[i];
			if (!ground) {
				const int i = a[0] <= a[1] ? 0 : 1; // the nearer road's frame and surface
				const float cover = std::clamp((0.5f * spacing - u) / spacing, 0.0f, 1.0f);
				if (cover > r.cover) {
					r.cover = cover;
					r.surface = e[0]->surface == kTarmac || e[1]->surface == kTarmac ? kTarmac : e[i]->surface;
				}
				if (u < nearest) { // its frame, the edge bent round the arc
					nearest = u;
					const float dx = f.fromB[i] ? -f.ux[i] : f.ux[i], dz = f.fromB[i] ? -f.uz[i] : f.uz[i];
					const float across = f.half[i] + u;
					r.at = {f.edge[i], f.nx[i] * dz - f.nz[i] * dx < 0.0f ? -across : across, along[i], e[i]->half};
				}
				continue;
			}
			r.edge = std::min(r.edge, u);
			const float h0 = roadHeight(f.edge[0], along[0], x, z), h1 = roadHeight(f.edge[1], along[1], x, z);
			// Road 0's share by the angle round the centre: all of it on the radius to its tangent point, none on road 1's,
			// so there the fillet is that road's surface and batter.
			const float vx = x - f.cx, vz = z - f.cz;
			const float share = std::clamp(std::atan2(std::abs(vx * f.nz[1] - vz * f.nx[1]), -(vx * f.nx[1] + vz * f.nz[1]))
				/ std::max(kPi - std::acos(std::clamp(f.ux[0] * f.ux[1] + f.uz[0] * f.uz[1], -1.0f, 1.0f)), 1e-3f), 0.0f, 1.0f);
			const float p = h1 + share * (h0 - h1), slopes = e[1]->batter + share * (e[0]->batter - e[1]->batter);
			const float batter = std::min(std::max(slopes * std::abs(p - *ground) + 1.0f, 1.5f * spacing), kBatterMax);
			const float w = 1.0f - smoothstep(0.0f, batter, u);
			if (w <= 0.0f)
				continue;
			// Faded out towards the kite's sides (the roads' edges, the radii to the tangent points), where the roads'
			// own carving takes over, so nothing steps there.
			const float taper = smoothstep(0.0f, 1.0f, a[0]) * smoothstep(0.0f, 1.0f, a[1]) * smoothstep(0.0f, 1.0f, std::min(a[0], a[1]) - u);
			const float d = std::min(a[0] + f.half[0], a[1] + f.half[1]);
			const float weight = w * w * taper / (0.01f + d * d * d * d);
			carve(w, weight, p, e[1]->noise + share * (e[0]->noise - e[1]->noise));
			continue;
		}
		const float px = x - s.ax, pz = z - s.az;
		const float along = (px * s.dx + pz * s.dz) * s.invLen2, t = std::clamp(along, 0.0f, 1.0f);
		if (s.bridge) {
			// Under the deck the ground stays below the slab: whatever the DEM has there (a surface model shows the
			// bridge itself) and the approaches' fill, whose nose (a spill-through abutment) meets the deck's surface
			// at its end and drops to its underside within 4 m. Past the parapets' outer faces the cap rises 1:2 and
			// past the bridge's ends 3:10 (steeper than any approach), so the ground has no step or cliff there.
			const RoadShape& e = s_shapes[size_t(s.edge)];
			const float length = e.step * float(e.h.size() - 1);
			if (ground) {
				const bool before = along < 0.0f && s.s0 < 1e-3f, after = along > 1.0f && s.s0 + s.len > length - 1e-3f;
				const float ex = px - t * s.dx, ez = pz - t * s.dz;
				const float side = before || after ? std::abs(px * s.dz - pz * s.dx) * std::sqrt(s.invLen2) : std::sqrt(ex * ex + ez * ez);
				const float past = side - s.half - 0.4f, beyond = before ? -along * s.len : after ? (along - 1.0f) * s.len : 0.0f;
				if (past < 20.0f && beyond < 20.0f) { // within the cell index's reach
					const float at = s.s0 + t * s.len;
					r.cap = std::min(r.cap, profileAt(e, at) - kDeckDepth * smoothstep(0.0f, 4.0f, std::min(at, length - at)) + 0.5f * std::max(past, 0.0f)
						+ 0.3f * beyond);
				}
			}
			continue;
		}
		const float ex = px - t * s.dx, ez = pz - t * s.dz, d2 = ex * ex + ez * ez;
		if (d2 >= (s.half + kBatterMax) * (s.half + kBatterMax))
			continue;
		if (ground)
			r.edge = std::min(r.edge, std::sqrt(d2) - s.half);
		// Past the widest batter its profile's range allows here (smooth curves' dense arcs put many in reach).
		const float most = ground ? s.half + std::min(std::max(2.25f * std::max(s.hi - *ground, *ground - s.lo) + 1.0f, 1.5f * spacing), kBatterMax) : FLT_MAX;
		if (d2 >= most * most)
			continue;
		const RoadShape& e = s_shapes[size_t(s.edge)];
		const float d = std::sqrt(d2);
		if (!ground) {
			const float cover = std::clamp((e.half + 0.5f * spacing - d) / spacing, 0.0f, 1.0f) * std::min(1.0f, 2.0f * e.half / spacing);
			if (cover > r.cover) {
				r.cover = cover;
				r.surface = e.surface;
			}
			// The road whose markings show here: on several roads' surfaces the widest (a ramp or a side road merging into a
			// freeway, overlapping its lanes, would paint its own edge lines across them: the through road's carry on and
			// the ramp's start where it's on its own), and between equally wide ones (two pieces of one road, where an edge's
			// round end overlaps the next's) the one it's most inside, or that end's edge line draws an arc across the
			// lanes; off them all, the nearest edge.
			const float left = px * s.dz - pz * s.dx; // (dz, -dx) is the left of travel, y up
			const RoadPoint at{s.edge, left < 0.0f ? -d : d, s.s0 + t * s.len, e.half};
			if (d < e.half + 1.5f && onCount < on.size()) {
				const float l = std::max(s.len, 1e-3f);
				size_t k = 0; // the edge's nearest segment only
				while (k < onCount && on[k].edge != s.edge)
					++k;
				if (k == onCount || d < on[k].d)
					on[k == onCount ? onCount++ : k] = {s.edge, s.ax + t * s.dx, s.az + t * s.dz, s.dx / l, s.dz / l, e.half, d, at};
			}
			const float rank = d < e.half ? -1000.0f - 20.0f * e.half + (d - e.half) : d - e.half;
			if (rank < nearest) {
				nearest = rank;
				r.at = at;
			}
			continue;
		}
		// The profile where the point is along the segment's line, carried on past its ends (up to the half width + 2 m):
		// clamped to them, a point beside a vertex took that vertex's height from the segment it ends with as much weight as
		// its own, a flat spot at each (on a 7 % grade a 2 cm step 20 cm before it). Clamped again 4 m off the road, where
		// a batter's tail would only carry its slope into other roads' blends.
		const float past = std::clamp(along * s.len - t * s.len, -s.half - 2.0f, s.half + 2.0f) * (1.0f - smoothstep(s.half, s.half + 4.0f, d));
		const float p = roadHeight(s.edge, s.s0 + t * s.len + past, x, z);
		// Cut and fill at ~1:1.5 (smoothstep's steepest is 1.5 x its mean), never sharper than the caller samples.
		const float batter = std::min(std::max(e.batter * std::abs(p - *ground) + 1.0f, 1.5f * spacing), kBatterMax);
		const float w = 1.0f - smoothstep(e.half, e.half + batter, d);
		if (w <= 0.0f)
			continue;
		// Nearness falls off fast (1 / d^4), so a road's surface is its own profile unless another one is about as close;
		// and with the influence squared, so one whose batter only just reaches here fades in (with it alone, a road
		// 6 m off at 1 % took a third from an embankment 13 m off: the ground fell 1.4 m in 10 cm).
		const float weight = w * w / (0.01f + d2 * d2);
		// Unpaved roads washed out, at the physics' 1 m only (like the veld's micro relief).
		const float wash = spacing <= 1.0f && e.surface != kTarmac && s_map.roughness > 0.0f
			? s_map.roughness * washaways(s.edge, s.s0 + t * s.len + past, px * s.dz - pz * s.dx < 0.0f ? -d : d) : 0.0f;
		carve(w, weight, p + wash, e.noise);
	}
	// On a road's surface (the strongest influence ~1) another's batter hardly counts: its weight x (w / strongest)^16,
	// eased in from a strongest of 0.9 to 1 (the N1's carriageway 5 m above the other a few metres off tilted its lanes
	// by 2.1 m). So a road's own flat stays flat, and between two roads the slope steepens like a retaining wall.
	const float sharp = smoothstep(0.9f, 1.0f, r.w);
	for (size_t i = 0; i < carving; ++i) {
		const Carve& c = carves[i];
		float q = c.w / r.w;
		for (int k = 0; k < 4; ++k)
			q *= q;
		const float weight = c.weight * (1.0f + sharp * (q - 1.0f));
		r.h += weight * c.h;
		r.noise += weight * c.noise;
		total += weight;
	}
	if (total > 0.0f) {
		r.h /= total;
		r.noise /= total;
	} else {
		r.w = 0.0f; // a fillet's batter faded out with no road's in reach: nothing to blend to
	}
	// Where a road splits into a dual carriageway (or they join again) the carriageways' surfaces overlap or meet edge to
	// edge: the pick above (the widest) flipped to the other one just past its edge, right where its median line is, so
	// that came out in fragments. Within 1.5 m of another road's surface running alongside (within 30 deg), the other way
	// (a carriageway, however many lanes) or much as wide (not a ramp onto a wider road, whose lines carry on), and not
	// the same road carrying on (centrelines over 1 m apart): the nearer centreline's frame, so the flip is halfway
	// between them, where neither has a line; each one's median line shows where it's clear of the other's surface.
	for (size_t a = 0; a < onCount && r.at.edge >= 0; ++a)
		if (on[a].edge == r.at.edge)
			for (size_t b = 0; b < onCount; ++b)
				if (const float along = on[a].ux * on[b].ux + on[a].uz * on[b].uz;
					on[b].edge != on[a].edge && std::abs(along) > 0.866f && (along < 0.0f || std::abs(on[a].half - on[b].half) < 1.0f)
					&& std::abs((on[b].fx - on[a].fx) * on[a].uz - (on[b].fz - on[a].fz) * on[a].ux) > 1.0f && on[b].d < on[a].d) {
					r.at = on[b].at;
					break;
				}
	return r;
}

// The highest profile under v that rises or falls at most `rise` per sample (over: the lowest over it).
static std::vector<float> envelope(std::vector<float> v, float rise, bool over)
{
	for (size_t i = 1; i < v.size(); ++i)
		v[i] = over ? std::max(v[i], v[i - 1] - rise) : std::min(v[i], v[i - 1] + rise);
	for (size_t i = v.size() - 1; i-- > 0;)
		v[i] = over ? std::max(v[i], v[i + 1] - rise) : std::min(v[i], v[i + 1] + rise);
	return v;
}

// m either side of the centreline that is flat road (lanes and shoulders). Widths: SA lanes ~3.5 m, freeway
// shoulders ~2.5 m, other roads ~1 m; gravel ~2.75 m a lane. Town streets and yards are narrower (3 m lanes,
// no shoulder), a farm track is one vehicle wide. ponytail: by class and lanes only; OSM width tags when a road
// looks wrong.
static bool roadMinor(const RoadWay& way)
{
	return way.highway == "residential" || way.highway == "living_street" || way.highway == "service" || way.highway == "track";
}
static float roadHalf(const RoadWay& way)
{
	if (way.highway == "track")
		return 1.4f;
	const bool paved = way.surface == RoadWay::kPaved;
	const bool major = way.highway.starts_with("motorway") || way.highway.starts_with("trunk");
	const int lanes = way.lanes > 0 ? way.lanes : way.oneway || way.highway == "service" ? 1 : 2;
	if (roadMinor(way))
		return 0.5f * float(lanes) * (paved ? 3.0f : 2.75f) + 0.5f;
	return 0.5f * float(lanes) * (paved ? 3.5f : 2.75f) + (paved ? (major ? 2.5f : 1.0f) : 0.5f);
}

// Smooth curves: OSM's polylines turn only at their vertices, so every bend was a chain of corners (in the
// edges, the lines and the carving). At load each corner becomes a circular arc tangent to both of its
// segments (constant curvature, as roads are laid out, and what a follower wants), so everything that uses
// the edges' polylines (carving, surface, the markings' frame along the curve, the maps) sees one smooth
// centreline. The arc rounding p between a (before) and b (after), appended to out from its start on a-p to
// its end on p-b, ~10 cm chord error (in an even number of pieces if middle: then the middle is a sample);
// just p where it doesn't turn. Its tangent length is at most share x each segment (the corners at a
// segment's two ends split it) and keeps the arc within maxOff of p (a turn of a, tangent t: t tan(a / 4)),
// so a hairpin stays about as tight as OSM draws it.
static void roundCorner(const float* a, const float* p, const float* b, float shareA, float shareB, float maxOff, bool middle, std::vector<float>& out)
{
	const float ux = p[0] - a[0], uz = p[1] - a[1], vx = b[0] - p[0], vz = b[1] - p[1];
	const float la = std::hypot(ux, uz), lb = std::hypot(vx, vz);
	const float turn = std::atan2(ux * vz - uz * vx, ux * vx + uz * vz), angle = std::abs(turn);
	if (la < 1e-3f || lb < 1e-3f || angle < 1e-5f || angle > 3.1f) {
		out.insert(out.end(), {p[0], p[1]});
		return;
	}
	const float t = std::min({shareA * la, shareB * lb, maxOff / std::tan(0.25f * angle)});
	const float r = t / std::tan(0.5f * angle);
	const float piece = std::sqrt(0.8f / r); // the angle a 10 cm chord error allows: 2 acos(1 - 0.1 / r), float-safe
	const int n = middle ? 2 * std::max(1, int(std::ceil(0.5f * angle / piece))) : std::max(1, int(std::ceil(angle / piece)));
	const float sx = p[0] - ux / la * t, sz = p[1] - uz / la * t;
	// The start, from the centre (r to the right of a turn to the left), turned about the centre: relative to the
	// start, as r reaches ~10^8 m on a 4 km straight's slightest kink.
	const float side = turn > 0.0f ? r : -r, ox = uz / la * side, oz = -ux / la * side;
	for (int i = 0; i <= n; ++i) {
		const float a = turn * float(i) / float(n), s = std::sin(a), c1 = -2.0f * std::sin(0.5f * a) * std::sin(0.5f * a); // cos - 1
		out.insert(out.end(), {sx + ox * c1 - oz * s, sz + ox * s + oz * c1});
	}
}

// Rounds every edge's corners (roundCorner). A node where exactly two edge ends meet (an attribute change,
// a ring's start) is rounded like any vertex, so the curve flows through it: it moves to its arc's middle,
// which both edges then end on. Junctions (3+), dead ends and map-edge cuts keep their point, and each edge
// leaves them on its own tangent.
static void smoothRoads()
{
	std::vector<RoadEdge>& edges = s_roads.edges;
	const size_t nodes = s_roads.nodes.size() / 2;
	std::vector<std::array<int, 2>> ends(nodes, {-1, -1}); // a node's first two edge ends: edge x 2, + 1 for a b end
	std::vector<int> degree(nodes, 0);
	for (size_t k = 0; k < edges.size(); ++k)
		for (const int end : {0, 1}) {
			const size_t node = size_t(end ? edges[k].b : edges[k].a);
			if (degree[node] < 2)
				ends[node][size_t(degree[node])] = 2 * int(k) + end;
			++degree[node];
		}
	auto rounded = [&](int node) { return degree[size_t(node)] == 2; };
	// The point beside an edge end on its edge, and its share of the segment between them.
	auto beside = [&](int end) {
		const std::vector<float>& xz = edges[size_t(end / 2)].xz;
		return end & 1 ? &xz[xz.size() - 4] : &xz[2];
	};
	auto share = [&](int end) {
		const RoadEdge& e = edges[size_t(end / 2)];
		return e.xz.size() > 4 || rounded(end & 1 ? e.a : e.b) ? 0.5f : 1.0f;
	};
	std::vector<std::vector<float>> arcs(nodes); // per rounded node, from its first end's side to its second's
	for (size_t node = 0; node < nodes; ++node)
		if (rounded(int(node))) {
			const int e0 = ends[node][0], e1 = ends[node][1];
			const float off = std::min(roadHalf(s_roads.ways[size_t(edges[size_t(e0 / 2)].way)]), roadHalf(s_roads.ways[size_t(edges[size_t(e1 / 2)].way)]));
			roundCorner(beside(e0), &s_roads.nodes[2 * node], beside(e1), share(e0), share(e1), off, true, arcs[node]);
		}
	std::vector<float> xz, corner;
	auto add = [&](float x, float z) { // a point ~on the last one replaces it (an arc's end meeting the next's start), the first stays
		if (xz.size() >= 2 && std::abs(x - xz[xz.size() - 2]) + std::abs(z - xz[xz.size() - 1]) < 0.01f) {
			if (xz.size() == 2)
				return;
			xz.resize(xz.size() - 2);
		}
		xz.insert(xz.end(), {x, z});
	};
	// Half of a node's arc: leaving it (from the middle out to this end's side) or arriving (to the middle).
	auto half = [&](int end, bool leaving) {
		const size_t node = size_t(end & 1 ? edges[size_t(end / 2)].b : edges[size_t(end / 2)].a);
		const std::vector<float>& arc = arcs[node];
		const int n = int(arc.size() / 2) - 1, m = n / 2;
		const bool first = ends[node][0] == end;
		const int from = leaving ? m : first ? 0 : n, to = leaving ? (first ? 0 : n) : m, dir = to >= from ? 1 : -1;
		for (int i = from;; i += dir) {
			add(arc[2 * size_t(i)], arc[2 * size_t(i) + 1]);
			if (i == to)
				break;
		}
	};
	std::vector<std::vector<float>> smooth(edges.size());
	for (size_t k = 0; k < edges.size(); ++k) {
		const RoadEdge& e = edges[k];
		const size_t points = e.xz.size() / 2;
		const float off = roadHalf(s_roads.ways[size_t(e.way)]);
		xz.clear();
		if (rounded(e.a) && arcs[size_t(e.a)].size() > 2)
			half(2 * int(k), true);
		else
			add(e.xz[0], e.xz[1]);
		for (size_t i = 1; i + 1 < points; ++i) {
			corner.clear();
			roundCorner(&e.xz[2 * i - 2], &e.xz[2 * i], &e.xz[2 * i + 2], i == 1 && !rounded(e.a) ? 1.0f : 0.5f,
				i + 2 == points && !rounded(e.b) ? 1.0f : 0.5f, off, false, corner);
			for (size_t j = 0; j < corner.size(); j += 2)
				add(corner[j], corner[j + 1]);
		}
		if (rounded(e.b) && arcs[size_t(e.b)].size() > 2)
			half(2 * int(k) + 1, false);
		else
			add(e.xz[2 * points - 2], e.xz[2 * points - 1]);
		smooth[k] = xz;
	}
	for (size_t node = 0; node < nodes; ++node)
		if (arcs[node].size() > 2) {
			s_roads.nodes[2 * node] = arcs[node][arcs[node].size() / 2 - 1];
			s_roads.nodes[2 * node + 1] = arcs[node][arcs[node].size() / 2];
		}
	for (size_t k = 0; k < edges.size(); ++k) {
		RoadEdge& e = edges[k];
		e.xz = std::move(smooth[k]);
		for (size_t i = 0; i + 1 < e.xz.size(); i += 2) {
			e.minX = std::min(e.minX, e.xz[i]);
			e.maxX = std::max(e.maxX, e.xz[i]);
			e.minZ = std::min(e.minZ, e.xz[i + 1]);
			e.maxZ = std::max(e.maxZ, e.xz[i + 1]);
		}
	}
}

// Steepest grade: freeways ~8 %, other sealed roads ~12 %, passes and gravel 25 % (Sani's hairpins), tracks 40 %.
static float roadGrade(const RoadWay& way)
{
	const bool paved = way.surface == RoadWay::kPaved;
	const bool major = way.highway.starts_with("motorway") || way.highway.starts_with("trunk");
	const bool pass = way.name.find("Pass") != std::string::npos;
	return way.highway == "track" ? 0.4f : !paved || pass ? 0.25f : major ? 0.08f : 0.12f;
}

// One edge's shape: width and surface from its way, and its profile. pins: the junction heights at a and
// b, or null for a first, free profile (whose ends then set the junction heights).
static void buildShape(const RoadEdge& edge, const RoadWay& way, const float* pins, RoadShape& out)
{
	const bool paved = way.surface == RoadWay::kPaved;
	out.half = roadHalf(way);
	// A farm track was never built: it follows the ground (a short low-pass, steep, within 1.5 m of the DEM)
	// and keeps most of its bumps.
	const bool track = way.highway == "track", pass = way.name.find("Pass") != std::string::npos;
	out.noise = paved ? 0.0f : track ? 0.7f : 0.35f;
	out.surface = paved ? kTarmac : way.surface == RoadWay::kGravel ? kGravel : kDirt;
	// A pass's road is a ledge held up by drystone walls (the Swartberg's), not a cut with wide batters: on the
	// 32 m DEM, steep and narrow keeps its switchbacks apart.
	out.batter = pass ? 1.0f : 2.25f;
	const float grade = roadGrade(way);
	const size_t points = edge.xz.size() / 2;
	std::vector<float> along(points, 0.0f);
	for (size_t i = 1; i < points; ++i)
		along[i] = along[i - 1] + std::hypot(edge.xz[2 * i] - edge.xz[2 * i - 2], edge.xz[2 * i + 1] - edge.xz[2 * i - 1]);
	const float length = std::max(along.back(), 1e-3f);
	const int n = std::max(1, int(std::ceil(length / kProfileStep)));
	out.step = length / float(n);
	// A bridge's deck runs straight between its ends whatever the ground below does (separateGrades lifts it
	// clear of the roads it crosses).
	if (way.bridge && pins) {
		out.h.resize(size_t(n) + 1);
		for (int i = 0; i <= n; ++i)
			out.h[size_t(i)] = pins[0] + (pins[1] - pins[0]) * float(i) / float(n);
		return;
	}
	// The DEM under the centreline, and its range across the road to 16 m either side.
	std::vector<float> h(size_t(n) + 1), lo(size_t(n) + 1, FLT_MAX), hi(size_t(n) + 1, -FLT_MAX), sum;
	size_t j = 0;
	for (int i = 0; i <= n; ++i) {
		const float s = float(i) * out.step;
		while (j + 2 < points && along[j + 1] < s)
			++j;
		const float seg = std::max(along[j + 1] - along[j], 1e-3f), f = std::clamp((s - along[j]) / seg, 0.0f, 1.0f);
		const float dx = edge.xz[2 * j + 2] - edge.xz[2 * j], dz = edge.xz[2 * j + 3] - edge.xz[2 * j + 1];
		const float x = edge.xz[2 * j] + f * dx, z = edge.xz[2 * j + 1] + f * dz;
		for (float u = -16.0f; u <= 16.0f; u += 8.0f) {
			const float v = bicubic(s_dem, x + u * dz / seg, z - u * dx / seg);
			lo[size_t(i)] = std::min(lo[size_t(i)], v);
			hi[size_t(i)] = std::max(hi[size_t(i)], v);
			if (u == 0.0f)
				h[size_t(i)] = v;
		}
	}
	// A box filter along the road, radius r samples, the ends held.
	auto lowPass = [&](int r) {
		sum.assign(size_t(n) + 2, 0.0f);
		for (int i = 0; i <= n; ++i)
			sum[size_t(i) + 1] = sum[size_t(i)] + h[size_t(i)];
		for (int i = 0; i <= n; ++i) {
			const int a = std::max(0, i - r), b = std::min(n, i + r);
			h[size_t(i)] = (sum[size_t(b) + 1] - sum[size_t(a)]) / float(b - a + 1);
		}
	};
	// With pins, a ramp over the edge onto the junction heights, so connected edges meet.
	auto pin = [&] {
		if (!pins)
			return;
		const float da = pins[0] - h[0], db = pins[1] - h[size_t(n)];
		for (int i = 0; i <= n; ++i)
			h[size_t(i)] += da + (db - da) * float(i) / float(n);
	};
	// Low-passed (a 52 m box twice, a ~100 m triangle; a track 20 m), pinned, then the closest profile within the grade:
	// the mean of the highest one under it and the lowest over it, re-pinned; a few rounds settle the
	// pins' share. An edge too short for its ends' difference gets the grade it needs.
	lowPass(track ? 2 : 6);
	lowPass(track ? 2 : 6);
	pin();
	const float rise = std::max(grade, pins ? 1.02f * std::abs(pins[1] - pins[0]) / length : 0.0f) * out.step;
	for (int round = 0; round < 4; ++round) {
		const std::vector<float> under = envelope(h, rise, false), over = envelope(h, rise, true);
		for (int i = 0; i <= n; ++i)
			h[size_t(i)] = 0.5f * (under[size_t(i)] + over[size_t(i)]);
		pin();
	}
	// Then within 4 m (a track 1.5) of the ground 16 m either side, at up to twice the grade (30 % at most): where OSM's
	// line and the 32 m DEM disagree on a steep face (Chapman's Peak's centreline drops 100 m in 180 m),
	// holding the grade left the road on a 50 m embankment. The band's bottom and top as the closest
	// profiles within that grade; where even those cross, midway (all three stay within it).
	const float steep = std::max(rise, std::min(2.0f * grade, 0.3f) * out.step);
	for (int i = 0; i <= n; ++i)
		lo[size_t(i)] -= track ? 1.5f : 4.0f, hi[size_t(i)] += track ? 1.5f : 4.0f;
	lo = envelope(lo, steep, true);
	hi = envelope(hi, steep, false);
	for (int i = 0; i <= n; ++i)
		h[size_t(i)] = lo[size_t(i)] > hi[size_t(i)] ? 0.5f * (lo[size_t(i)] + hi[size_t(i)]) : std::clamp(h[size_t(i)], lo[size_t(i)], hi[size_t(i)]);
	pin();
	out.h = std::move(h);
}

// A box filter, radius r samples, twice (a vertical curve over ~2r samples either side of a kink), over w: a
// run with 2r samples of what lies past its ends either side. Returns the run, its ends put back exactly by a
// linear correction (a little, if the surroundings carry on as it does).
static std::vector<float> smoothRun(std::vector<float> w, int r)
{
	const int pad = 2 * r, n = int(w.size()) - 1 - 2 * pad;
	const float a = w[size_t(pad)], b = w[size_t(n + pad)];
	std::vector<float> sum(w.size() + 1, 0.0f), v(size_t(n) + 1);
	for (int pass = 0; pass < 2; ++pass) {
		for (size_t i = 0; i < w.size(); ++i)
			sum[i + 1] = sum[i] + w[i];
		for (int i = 0; i < int(w.size()); ++i) {
			const int lo = std::max(i - r, 0), hi = std::min(i + r, int(w.size()) - 1);
			w[size_t(i)] = (sum[size_t(hi) + 1] - sum[size_t(lo)]) / float(hi - lo + 1);
		}
	}
	const float da = a - w[size_t(pad)], db = b - w[size_t(n + pad)];
	for (int i = 0; i <= n; ++i)
		v[size_t(i)] = w[size_t(i + pad)] + da + (db - da) * float(i) / float(std::max(n, 1));
	return v;
}

// Grade separation (roads stage 4). A bridge spans every road it crosses without a shared node (one on the
// ground, or a bridge of a lower layer): its deck runs straight between its ends, and over each road under it
// rises to clear it (5.5 m over a freeway, 5 m over other roads, plus the slab) across that road's width,
// falling away at half the bridge's grade either side. Where that is higher than the deck's ends (the DEM's approaches
// too low), the ends rise, and the roads from them ramp down at half their grade until they meet their profile:
// the approach embankments, and the next node rising too if a ramp reaches it. The roads under keep their own
// profiles (the bridge isn't carved, so nothing blends them into a ramp any more). A few rounds, as a lifted road
// may itself pass under a bridge. nodeH: the junction heights the edges were pinned to, lifted here.
static void separateGrades(std::vector<float>& nodeH)
{
	const std::vector<RoadEdge>& edges = s_roads.edges;
	auto way = [&](size_t k) -> const RoadWay& { return s_roads.ways[size_t(edges[k].way)]; };
	// OSM's layer: a bridge's (1 untagged), 0 on the ground. Tunnels are under everything and not carved.
	auto layer = [&](const RoadWay& w) { return w.bridge ? (w.layer != 0 ? w.layer : 1) : 0; };
	struct Under
	{
		int bridge, lower;
		float s, reach;  // m along the bridge, and either side of that the lower road's width spans
		float ls, clear; // m along the lower road; the height the deck's surface must have over it
	};
	// Per bridge, on the pool (every edge's box against each bridge's: ~30 ms on the cape on one core).
	std::vector<std::vector<Under>> found(edges.size());
	for (size_t k = 0; k < edges.size(); ++k)
		if (way(k).bridge)
			worldPoolPush(0, [&, k] {
				const RoadEdge& b = edges[k];
				std::vector<Under>& under = found[k];
				for (size_t j = 0; j < edges.size(); ++j) {
					const RoadEdge& o = edges[j];
					const RoadWay& ow = way(j);
					if (j == k || ow.tunnel || layer(ow) >= layer(way(k)) || o.minX > b.maxX || o.maxX < b.minX || o.minZ > b.maxZ
						|| o.maxZ < b.minZ || o.a == b.a || o.a == b.b || o.b == b.a || o.b == b.b)
						continue;
					const bool freeway = ow.highway.starts_with("motorway") || ow.highway.starts_with("trunk");
					float sb = 0.0f;
					for (size_t i = 0; i + 3 < b.xz.size(); i += 2) {
						const float bdx = b.xz[i + 2] - b.xz[i], bdz = b.xz[i + 3] - b.xz[i + 1], bl = std::hypot(bdx, bdz);
						float so = 0.0f;
						for (size_t m = 0; m + 3 < o.xz.size(); m += 2) {
							const float odx = o.xz[m + 2] - o.xz[m], odz = o.xz[m + 3] - o.xz[m + 1], ol = std::hypot(odx, odz);
							const float den = bdx * odz - bdz * odx, rx = o.xz[m] - b.xz[i], rz = o.xz[m + 1] - b.xz[i + 1];
							const float t = den != 0.0f ? (rx * odz - rz * odx) / den : -1.0f, u = den != 0.0f ? (rx * bdz - rz * bdx) / den : -1.0f;
							if (t >= 0.0f && t < 1.0f && u >= 0.0f && u < 1.0f) {
								const float sine = std::abs(den) / std::max(bl * ol, 1e-6f); // a skew crossing spans more of the bridge
								under.push_back({int(k), int(j), sb + t * bl, (s_shapes[j].half + 2.0f) / std::max(sine, 0.25f), so + u * ol,
									(freeway ? 5.5f : 5.0f) + kDeckDepth});
							}
							so += ol;
						}
						sb += bl;
					}
				}
			});
	worldPoolDrain();
	std::vector<Under> under;
	for (const std::vector<Under>& f : found)
		under.insert(under.end(), f.begin(), f.end());
	if (under.empty())
		return;
	// Lifts ramp at half a road's steepest grade (4 % on a freeway, 6 % other sealed roads): an interchange's ramp
	// terminal rises with its bridge rather than kinking at the junction where the lifted roads blend.
	std::vector<float> grade(edges.size()), length(edges.size());
	for (size_t k = 0; k < edges.size(); ++k) {
		grade[k] = 0.5f * roadGrade(way(k));
		length[k] = s_shapes[k].step * float(s_shapes[k].h.size() - 1);
	}
	struct Crest
	{
		float s, reach, need;
	};
	// m: the vertical curves' radius along the road (smoothRun's box), and how much wider than the road under it a
	// crest's top is, so the curve rounds its shoulders, not its top.
	constexpr float kCurve = 12.0f;
	std::vector<std::vector<Crest>> crests(edges.size());
	std::vector<float> H = nodeH; // lifted
	// An edge's height with the lifts so far: a bridge's line between its ends and its crests, any other road its
	// profile or the ramps down from its ends, whichever is higher.
	auto heightAt = [&](size_t k, float s) {
		const RoadEdge& e = edges[k];
		const float ha = H[size_t(e.a)], hb = H[size_t(e.b)], g = grade[k], l = length[k];
		if (!way(k).bridge)
			return std::max({profileAt(s_shapes[k], s), ha - g * s, hb - g * (l - s)});
		float h = ha + (hb - ha) * s / std::max(l, 1e-3f);
		for (const Crest& c : crests[k])
			h = std::max(h, c.need - g * std::max(0.0f, std::abs(s - c.s) - c.reach - kCurve));
		return h;
	};
	for (int round = 0; round < 6; ++round) {
		bool lifted = false;
		for (std::vector<Crest>& c : crests)
			c.clear();
		for (const Under& u : under) {
			const float need = heightAt(size_t(u.lower), u.ls) + u.clear;
			crests[size_t(u.bridge)].push_back({u.s, u.reach, need});
			const RoadEdge& e = edges[size_t(u.bridge)];
			const float g = grade[size_t(u.bridge)], l = length[size_t(u.bridge)];
			for (const auto& [node, from] : {std::pair{e.a, u.s}, std::pair{e.b, l - u.s}})
				if (const float h = need - g * std::max(0.0f, from - u.reach - kCurve); h > H[size_t(node)] + 0.01f) {
					H[size_t(node)] = h;
					lifted = true;
				}
		}
		if (!lifted)
			break;
		// The lifts run on down every road from a lifted node at its grade (passes until nothing rises).
		for (bool more = true; more;) {
			more = false;
			for (size_t k = 0; k < edges.size(); ++k) {
				const size_t a = size_t(edges[k].a), b = size_t(edges[k].b);
				const float drop = grade[k] * length[k];
				if (H[a] - drop > H[b] + 0.01f)
					H[b] = H[a] - drop, more = true;
				if (H[b] - drop > H[a] + 0.01f)
					H[a] = H[b] - drop, more = true;
			}
		}
	}
	// The profiles with their lifts, the kinks where a ramp or a crest meets the rest rounded into ~50 m vertical
	// curves. Smoothed on past the ends into the edge that carries straight on (within 30 degrees: the other side of
	// a bridge's end, the through road at a ramp's junction), so both round the same curve through the node; where
	// none does (a T, a dead end), by odd reflection (the end keeps its slope).
	std::vector<std::vector<int>> at(nodeH.size()); // the edges at each node
	for (size_t k = 0; k < edges.size(); ++k)
		for (const int node : {edges[k].a, edges[k].b})
			at[size_t(node)].push_back(int(k));
	auto leaving = [&](size_t k, int node) { // unit direction edge k leaves node in
		const std::vector<float>& xz = edges[k].xz;
		const size_t i = node == edges[k].a ? 0 : xz.size() - 2, j = node == edges[k].a ? 2 : xz.size() - 4;
		const float dx = xz[j] - xz[i], dz = xz[j + 1] - xz[i + 1], l = std::max(std::hypot(dx, dz), 1e-4f);
		return std::array<float, 2>{dx / l, dz / l};
	};
	auto past = [&](size_t k, int node, float d, float mirror) { // d m past edge k's end at node
		const std::array<float, 2> out = leaving(k, node);
		int m = -1;
		float straightest = -0.866f;
		for (const int o : at[size_t(node)])
			if (o != int(k)) {
				const std::array<float, 2> on = leaving(size_t(o), node);
				if (const float dot = out[0] * on[0] + out[1] * on[1]; dot < straightest)
					straightest = dot, m = o;
			}
		if (m < 0)
			return 2.0f * heightAt(k, mirror) - heightAt(k, mirror + (node == edges[k].a ? d : -d));
		return heightAt(size_t(m), edges[size_t(m)].a == node ? std::min(d, length[size_t(m)]) : std::max(length[size_t(m)] - d, 0.0f));
	};
	std::vector<std::vector<float>> lifted(edges.size());
	int crossing = 0, ramped = 0;
	for (size_t k = 0; k < edges.size(); ++k) {
		const RoadEdge& e = edges[k];
		const bool bridge = way(k).bridge;
		if (!bridge && H[size_t(e.a)] == nodeH[size_t(e.a)] && H[size_t(e.b)] == nodeH[size_t(e.b)])
			continue;
		const float step = s_shapes[k].step;
		const int n = int(s_shapes[k].h.size()) - 1, r = int(std::lround(kCurve / step));
		std::vector<float> w(size_t(n + 1 + 4 * r));
		for (int i = -2 * r; i <= n + 2 * r; ++i)
			w[size_t(i + 2 * r)] = i < 0 ? past(k, e.a, -float(i) * step, 0.0f) : i > n ? past(k, e.b, float(i - n) * step, length[k])
				: heightAt(k, float(i) * step);
		lifted[k] = smoothRun(std::move(w), r);
		crossing += bridge && !crests[k].empty();
		ramped += !bridge;
	}
	for (size_t k = 0; k < edges.size(); ++k) // after all of them: each edge's padding read its neighbours' heights before
		if (!lifted[k].empty())
			s_shapes[k].h = std::move(lifted[k]);
	nodeH = H;
	std::fprintf(stderr, "roads: %zu grade-separated crossings, %d bridges over roads, %d roads ramped up to them\n", under.size(), crossing, ramped);
}

// Every bridge's deck as quads (world.h BridgeMesh), from its profile: in section a slab kDeckDepth deep, the
// road on top, a parapet each side (a concrete wall 0.4 m wide, 0.9 m high, as SA's freeway bridges have),
// closed at the ends. It runs on 1.5 m past each end as a lip, on along its end's slope and dipping 25 cm under it
// (so under the approach's surface): the tyres (one deepest contact each) would take a slab's end or edge flush
// with the road for a wall; under it a pier every 30 m or less (a crosshead on round columns, a wall where it's low; moved up to 12 m to stand clear of the roads
// below, left out if none is), and an abutment wall at each end where the ground falls away from the deck.
// After the index (the ground and the roads below come from worldHeight and worldRoad).
static std::vector<BridgeMesh> s_bridges;
static void buildBridges()
{
	constexpr float kParapet = 0.4f, kRail = 0.9f, kSpan = 30.0f, kLip = 1.5f, kSink = 0.25f;
	constexpr float kAtGrade = 1.0f, kBeside = 2.5f; // m: no parapet while the deck is within kAtGrade of the ground kBeside out
	constexpr float kBeam = 0.2f;                    // m the slab's edge beam stands proud of the parapet's face
	constexpr float kCap = 1.2f, kCapAlong = 1.2f, kColumn = 0.6f; // m: a pier's crosshead depth and thickness, its columns' radius
	for (size_t k = 0; k < s_roads.edges.size(); ++k)
		if (s_roads.ways[size_t(s_roads.edges[k].way)].bridge)
			s_bridges.push_back({int(k), {}, {}, 0, s_shapes[k].surface, {FLT_MAX, FLT_MAX, FLT_MAX}, {-FLT_MAX, -FLT_MAX, -FLT_MAX}});
	for (BridgeMesh& m : s_bridges) // on the pool, each its own
		worldPoolPush(0, [&m] {
			const RoadEdge& edge = s_roads.edges[size_t(m.edge)];
			const RoadShape& shape = s_shapes[size_t(m.edge)];
			const float length = shape.step * float(shape.h.size() - 1), half = shape.half, outer = half + kParapet;
			// The centreline s m along (straight on past the ends: the lips), its left (unit, +across), the deck's height
			// and its parapets' heights (left, right; 0 where there is none, below).
			struct At
			{
				float x, z, lx, lz, h;
				float rail[2];
			};
			auto at = [&](float s) {
				const float out = std::max({-s, s - length, 0.0f}), end = s < 0.0f ? 0.0f : length;
				const float slope = (profileAt(shape, end) - profileAt(shape, end + (s < 0.0f ? 1.0f : -1.0f))) * (out > 0.0f ? 1.0f : 0.0f);
				const float h = profileAt(shape, s) + out * slope - kSink * out / kLip;
				float s0 = 0.0f;
				for (size_t i = 0; i + 3 < edge.xz.size(); i += 2) {
					const float dx = edge.xz[i + 2] - edge.xz[i], dz = edge.xz[i + 3] - edge.xz[i + 1], l = std::max(std::hypot(dx, dz), 1e-4f);
					if (s <= s0 + l || i + 4 >= edge.xz.size()) {
						const float f = std::clamp((s - s0) / l, i == 0 ? -FLT_MAX : 0.0f, i + 4 >= edge.xz.size() ? FLT_MAX : 1.0f);
						return At{edge.xz[i] + f * dx, edge.xz[i + 1] + f * dz, dz / l, -dx / l, h, {kRail, kRail}};
					}
					s0 += l;
				}
				return At{edge.xz[0], edge.xz[1], 1.0f, 0.0f, h, {kRail, kRail}};
			};
			// One quad, wound counter-clockwise seen from out (a direction it faces), with its corners' frames.
			auto quad = [&](const std::array<std::array<float, 3>, 4>& p, const std::array<float, 3>& out, const float* frame = nullptr) {
				const float d0[3] = {p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]}, d1[3] = {p[3][0] - p[1][0], p[3][1] - p[1][1], p[3][2] - p[1][2]};
				const float n[3] = {d0[1] * d1[2] - d0[2] * d1[1], d0[2] * d1[0] - d0[0] * d1[2], d0[0] * d1[1] - d0[1] * d1[0]};
				const bool flip = n[0] * out[0] + n[1] * out[1] + n[2] * out[2] < 0.0f;
				for (int c = 0; c < 4; ++c) {
					const int q = flip ? 3 - c : c;
					m.xyz.insert(m.xyz.end(), p[size_t(q)].begin(), p[size_t(q)].end());
					m.frame.insert(m.frame.end(), {frame ? frame[2 * q] : 0.0f, frame ? frame[2 * q + 1] : 0.0f});
					for (int a = 0; a < 3; ++a)
						m.min[a] = std::min(m.min[a], p[size_t(q)][size_t(a)]), m.max[a] = std::max(m.max[a], p[size_t(q)][size_t(a)]);
				}
			};
			// The section, round from the left slab edge's foot over the road to the right one's and back under the slab:
			// per corner its across (+ left) and height (the parapet's top where kRail, the slab's underside, the road), the
			// slab's edge beam standing kBeam proud of the parapet's face (its shadow line is what says "deck" from the
			// side). The outward normal of the side from one corner to the next is (dy, -du) of that side.
			constexpr int kCorners = 12;
			auto corner2 = [&](const At& a, int c, float& u, float& y) {
				const int side = c < 6 ? 0 : 1, k = c < 6 ? c : 11 - c; // the right half mirrors the left
				const float beam = outer + kBeam;
				u = (side ? -1.0f : 1.0f) * (k < 2 ? beam : k < 4 ? outer : half);
				y = k == 0 ? -kDeckDepth : k == 3 || k == 4 ? a.rail[side] : 0.0f;
			};
			auto corner = [&](const At& a, int c) {
				float u, y;
				corner2(a, c, u, y);
				return std::array<float, 3>{a.x + u * a.lx, a.h + y, a.z + u * a.lz};
			};
			const int n = int(shape.h.size()) - 1;
			std::vector<float> along{-kLip};
			for (int i = 0; i <= n; ++i)
				along.push_back(float(i) * shape.step);
			along.push_back(length + kLip);
			std::vector<At> slices;
			for (const float s : along)
				slices.push_back(at(s));
			// Parapets only where the deck stands clear of the ground: none from either end in while it is within kAtGrade
			// of the ground kBeside m out from its edge (past the cap's rise under it: an approach at grade has none, and a
			// ramp's bridge begins on the ground beside its freeway), nor where a parapet's foot would be on another road's
			// surface or on another deck at about this height (two one-lane bridges side by side, the M5's over the N1,
			// overlap: there they lay along and across the lanes). Without one the slab keeps a 0.4 m ledge at road level;
			// the lips take their end's.
			auto onDeck = [&](float x, float z, float h) {
				uint32_t count;
				const uint32_t* ids = roadCell(x, z, count);
				for (uint32_t k = 0; k < count; ++k) {
					const RoadSeg& s = s_segs[ids[k]];
					if (!s.bridge || s.edge == m.edge)
						continue;
					const float px = x - s.ax, pz = z - s.az, t = std::clamp((px * s.dx + pz * s.dz) * s.invLen2, 0.0f, 1.0f);
					const float ex = px - t * s.dx, ez = pz - t * s.dz, reach = s.half + kParapet;
					if (ex * ex + ez * ez < reach * reach && std::abs(profileAt(s_shapes[size_t(s.edge)], s.s0 + t * s.len) - h) < 1.5f)
						return true;
				}
				return false;
			};
			for (int side = 0; side < 2; ++side) {
				const float u = side ? -1.0f : 1.0f;
				auto clear = [&](const At& a) {
					return a.h - worldHeight(a.x + u * (outer + kBeside) * a.lx, a.z + u * (outer + kBeside) * a.lz);
				};
				auto onRoad = [&](const At& a) {
					const float x = a.x + u * outer * a.lx, z = a.z + u * outer * a.lz;
					return worldRoad(x, z, 1.0f) >= 0.5f || onDeck(x, z, a.h);
				};
				const int last = int(slices.size()) - 2;
				int lo = 1, hi = last;
				while (lo <= hi && clear(slices[size_t(lo)]) < kAtGrade)
					slices[size_t(lo++)].rail[side] = 0.0f;
				while (hi >= lo && clear(slices[size_t(hi)]) < kAtGrade)
					slices[size_t(hi--)].rail[side] = 0.0f;
				for (int i = 1; i <= last; ++i)
					if (slices[size_t(i)].rail[side] > 0.0f && onRoad(slices[size_t(i)]))
						slices[size_t(i)].rail[side] = 0.0f;
				slices.front().rail[side] = slices[1].rail[side];
				slices.back().rail[side] = slices[size_t(last)].rail[side];
			}
			constexpr int kRoadSide = 5; // the corner the road surface starts at (left road edge to right)
			for (int pass = 0; pass < 2; ++pass) // the road surface first (deckQuads), then the concrete
				for (size_t i = 0; i + 1 < slices.size(); ++i) {
					const At &a = slices[i], &b = slices[i + 1];
					for (int c = 0; c < kCorners; ++c) {
						if ((c == kRoadSide) != (pass == 0))
							continue;
						const int d = (c + 1) % kCorners;
						float u0, y0, u1, y1;
						corner2(a, c, u0, y0);
						corner2(a, d, u1, y1);
						if (std::abs(u1 - u0) + std::abs(y1 - y0) < 1e-3f) {
							float v0, w0, v1, w1;
							corner2(b, c, v0, w0);
							corner2(b, d, v1, w1);
							if (std::abs(v1 - v0) + std::abs(w1 - w0) < 1e-3f)
								continue; // no parapet on either slice: its faces have no area
						}
						const float s0 = along[i], s1 = along[i + 1];
						const float frame[8] = {half, s0, -half, s0, -half, s1, half, s1};
						const float nu = y1 - y0, ny = -(u1 - u0); // (dy, -du): outward
						quad({corner(a, c), corner(a, d), corner(b, d), corner(b, c)},
							{nu * 0.5f * (a.lx + b.lx), ny, nu * 0.5f * (a.lz + b.lz)}, c == kRoadSide ? frame : nullptr);
						m.deckQuads += c == kRoadSide;
					}
				}
			// The ends: the slab's and the parapets' ends, facing back along the road.
			for (const size_t i : {size_t(0), slices.size() - 1}) {
				const At& a = slices[i];
				const std::array<float, 3> out{(i == 0 ? 1.0f : -1.0f) * a.lz, 0.0f, (i == 0 ? -1.0f : 1.0f) * a.lx}; // -/+ along
				auto p = [&](float u, float y) { return std::array<float, 3>{a.x + u * a.lx, a.h + y, a.z + u * a.lz}; };
				quad({p(outer + kBeam, -kDeckDepth), p(outer + kBeam, 0.0f), p(-outer - kBeam, 0.0f), p(-outer - kBeam, -kDeckDepth)}, out);
				for (int side = 0; side < 2; ++side)
					if (a.rail[side] > 0.0f) {
						const float u = side ? -1.0f : 1.0f;
						quad({p(u * outer, 0.0f), p(u * outer, a.rail[side]), p(u * half, a.rail[side]), p(u * half, 0.0f)}, out);
					}
			}
			// A box across +-w, along +-t, from y0 up to y1 at a, its sides outward.
			auto box = [&](const At& a, float w, float t, float y0, float y1) {
				const float fx = -a.lz, fz = a.lx; // along
				auto p = [&](float u, float v, float y) { return std::array<float, 3>{a.x + u * a.lx + v * fx, y, a.z + u * a.lz + v * fz}; };
				quad({p(w, -t, y0), p(w, t, y0), p(w, t, y1), p(w, -t, y1)}, {a.lx, 0.0f, a.lz});
				quad({p(-w, -t, y0), p(-w, t, y0), p(-w, t, y1), p(-w, -t, y1)}, {-a.lx, 0.0f, -a.lz});
				quad({p(-w, t, y0), p(w, t, y0), p(w, t, y1), p(-w, t, y1)}, {fx, 0.0f, fz});
				quad({p(-w, -t, y0), p(w, -t, y0), p(w, -t, y1), p(-w, -t, y1)}, {-fx, 0.0f, -fz});
				quad({p(-w, -t, y0), p(w, -t, y0), p(w, t, y0), p(-w, t, y0)}, {0.0f, -1.0f, 0.0f});
			};
			// A pier at s under the slab: a wall across +-w (the abutments at the ends, from the ground a metre in up to
			// the slab), or a crosshead that wide and kCap deep on one or two round columns (as SA's freeway bridges have:
			// a pair under a two-lane deck, one under a narrower ramp's), each a 16-sided prism from the ground a metre in.
			// None if the ground is nearly up to the slab, or clear is set and a road is under it.
			auto pier = [&](float s, float w, bool wall, bool clear) {
				const At a = at(s);
				const float t = wall ? 0.5f : 0.5f * kCapAlong;
				const float fx = -a.lz, fz = a.lx;
				auto p = [&](float u, float v, float y) { return std::array<float, 3>{a.x + u * a.lx + v * fx, y, a.z + u * a.lz + v * fz}; };
				float ground = FLT_MAX;
				for (float u = -w; u <= w + 0.01f; u += std::max(0.5f * w, 0.1f))
					for (const float v : {-t, t}) {
						const auto q = p(u, v, 0.0f);
						if (clear && worldRoad(q[0], q[2], 1.0f) > 0.0f)
							return false;
						ground = std::min(ground, worldHeight(q[0], q[2]));
					}
				const float top = a.h - kDeckDepth, bottom = ground - 1.0f;
				if (top - ground < 0.5f)
					return false;
				if (wall || top - ground < kCap + 1.0f) { // too low for columns: a wall
					box(a, w, t, bottom, top);
					return true;
				}
				box(a, w, t, top - kCap, top);
				const int columns = w > 2.0f * kColumn + 1.5f ? 2 : 1;
				for (int k = 0; k < columns; ++k) {
					const float u = columns == 1 ? 0.0f : (k ? -1.0f : 1.0f) * (w - kColumn - 0.3f);
					constexpr int kSides = 16;
					for (int i = 0; i < kSides; ++i) {
						const float a0 = float(i) * 2.0f * kPi / kSides, a1 = float(i + 1) * 2.0f * kPi / kSides;
						const float c0 = std::cos(a0), s0 = std::sin(a0), c1 = std::cos(a1), s1 = std::sin(a1), mid = 0.5f * (a0 + a1);
						quad({p(u + kColumn * c0, kColumn * s0, bottom), p(u + kColumn * c1, kColumn * s1, bottom),
							p(u + kColumn * c1, kColumn * s1, top - kCap), p(u + kColumn * c0, kColumn * s0, top - kCap)},
							{std::cos(mid) * a.lx + std::sin(mid) * fx, 0.0f, std::cos(mid) * a.lz + std::sin(mid) * fz});
					}
				}
				return true;
			};
			pier(0.5f, outer, true, false);
			pier(length - 0.5f, outer, true, false);
			const int spans = int(std::ceil(length / kSpan));
			for (int i = 1; i < spans; ++i)
				for (int shift = 0; shift <= 12; shift += 2)
					if (pier(float(i) * length / float(spans) + float(shift), 0.7f * half, false, true)
						|| (shift > 0 && pier(float(i) * length / float(spans) - float(shift), 0.7f * half, false, true)))
						break;
		});
	worldPoolDrain();
}

const std::vector<BridgeMesh>& worldBridges()
{
	return s_bridges;
}

bool worldUnderBridge(float x, float z, float reach)
{
	uint32_t n;
	const uint32_t* ids = roadCell(x, z, n);
	for (uint32_t k = 0; k < n; ++k) {
		const RoadSeg& s = s_segs[ids[k]];
		if (!s.bridge)
			continue;
		const float px = x - s.ax, pz = z - s.az, t = std::clamp((px * s.dx + pz * s.dz) * s.invLen2, 0.0f, 1.0f);
		const float r = s.half + 0.4f + reach;
		if ((px - t * s.dx) * (px - t * s.dx) + (pz - t * s.dz) * (pz - t * s.dz) < r * r)
			return true;
	}
	return false;
}

float worldTopHeight(float x, float z)
{
	float top = worldHeight(x, z);
	uint32_t n;
	const uint32_t* ids = roadCell(x, z, n);
	for (uint32_t k = 0; k < n; ++k) {
		const RoadSeg& s = s_segs[ids[k]];
		const float px = x - s.ax, pz = z - s.az, along = (px * s.dx + pz * s.dz) * s.invLen2;
		if (!s.bridge || along < 0.0f || along > 1.0f || std::abs(px * s.dz - pz * s.dx) * std::sqrt(s.invLen2) > s.half + 0.4f)
			continue;
		top = std::max(top, profileAt(s_shapes[size_t(s.edge)], s.s0 + along * s.len));
	}
	return top;
}

// m: a kerb's radius where a road turns into another (towns ~6, main roads ~10, a freeway's ramps 15).
static float kerbRadius(const RoadWay& way)
{
	const std::string& c = way.highway;
	return c.starts_with("motorway") || c.starts_with("trunk") ? 15.0f
		: c.starts_with("primary") || c.starts_with("secondary") ? 10.0f
		: c.starts_with("tertiary") ? 8.0f
		: c == "track" ? 3.0f : 6.0f;
}

// Junctions (3+ edges), once the profiles are done: each through road's approaches (RoadJoin) and a fillet in each
// corner between two neighbouring roads (RoadFillet; not beside a bridge or tunnel, nor where they carry nearly
// straight on or run nearly together).
static void buildJunctions()
{
	const std::vector<RoadEdge>& edges = s_roads.edges;
	std::vector<std::vector<int>> at(s_roads.nodes.size() / 2); // edge ends at each node: 2 x edge, + 1 for a b end
	for (size_t k = 0; k < edges.size(); ++k)
		if (edges[k].a != edges[k].b) {
			at[size_t(edges[k].a)].push_back(2 * int(k));
			at[size_t(edges[k].b)].push_back(2 * int(k) + 1);
		}
	struct End
	{
		int edge;
		bool fromB, ground;
		float ux, uz, angle;
	};
	std::vector<End> ends;
	for (size_t node = 0; node < at.size(); ++node) {
		if (at[node].size() < 3)
			continue;
		const float nx = s_roads.nodes[2 * node], nz = s_roads.nodes[2 * node + 1];
		ends.clear();
		for (const int end : at[node]) {
			const RoadEdge& e = edges[size_t(end / 2)];
			const float* p = end & 1 ? &e.xz[e.xz.size() - 4] : &e.xz[2];
			const float dx = p[0] - nx, dz = p[1] - nz, l = std::max(std::hypot(dx, dz), 1e-4f);
			const RoadWay& way = s_roads.ways[size_t(e.way)];
			ends.push_back({end / 2, (end & 1) != 0, !way.bridge && !way.tunnel, dx / l, dz / l, std::atan2(dx, dz)});
		}
		// The through road: the two that carry straight on (within 30 degrees), the widest pair if more do.
		int t0 = -1, t1 = -1;
		float widest = 0.0f;
		for (size_t i = 0; i < ends.size(); ++i)
			for (size_t j = i + 1; j < ends.size(); ++j) {
				const float width = s_shapes[size_t(ends[i].edge)].half + s_shapes[size_t(ends[j].edge)].half;
				if (ends[i].ux * ends[j].ux + ends[i].uz * ends[j].uz < -0.866f && width > widest
					&& !s_roads.ways[size_t(edges[size_t(ends[i].edge)].way)].tunnel && !s_roads.ways[size_t(edges[size_t(ends[j].edge)].way)].tunnel)
					widest = width, t0 = int(i), t1 = int(j);
			}
		if (t0 >= 0)
			for (int c = 0; c < int(ends.size()); ++c)
				if (c != t0 && c != t1 && ends[size_t(c)].ground) {
					// Across the through road's half width from the node (further where it joins at a slant, a merge's).
					const End &e = ends[size_t(c)], &t = ends[size_t(t0)];
					const float sine = std::abs(e.ux * t.uz - e.uz * t.ux);
					RoadJoin j{nx, nz, t.ux, t.uz, {t.edge, ends[size_t(t1)].edge}, {t.fromB, ends[size_t(t1)].fromB},
						0.5f * widest / std::max(sine, 0.25f) + 1.0f, FLT_MAX, -FLT_MAX};
					const float within = j.reach + 14.0f + s_shapes[size_t(e.edge)].half * 2.0f + kBatterMax; // m from the node a conformed point can be
					for (int m = 0; m < 2; ++m) {
						const RoadShape& through = s_shapes[size_t(j.m[m])];
						const int n = int(through.h.size()) - 1, reach = std::min(n, int(std::ceil(within / through.step)));
						const auto from = through.h.begin() + (j.fromB[m] ? n - reach : 0);
						j.lo = std::min(j.lo, *std::min_element(from, from + reach + 1));
						j.hi = std::max(j.hi, *std::max_element(from, from + reach + 1));
					}
					s_shapes[size_t(e.edge)].join[e.fromB] = int(s_joins.size());
					s_joins.push_back(j);
				}
		// Fillets, in each corner between neighbours round the node.
		std::sort(ends.begin(), ends.end(), [](const End& p, const End& q) { return p.angle < q.angle; });
		for (size_t i = 0; i < ends.size(); ++i) {
			const End &e0 = ends[i], &e1 = ends[(i + 1) % ends.size()];
			const float angle = std::fmod(e1.angle - e0.angle + 4.0f * kPi, 2.0f * kPi); // the corner between them
			if (!e0.ground || !e1.ground || e0.edge == e1.edge || angle < 0.26f || angle > 2.6f)
				continue;
			const float cosine = std::cos(angle), sine = std::sin(angle), tanHalf = std::tan(0.5f * angle);
			RoadFillet f{nx, nz, {e0.ux, e1.ux}, {e0.uz, e1.uz}, {}, {}, {s_shapes[size_t(e0.edge)].half, s_shapes[size_t(e1.edge)].half}, {}, 0.0f, 0.0f,
				0.0f, {e0.edge, e1.edge}, {e0.fromB, e1.fromB}};
			for (int k = 0; k < 2; ++k) { // towards the other road
				f.nx[k] = (f.ux[1 - k] - cosine * f.ux[k]) / sine;
				f.nz[k] = (f.uz[1 - k] - cosine * f.uz[k]) / sine;
			}
			// Where the edges cross (m along each), and a sharp corner's radius cut so its arc ends within the class's
			// radius of it (a merge's nose stays a nose), and on the straight each road leaves the node on.
			float r = std::min(kerbRadius(s_roads.ways[size_t(edges[size_t(e0.edge)].way)]), kerbRadius(s_roads.ways[size_t(edges[size_t(e1.edge)].way)]))
				* std::min(1.0f, tanHalf);
			float corner[2];
			for (int k = 0; k < 2; ++k) {
				corner[k] = (f.half[1 - k] + f.half[k] * cosine) / sine;
				const std::vector<float>& xz = edges[size_t(f.edge[k])].xz;
				float straight = 0.0f;
				for (size_t p = 1; p < xz.size() / 2; ++p) {
					const size_t q = f.fromB[k] ? xz.size() / 2 - 1 - p : p;
					const float rx = xz[2 * q] - nx, rz = xz[2 * q + 1] - nz;
					if (const float off = rx * f.nx[k] + rz * f.nz[k]; off < -0.15f || off > 1.0f) // bending into the corner overlaps the fillet
						break;
					straight = rx * f.ux[k] + rz * f.uz[k];
				}
				r = std::min(r, (straight - corner[k]) * tanHalf);
			}
			if (r < 0.5f || corner[0] < 0.0f || corner[1] < 0.0f) // where the edges cross behind the node (a wide road on into a narrow one): no corner
				continue;
			f.r = r;
			for (int k = 0; k < 2; ++k)
				f.tangent[k] = corner[k] + r / tanHalf;
			const float a = (f.half[1] + r) / sine, b = (f.half[0] + r) / sine;
			f.cx = nx + a * f.ux[0] + b * f.ux[1];
			f.cz = nz + a * f.uz[0] + b * f.uz[1];
			s_fillets.push_back(f);
		}
	}
}

// Profiles every edge (on the pool) and indexes the segments by cell. After the DEM, before the bounds.
static void buildRoads()
{
	if (s_roads.edges.empty())
		return;
	smoothRoads();
	s_shapes.assign(s_roads.edges.size(), {});
	auto profiles = [](const std::vector<float>* nodeH) {
		for (size_t first = 0; first < s_roads.edges.size(); first += 256)
			worldPoolPush(0, [first, nodeH] {
				for (size_t k = first; k < std::min(first + 256, s_roads.edges.size()); ++k) {
					const RoadEdge& edge = s_roads.edges[k];
					const float pins[2] = {nodeH ? (*nodeH)[size_t(edge.a)] : 0.0f, nodeH ? (*nodeH)[size_t(edge.b)] : 0.0f};
					buildShape(edge, s_roads.ways[size_t(edge.way)], nodeH ? pins : nullptr, s_shapes[k]);
				}
			});
		worldPoolDrain();
	};
	// Free profiles first; a junction's height is then the mean of its edges' ends, and every edge is
	// profiled again pinned to those.
	profiles(nullptr);
	// A bridge's own ends don't count where a road on the ground meets it (they're the valley's low-passed DEM).
	std::vector<float> nodeH(s_roads.nodes.size() / 2, 0.0f), count(nodeH.size(), 0.0f), deckH(nodeH.size(), 0.0f), decks(nodeH.size(), 0.0f);
	for (size_t k = 0; k < s_roads.edges.size(); ++k) {
		const RoadEdge& edge = s_roads.edges[k];
		const bool bridge = s_roads.ways[size_t(edge.way)].bridge;
		(bridge ? deckH : nodeH)[size_t(edge.a)] += s_shapes[k].h.front();
		(bridge ? deckH : nodeH)[size_t(edge.b)] += s_shapes[k].h.back();
		(bridge ? decks : count)[size_t(edge.a)] += 1.0f;
		(bridge ? decks : count)[size_t(edge.b)] += 1.0f;
	}
	s_junction.assign(nodeH.size(), false);
	for (size_t i = 0; i < nodeH.size(); ++i) {
		nodeH[i] = count[i] > 0.0f ? nodeH[i] / count[i] : deckH[i] / std::max(decks[i], 1.0f);
		s_junction[i] = count[i] + decks[i] > 2.5f;
	}
	// A node between two spans of one bridge has no ground of its own: it sits on the line between the bridge's
	// ends (Jacobi on the spans weighted by 1 / length, which converges to that).
	std::vector<float> acc(nodeH.size()), weight(nodeH.size());
	for (int round = 0; round < 200; ++round) {
		std::fill(acc.begin(), acc.end(), 0.0f);
		std::fill(weight.begin(), weight.end(), 0.0f);
		for (size_t k = 0; k < s_roads.edges.size(); ++k) {
			const RoadEdge& edge = s_roads.edges[k];
			if (!s_roads.ways[size_t(edge.way)].bridge)
				continue;
			const float w = 1.0f / std::max(s_shapes[k].step * float(s_shapes[k].h.size() - 1), 1.0f);
			acc[size_t(edge.a)] += w * nodeH[size_t(edge.b)], weight[size_t(edge.a)] += w;
			acc[size_t(edge.b)] += w * nodeH[size_t(edge.a)], weight[size_t(edge.b)] += w;
		}
		for (size_t i = 0; i < nodeH.size(); ++i)
			if (count[i] == 0.0f && decks[i] > 1.5f)
				nodeH[i] = acc[i] / weight[i];
	}
	profiles(&nodeH);
	separateGrades(nodeH);
	buildJunctions();

	// Segments, and per kRoadCell cell the ones within reach (CSR: count, then fill).
	s_roadCells = int(s_map.size / kRoadCell);
	const float half = 0.5f * s_map.size;
	auto cell = [&](float v) { return int(std::floor((v + half) / kRoadCell)); };
	std::vector<std::array<int, 4>> span; // cells x0, z0, x1, z1 per segment
	auto spanOf = [&](const RoadSeg& seg) {
		const float reach = seg.half + kBatterMax;
		return std::array<int, 4>{std::max(0, cell(std::min(seg.ax, seg.ax + seg.dx) - reach)), std::max(0, cell(std::min(seg.az, seg.az + seg.dz) - reach)),
			std::min(s_roadCells - 1, cell(std::max(seg.ax, seg.ax + seg.dx) + reach)), std::min(s_roadCells - 1, cell(std::max(seg.az, seg.az + seg.dz) + reach))};
	};
	for (size_t k = 0; k < s_roads.edges.size(); ++k) {
		const RoadEdge& edge = s_roads.edges[k];
		const RoadShape& shape = s_shapes[k];
		const RoadWay& way = s_roads.ways[size_t(edge.way)];
		if (way.tunnel)
			continue; // through the hill: nothing to carve
		float s0 = 0.0f;
		for (size_t i = 0; i + 3 < edge.xz.size(); i += 2) {
			RoadSeg seg{edge.xz[i], edge.xz[i + 1], edge.xz[i + 2] - edge.xz[i], edge.xz[i + 3] - edge.xz[i + 1], 0.0f, s0, 0.0f, 0.0f, 0.0f,
				shape.half, int(k), way.bridge};
			seg.len = std::hypot(seg.dx, seg.dz);
			seg.invLen2 = seg.len > 0.0f ? 1.0f / (seg.len * seg.len) : 0.0f;
			const int a = std::clamp(int(s0 / shape.step), 0, int(shape.h.size()) - 1);
			const int b = std::clamp(int(std::ceil((s0 + seg.len) / shape.step)), a, int(shape.h.size()) - 1);
			seg.lo = *std::min_element(shape.h.begin() + a, shape.h.begin() + b + 1);
			seg.hi = *std::max_element(shape.h.begin() + a, shape.h.begin() + b + 1);
			// roadHeight's range wherever roadSample reads it (its batter bound): along the segment's line past its ends by
			// up to the half width + 2 m, on past the edge's ends, and an approach's through road.
			const float from = s0 - shape.half - 2.0f, to = s0 + seg.len + shape.half + 2.0f;
			for (const float h : {roadHeight(int(k), from, 0.0f, 0.0f, false), roadHeight(int(k), to, 0.0f, 0.0f, false)})
				seg.lo = std::min(seg.lo, h), seg.hi = std::max(seg.hi, h);
			const int first = std::max(0, int(std::ceil(from / shape.step))), last = std::min(int(shape.h.size()) - 1, int(to / shape.step));
			if (first <= last) {
				seg.lo = std::min(seg.lo, *std::min_element(shape.h.begin() + first, shape.h.begin() + last + 1));
				seg.hi = std::max(seg.hi, *std::max_element(shape.h.begin() + first, shape.h.begin() + last + 1));
			}
			const float length = shape.step * float(shape.h.size() - 1);
			for (const int end : {0, 1})
				if (const int j = shape.join[end]; j >= 0 && (end ? length - to : from) < s_joins[size_t(j)].reach + 12.0f)
					seg.lo = std::min(seg.lo, s_joins[size_t(j)].lo), seg.hi = std::max(seg.hi, s_joins[size_t(j)].hi);
			s0 += seg.len;
			const std::array<int, 4> c = spanOf(seg);
			if (c[0] > c[2] || c[1] > c[3])
				continue; // off the map
			s_segs.push_back(seg);
			span.push_back(c);
		}
	}
	for (size_t i = 0; i < s_fillets.size(); ++i) { // as segments of their own: a point at the arc's centre, reaching the node
		const RoadFillet& f = s_fillets[i];
		RoadSeg seg{f.cx, f.cz, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, FLT_MAX, -FLT_MAX, 0.0f, f.edge[0], false, int(i)};
		for (int k = 0; k < 2; ++k) {
			const RoadShape& e = s_shapes[size_t(f.edge[k])];
			const float length = e.step * float(e.h.size() - 1);
			for (float d = 0.0f; d <= f.tangent[k] + 2.0f; d += 2.0f)
				seg.lo = std::min(seg.lo, roadHeight(f.edge[k], f.fromB[k] ? length - d : d, f.x, f.z)),
				seg.hi = std::max(seg.hi, roadHeight(f.edge[k], f.fromB[k] ? length - d : d, f.x, f.z));
		}
		for (const float d : {std::hypot(f.x - f.cx, f.z - f.cz), std::hypot(f.x + f.tangent[0] * f.ux[0] - f.cx, f.z + f.tangent[0] * f.uz[0] - f.cz)})
			seg.half = std::max(seg.half, d);
		s_segs.push_back(seg);
		span.push_back(spanOf(seg)); // a junction's: on the map
	}
	// Of a segment's box, only the cells it reaches (a long diagonal one's box is mostly out of reach).
	auto reaches = [&](size_t k, int cx, int cz) {
		const RoadSeg& seg = s_segs[k];
		const float px = (float(cx) + 0.5f) * kRoadCell - half - seg.ax, pz = (float(cz) + 0.5f) * kRoadCell - half - seg.az;
		const float t = std::clamp((px * seg.dx + pz * seg.dz) * seg.invLen2, 0.0f, 1.0f);
		const float reach = seg.half + kBatterMax + 0.7072f * kRoadCell;
		return (px - t * seg.dx) * (px - t * seg.dx) + (pz - t * seg.dz) * (pz - t * seg.dz) < reach * reach;
	};
	s_cellFirst.assign(size_t(s_roadCells) * size_t(s_roadCells) + 1, 0);
	for (size_t k = 0; k < span.size(); ++k)
		for (int cz = span[k][1]; cz <= span[k][3]; ++cz)
			for (int cx = span[k][0]; cx <= span[k][2]; ++cx)
				s_cellFirst[size_t(cz) * size_t(s_roadCells) + size_t(cx) + 1] += reaches(k, cx, cz);
	for (size_t i = 1; i < s_cellFirst.size(); ++i)
		s_cellFirst[i] += s_cellFirst[i - 1];
	s_cellSegs.resize(s_cellFirst.back());
	std::vector<uint32_t> fill(s_cellFirst.begin(), s_cellFirst.end() - 1);
	for (size_t k = 0; k < span.size(); ++k)
		for (int cz = span[k][1]; cz <= span[k][3]; ++cz)
			for (int cx = span[k][0]; cx <= span[k][2]; ++cx)
				if (reaches(k, cx, cz))
					s_cellSegs[fill[size_t(cz) * size_t(s_roadCells) + size_t(cx)]++] = uint32_t(k);
	buildBridges();
}

// ---- buildings' ground: each footprint levelled to its base, plus an apron, blended back over a batter ----

static std::vector<Building> s_buildings;
static std::vector<uint32_t> s_buildFirst, s_buildIds; // per kRoadCell cell, the buildings within reach (CSR)
static std::vector<uint32_t> s_buildByZ;                // worldBuildingsByZ
static float s_buildTallest;
constexpr float kApron = 1.0f;     // m of level ground round a building's walls
constexpr float kPadBatter = 10.0f; // m: the widest blend back to the ground

// m from (x, z) to b's wall, negative inside.
static float buildingDistance(const Building& b, float x, float z)
{
	float d2 = FLT_MAX;
	bool in = false;
	const size_t n = b.xz.size() / 2;
	for (size_t i = 0, j = n - 1; i < n; j = i++) {
		const float ax = b.xz[2 * j], az = b.xz[2 * j + 1], bx = b.xz[2 * i], bz = b.xz[2 * i + 1];
		if ((az > z) != (bz > z) && x < ax + (z - az) * (bx - ax) / (bz - az))
			in = !in;
		const float dx = bx - ax, dz = bz - az, px = x - ax, pz = z - az;
		const float t = std::clamp((px * dx + pz * dz) / std::max(dx * dx + dz * dz, 1e-6f), 0.0f, 1.0f);
		d2 = std::min(d2, (px - t * dx) * (px - t * dx) + (pz - t * dz) * (pz - t * dz));
	}
	return in ? -std::sqrt(d2) : std::sqrt(d2);
}

static const uint32_t* buildingCell(float x, float z, uint32_t& n)
{
	const int cx = int(std::floor((x + 0.5f * s_map.size) / kRoadCell)), cz = int(std::floor((z + 0.5f * s_map.size) / kRoadCell));
	n = 0;
	if (s_buildFirst.empty() || cx < 0 || cz < 0 || cx >= s_roadCells || cz >= s_roadCells)
		return nullptr;
	const size_t c = size_t(cz) * size_t(s_roadCells) + size_t(cx);
	n = s_buildFirst[c + 1] - s_buildFirst[c];
	return s_buildIds.data() + s_buildFirst[c];
}

// The pad at (x, z): its weight (1 on the footprint and apron) and height. On a footprint or apron, that building's
// base; on batters, their bases blended by inverse square distance past the apron (the nearest alone stepped the
// ground where two batters met, everywhere in a city), weighted by the strongest.
static float buildingPad(float x, float z, float ground, float& h)
{
	uint32_t n;
	const uint32_t* ids = buildingCell(x, z, n);
	float on = FLT_MAX, w = 0.0f, sum = 0.0f, sumH = 0.0f;
	for (uint32_t k = 0; k < n; ++k) {
		const Building& b = s_buildings[ids[k]];
		const float reach = kApron + kPadBatter;
		if (x < b.minX - reach || x > b.maxX + reach || z < b.minZ - reach || z > b.maxZ + reach)
			continue;
		const float d = buildingDistance(b, x, z);
		if (d <= kApron) {
			if (d < on)
				on = d, h = b.base;
			continue;
		}
		const float batter = std::min(2.0f * std::abs(b.base - ground) + 1.0f, kPadBatter);
		const float wb = 1.0f - smoothstep(kApron, kApron + batter, d);
		if (wb <= 0.0f)
			continue;
		const float k2 = wb / std::max((d - kApron) * (d - kApron), 1e-6f);
		sum += k2, sumH += k2 * b.base, w = std::max(w, wb);
	}
	if (on < FLT_MAX)
		return 1.0f;
	if (sum > 0.0f)
		h = sumH / sum;
	return w;
}

float worldBuildingDistance(float x, float z, float reach)
{
	uint32_t n;
	const uint32_t* ids = buildingCell(x, z, n);
	float best = reach;
	for (uint32_t k = 0; k < n; ++k) {
		const Building& b = s_buildings[ids[k]];
		if (x < b.minX - best || x > b.maxX + best || z < b.minZ - best || z > b.maxZ + best)
			continue;
		best = std::min(best, buildingDistance(b, x, z));
	}
	return best;
}

const std::vector<Building>& worldBuildings()
{
	return s_buildings;
}

const std::vector<uint32_t>& worldBuildingsByZ(float* tallest)
{
	*tallest = s_buildTallest;
	return s_buildByZ;
}

// buildings.bin, next to buildings.json: the buildings as read from it (before the levelling, which follows the
// roads and the ground), the cape's 1.2 M in a fraction of the JSON's 2.6 s. Its header holds the JSON's size and
// mtime, so a regenerated JSON is parsed again and the cache rewritten (to a temp file, renamed, as sky.cpp's
// clouds.bin). Bump the version whenever what it holds changes. Then per building: kind and levels (uint8 each),
// the name's length (uint16), the footprint's float count (uint32), the name, the footprint.
constexpr uint32_t kBuildingsVersion = 2; // 2: levels up to 60, not 4
struct BuildingsHeader
{
	char magic[8] = {'O', 'F', 'F', 'B', 'L', 'D', 'N', 'G'};
	uint32_t version = kBuildingsVersion, pad = 0;
	uint64_t size = 0;
	int64_t mtime = 0;
};

static bool readBuildingsCache(const std::string& path, const BuildingsHeader& want)
{
	FILE* f = std::fopen(path.c_str(), "rb");
	if (!f)
		return false;
	std::vector<char> data;
	BuildingsHeader got;
	bool ok = std::fread(&got, sizeof(got), 1, f) == 1 && std::memcmp(&got, &want, sizeof(got)) == 0 && std::fseek(f, 0, SEEK_END) == 0;
	if (ok) {
		data.resize(size_t(std::ftell(f)) - sizeof(got));
		ok = std::fseek(f, long(sizeof(got)), SEEK_SET) == 0 && std::fread(data.data(), 1, data.size(), f) == data.size();
	}
	std::fclose(f);
	size_t at = 0;
	while (ok && at + 8 <= data.size()) {
		uint8_t kind, levels;
		uint16_t nameLen;
		uint32_t floats;
		std::memcpy(&kind, &data[at], 1), std::memcpy(&levels, &data[at + 1], 1), std::memcpy(&nameLen, &data[at + 2], 2), std::memcpy(&floats, &data[at + 4], 4);
		at += 8;
		if (at + nameLen + size_t(floats) * 4 > data.size())
			break;
		Building b{Building::Kind(kind), levels, std::string(&data[at], nameLen), std::vector<float>(floats), FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX, 0.0f};
		at += nameLen;
		std::memcpy(b.xz.data(), &data[at], size_t(floats) * 4);
		at += size_t(floats) * 4;
		for (size_t i = 0; i + 1 < b.xz.size(); i += 2)
			b.minX = std::min(b.minX, b.xz[i]), b.maxX = std::max(b.maxX, b.xz[i]), b.minZ = std::min(b.minZ, b.xz[i + 1]), b.maxZ = std::max(b.maxZ, b.xz[i + 1]);
		s_buildings.push_back(std::move(b));
	}
	if (ok && at == data.size())
		return true;
	s_buildings.clear(); // stale, short or torn: the JSON
	return false;
}

static void writeBuildingsCache(const std::string& path, const BuildingsHeader& header)
{
	std::vector<char> data(reinterpret_cast<const char*>(&header), reinterpret_cast<const char*>(&header) + sizeof(header));
	for (const Building& b : s_buildings) {
		const uint8_t kind = uint8_t(b.kind), levels = uint8_t(b.levels);
		const uint16_t nameLen = uint16_t(std::min<size_t>(b.name.size(), 65535));
		const uint32_t floats = uint32_t(b.xz.size());
		const size_t at = data.size();
		data.resize(at + 8 + nameLen + size_t(floats) * 4);
		std::memcpy(&data[at], &kind, 1), std::memcpy(&data[at + 1], &levels, 1), std::memcpy(&data[at + 2], &nameLen, 2), std::memcpy(&data[at + 4], &floats, 4);
		std::memcpy(&data[at + 8], b.name.data(), nameLen);
		std::memcpy(&data[at + 8 + nameLen], b.xz.data(), size_t(floats) * 4);
	}
	const std::string temp = path + "." + std::to_string(getpid()); // two games starting at once don't share one
	FILE* f = std::fopen(temp.c_str(), "wb");
	if (!f)
		return;
	bool ok = std::fwrite(data.data(), 1, data.size(), f) == data.size();
	ok = std::fclose(f) == 0 && ok;
	std::error_code renamed;
	ok = ok && (std::filesystem::rename(temp, path, renamed), !renamed); // replaces, on Windows too
	if (!ok)
		std::remove(temp.c_str());
}

// Reads buildings.json (tools/import_buildings.py), from its cache buildings.bin when that's current, levels each
// footprint at the mean of the ground round it (the roads already carved) and indexes them per cell. After the
// roads, before the bounds.
static void loadBuildings(const std::string& path)
{
	std::error_code error;
	BuildingsHeader header;
	header.size = uint64_t(std::filesystem::file_size(path, error));
	if (error)
		return;
	header.mtime = int64_t(std::filesystem::last_write_time(path, error).time_since_epoch().count());
	const std::string cache = path.substr(0, path.size() - 4) + "bin"; // buildings.json -> buildings.bin
	const auto start = std::chrono::steady_clock::now();
	const bool cached = readBuildingsCache(cache, header);
	if (!cached) {
		std::ifstream file(path);
		if (!file)
			return;
		// One building a line, as the importer writes them, parsed a line at a time (the cape's 1.2 M as one Json
		// tree took ~2 GB).
		for (std::string line; std::getline(file, line);) {
			if (line.empty() || line[0] != '[')
				continue;
			const Json j = Json::parse(line); // [kind, levels, name, x0, z0, ...]; the trailing "," or "]}" is ignored
			Building b{Building::Kind(std::clamp(int(j[0].num()), 0, 4)), std::clamp(int(j[1].num(1.0f)), 1, 60), j[2].str(), {}, FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX, 0.0f};
			for (size_t i = 3; i + 1 < j.items.size(); i += 2) {
				const float x = j[i].num(), z = j[i + 1].num();
				b.xz.insert(b.xz.end(), {x, z});
				b.minX = std::min(b.minX, x), b.maxX = std::max(b.maxX, x), b.minZ = std::min(b.minZ, z), b.maxZ = std::max(b.maxZ, z);
			}
			if (b.xz.size() >= 6)
				s_buildings.push_back(std::move(b));
		}
		writeBuildingsCache(cache, header);
	}
	std::erase_if(s_buildings, [](const Building& b) { return std::abs(b.minX) >= 0.5f * s_map.size || std::abs(b.minZ) >= 0.5f * s_map.size; });
	const auto parsed = std::chrono::steady_clock::now();
	for (size_t first = 0; first < s_buildings.size(); first += 512)
		worldPoolPush(0, [first] {
			for (size_t k = first; k < std::min(first + 512, s_buildings.size()); ++k) {
				Building& b = s_buildings[k];
				float sum = 0.0f;
				for (size_t i = 0; i < b.xz.size(); i += 2)
					sum += worldHeight(b.xz[i], b.xz[i + 1], 4.0f);
				b.base = sum / float(b.xz.size() / 2);
				// A wall on a road (a footprint or the road's line a few m out, as on the R407 south of Prince Albert,
				// where a house stood across a lane and launched the truck): dropped below.
				for (size_t i = 0, j = b.xz.size() - 2; i < b.xz.size() && !std::isnan(b.base); j = i, i += 2) {
					const float dx = b.xz[i] - b.xz[j], dz = b.xz[i + 1] - b.xz[j + 1];
					const int steps = std::max(1, int(std::hypot(dx, dz)));
					for (int t = 0; t < steps; ++t)
						if (worldRoad(b.xz[j] + dx * float(t) / float(steps), b.xz[j + 1] + dz * float(t) / float(steps), 1.0f) >= 0.5f) {
							b.base = NAN;
							break;
						}
				}
			}
		});
	worldPoolDrain();
	const auto levelled = std::chrono::steady_clock::now();
	const size_t loaded = s_buildings.size();
	std::erase_if(s_buildings, [](const Building& b) { return std::isnan(b.base); });
	if (loaded != s_buildings.size())
		std::fprintf(stderr, "buildings: %zu of %zu dropped, standing on a road\n", loaded - s_buildings.size(), loaded);
	// Per cell the buildings whose box, grown by the apron and batter, reaches it (CSR: count, then fill).
	const float half = 0.5f * s_map.size, reach = kApron + kPadBatter;
	auto cells = [&](const Building& b, auto&& visit) {
		const int x0 = std::max(0, int((b.minX - reach + half) / kRoadCell)), x1 = std::min(s_roadCells - 1, int((b.maxX + reach + half) / kRoadCell));
		const int z0 = std::max(0, int((b.minZ - reach + half) / kRoadCell)), z1 = std::min(s_roadCells - 1, int((b.maxZ + reach + half) / kRoadCell));
		for (int cz = z0; cz <= z1; ++cz)
			for (int cx = x0; cx <= x1; ++cx)
				visit(size_t(cz) * size_t(s_roadCells) + size_t(cx));
	};
	s_buildFirst.assign(size_t(s_roadCells) * size_t(s_roadCells) + 1, 0);
	for (const Building& b : s_buildings)
		cells(b, [&](size_t c) { ++s_buildFirst[c + 1]; });
	for (size_t i = 1; i < s_buildFirst.size(); ++i)
		s_buildFirst[i] += s_buildFirst[i - 1];
	s_buildIds.resize(s_buildFirst.back());
	std::vector<uint32_t> fill(s_buildFirst.begin(), s_buildFirst.end() - 1);
	for (size_t k = 0; k < s_buildings.size(); ++k)
		cells(s_buildings[k], [&](size_t c) { s_buildIds[fill[c]++] = uint32_t(k); });
	// By minZ, for the minimap (sorted on the first frame it was an 80 ms hitch on the cape).
	std::vector<std::pair<float, uint32_t>> byZ(s_buildings.size());
	s_buildTallest = 0.0f;
	for (size_t k = 0; k < s_buildings.size(); ++k)
		byZ[k] = {s_buildings[k].minZ, uint32_t(k)}, s_buildTallest = std::max(s_buildTallest, s_buildings[k].maxZ - s_buildings[k].minZ);
	std::sort(byZ.begin(), byZ.end());
	s_buildByZ.resize(byZ.size());
	for (size_t k = 0; k < byZ.size(); ++k)
		s_buildByZ[k] = byZ[k].second;
	const auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
	std::fprintf(stderr, "buildings: read %.0f ms%s, levelled %.0f ms, indexed %.0f ms\n", ms(start, parsed), cached ? " (buildings.bin)" : "", ms(parsed, levelled),
		ms(levelled, std::chrono::steady_clock::now()));
}

// ---- road paint (stage 3's gaps): junction mouths, stop and give-way lines, built-up roads ----

namespace
{
	struct RoadPaint // per edge
	{
		float length;      // m along its polyline (RoadPoint::along's)
		float mouth[2];    // m from the a and b nodes to where the junction's other roads begin; < 0: none (no junction, or the through road)
		int stop[2];       // the line across the lanes coming to that mouth: 0 none, 1 stop (solid), 2 give way (dashed)
		bool urban;        // built up along it
	};
}
static std::vector<RoadPaint> s_paint;

// OSM's classes, major to minor; links rank as minor roads (an off-ramp stops where it meets an arterial).
static int roadRank(const RoadWay& way)
{
	static const char* const kClasses[] = {"motorway", "trunk", "primary", "secondary", "tertiary", "unclassified"};
	if (way.highway.ends_with("_link"))
		return 1;
	for (int k = 0; k < 6; ++k)
		if (way.highway == kClasses[k])
			return 7 - k;
	return 1;
}

// After the roads and buildings. Junction mouths: each road that meets another at 30-150 degrees stops its lines where
// the other's surface begins (half / sin + its own half / tan of the angle, at most 2.5 half widths + 5 m, which is also
// the merges' and diverges'), except the through road (one carrying straight on, of the junction's highest class), whose
// lines run on: the minor road's frame takes over its edge line across the mouth. A minor road (lower class, or the stem
// of a T) gets a stop line there, a give-way line into a roundabout; OSM's stop, give_way and traffic_signals controls
// win (signals at the node: every approach). Not at merges (another road within 30 degrees), nor on a oneway leaving.
// Urban: 4 buildings and 30 a km within 50 m of the line (houses on both sides run ~100 a km, farmland a few); never
// freeways or trunk roads, which keep their yellow edges through town. ponytail: per edge (a farmstead on a short edge
// counts as town); OSM's place polygons if that shows.
static void paintRoads()
{
	const auto start = std::chrono::steady_clock::now();
	const Roads& r = s_roads;
	s_paint.assign(r.edges.size(), {});
	std::vector<std::vector<int>> at(r.nodes.size() / 2); // per node: edge * 2 + end
	for (size_t k = 0; k < r.edges.size(); ++k) {
		const RoadEdge& e = r.edges[k];
		RoadPaint& p = s_paint[k];
		p = {0.0f, {-1.0f, -1.0f}, {0, 0}, false};
		for (size_t i = 0; i + 3 < e.xz.size(); i += 2)
			p.length += std::hypot(e.xz[i + 2] - e.xz[i], e.xz[i + 3] - e.xz[i + 1]);
		at[size_t(e.a)].push_back(int(2 * k));
		at[size_t(e.b)].push_back(int(2 * k + 1));
	}
	std::vector<int> control(r.edges.size() * 2, -1); // OSM's control on each end
	std::vector<bool> signals(at.size(), false);      // at the node itself: every approach
	std::vector<bool> giveWay(at.size(), false);      // a give_way at the node: the minor roads' lines dashed
	for (const RoadControl& c : r.controls) {
		if (c.edge < 0 || size_t(c.edge) >= r.edges.size() || c.kind == RoadControl::kMiniRoundabout)
			continue;
		const RoadEdge& e = r.edges[size_t(c.edge)];
		const float dA = std::hypot(c.x - r.nodes[2 * size_t(e.a)], c.z - r.nodes[2 * size_t(e.a) + 1]);
		const float db = std::hypot(c.x - r.nodes[2 * size_t(e.b)], c.z - r.nodes[2 * size_t(e.b) + 1]);
		const int end = db < dA ? 1 : 0, node = end ? e.b : e.a;
		if (std::min(dA, db) < 1.0f) // which approach OSM can't say: the minor roads', as untagged
			(c.kind == RoadControl::kSignals ? signals : giveWay)[size_t(node)] = c.kind != RoadControl::kStop;
		else if (std::min(dA, db) < 40.0f)
			control[size_t(c.edge) * 2 + size_t(end)] = c.kind == RoadControl::kGiveWay ? 2 : 1;
	}
	for (size_t n = 0; n < at.size(); ++n) {
		if (!s_junction[n])
			continue;
		const size_t m = at[n].size();
		std::vector<float> dx(m), dz(m);
		for (size_t i = 0; i < m; ++i) { // the edge's direction away from the node (none on one smoothing left a point)
			const RoadEdge& e = r.edges[size_t(at[n][i] / 2)];
			dx[i] = dz[i] = 0.0f;
			if (e.xz.size() < 4)
				continue;
			const size_t s = at[n][i] & 1 ? e.xz.size() - 2 : 0, t = at[n][i] & 1 ? e.xz.size() - 4 : 2;
			const float len = std::max(std::hypot(e.xz[t] - e.xz[s], e.xz[t + 1] - e.xz[s + 1]), 1e-3f);
			dx[i] = (e.xz[t] - e.xz[s]) / len, dz[i] = (e.xz[t + 1] - e.xz[s + 1]) / len;
		}
		for (size_t i = 0; i < m; ++i) {
			const int k = at[n][i] / 2, end = at[n][i] & 1;
			const RoadWay& way = r.ways[size_t(r.edges[size_t(k)].way)];
			const float half = s_shapes[size_t(k)].half, cap = 2.5f * half + 5.0f;
			if (dx[i] == 0.0f && dz[i] == 0.0f)
				continue;
			int rank = 0, ahead = 0; // the others' highest class, and the one carrying straight on's
			bool merge = false, roundabout = false;
			float mouth = 0.0f;
			for (size_t j = 0; j < m; ++j) {
				if (j == i)
					continue;
				const RoadWay& other = r.ways[size_t(r.edges[size_t(at[n][j] / 2)].way)];
				const float cosine = dx[i] * dx[j] + dz[i] * dz[j], sine = std::sqrt(std::max(1.0f - cosine * cosine, 1e-4f));
				rank = std::max(rank, roadRank(other));
				roundabout |= other.roundabout && !way.roundabout;
				if (dx[j] == 0.0f && dz[j] == 0.0f)
					continue;
				if (cosine < -0.866f)
					ahead = std::max(ahead, roadRank(other));
				else if (cosine > 0.866f)
					merge = true, mouth = cap;
				else
					mouth = std::max(mouth, (s_shapes[size_t(at[n][j] / 2)].half + half * std::abs(cosine)) / sine);
			}
			const int osm = signals[n] ? 1 : control[size_t(at[n][i])];
			if (ahead > 0 && roadRank(way) >= rank && osm < 0)
				continue; // the through road
			RoadPaint& p = s_paint[size_t(k)];
			p.mouth[end] = std::min(mouth > 0.0f ? mouth : cap, cap) + 0.3f;
			const bool leaving = way.oneway && end == 0;
			if (leaving || way.roundabout)
				continue;
			const bool minor = roadRank(way) < rank || (roadRank(way) == rank && ahead == 0);
			p.stop[end] = osm > 0 ? osm : merge ? 0 : roundabout ? 2 : minor ? (giveWay[n] ? 2 : 1) : 0;
		}
	}
	// Built up: buildings counted once per edge (a stamp), their middles within 50 m of the line, looked up every 25 m.
	std::vector<uint32_t> stamp(s_buildings.size(), UINT32_MAX);
	for (size_t k = 0; k < r.edges.size(); ++k) {
		const RoadEdge& e = r.edges[k];
		const std::string& cls = r.ways[size_t(e.way)].highway;
		if (cls.starts_with("motorway") || cls.starts_with("trunk") || s_buildings.empty())
			continue;
		int count = 0;
		for (size_t i = 0; i + 3 < e.xz.size(); i += 2) {
			const float ax = e.xz[i], az = e.xz[i + 1], sx = e.xz[i + 2] - ax, sz = e.xz[i + 3] - az, len2 = std::max(sx * sx + sz * sz, 1e-6f);
			const int steps = int(std::sqrt(len2) / 25.0f) + 1;
			for (int t = 0; t <= steps; ++t) {
				uint32_t nb;
				const uint32_t* ids = buildingCell(ax + sx * float(t) / float(steps), az + sz * float(t) / float(steps), nb);
				for (uint32_t q = 0; q < nb; ++q) {
					const Building& b = s_buildings[ids[q]];
					if (stamp[ids[q]] == uint32_t(k))
						continue;
					const float px = 0.5f * (b.minX + b.maxX) - ax, pz = 0.5f * (b.minZ + b.maxZ) - az;
					const float u = std::clamp((px * sx + pz * sz) / len2, 0.0f, 1.0f);
					if ((px - u * sx) * (px - u * sx) + (pz - u * sz) * (pz - u * sz) < 50.0f * 50.0f)
						stamp[ids[q]] = uint32_t(k), ++count;
				}
			}
		}
		s_paint[k].urban = count >= 4 && float(count) >= 0.03f * s_paint[k].length;
	}
	int lines[3] = {0, 0, 0};
	float urban = 0.0f, total = 0.0f;
	for (const RoadPaint& p : s_paint) {
		++lines[p.stop[0]], ++lines[p.stop[1]];
		urban += p.urban ? p.length : 0.0f, total += p.length;
	}
	if (!s_paint.empty())
		std::fprintf(stderr, "roads: %d stop lines, %d give-way lines; %.0f of %.0f km built up (%.0f ms)\n", lines[1], lines[2], urban / 1000.0f,
			total / 1000.0f, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
}

void worldRoadMarks(RoadPoint& at)
{
	if (at.edge < 0 || size_t(at.edge) >= s_paint.size())
		return;
	const RoadPaint& p = s_paint[size_t(at.edge)];
	at.urban = p.urban;
	// An end without a mouth (the through road, two edges joined, a dead end) from 6 m before its node, the middle of
	// a centre line's gap (fs_terrain's dashes are 3 m in 9 from 0), so the edges either side mirror into one pattern:
	// from the a end, the through road's along jumped by the edge's length at every node it carries on through
	// (fs_terrain drops a triangle's frame where it jumps: no lines and a blurred, stepped edge along the seam).
	const float fromA = at.along - (p.mouth[0] >= 0.0f ? p.mouth[0] : -6.0f), fromB = p.length - at.along - (p.mouth[1] >= 0.0f ? p.mouth[1] : -6.0f);
	at.mouth = std::min(fromA, fromB);
	if (at.mouth < 50.0f)
		at.stop = fromA < fromB ? -p.stop[0] : p.stop[1];
}

// ---- landuse: fields, orchards and the water lines, rasterised once onto an 8 m grid ----

constexpr float kLanduseCell = 8.0f;
constexpr float kWaterReach = 12.0f; // m either side of a water line that counts as by the water
static std::vector<uint8_t> s_landuse;
static std::vector<uint8_t> s_rowAngle; // orchards and vineyards: their rows' angle in 1..255 for 0..pi, 0 elsewhere
static float s_landuseX0, s_landuseZ0;
static int s_landuseW, s_landuseH;

int worldLanduse(float x, float z)
{
	const int i = int(std::floor((x - s_landuseX0) / kLanduseCell)), j = int(std::floor((z - s_landuseZ0) / kLanduseCell));
	return i < 0 || j < 0 || i >= s_landuseW || j >= s_landuseH ? kWild : s_landuse[size_t(j) * size_t(s_landuseW) + size_t(i)];
}

float worldRowAngle(float x, float z)
{
	const int i = int(std::floor((x - s_landuseX0) / kLanduseCell)), j = int(std::floor((z - s_landuseZ0) / kLanduseCell));
	if (s_rowAngle.empty() || i < 0 || j < 0 || i >= s_landuseW || j >= s_landuseH)
		return -1.0f;
	const uint8_t a = s_rowAngle[size_t(j) * size_t(s_landuseW) + size_t(i)];
	return a ? float(a - 1) * 3.14159265f / 254.0f : -1.0f;
}

static void loadLanduse(const std::string& path)
{
	std::ifstream file(path);
	if (!file)
		return;
	std::stringstream text;
	text << file.rdbuf();
	const Json json = Json::parse(text.str());
	float x0 = FLT_MAX, z0 = FLT_MAX, x1 = -FLT_MAX, z1 = -FLT_MAX;
	for (const char* list : {"areas", "water"})
		for (const Json& a : json[list].items)
			for (size_t i = std::strcmp(list, "areas") == 0; i + 1 < a.items.size(); i += 2) {
				x0 = std::min(x0, a[i].num()), x1 = std::max(x1, a[i].num());
				z0 = std::min(z0, a[i + 1].num()), z1 = std::max(z1, a[i + 1].num());
			}
	if (x0 > x1)
		return;
	s_landuseX0 = x0 - 2.0f * kWaterReach, s_landuseZ0 = z0 - 2.0f * kWaterReach;
	s_landuseW = int((x1 - x0 + 4.0f * kWaterReach) / kLanduseCell) + 1, s_landuseH = int((z1 - z0 + 4.0f * kWaterReach) / kLanduseCell) + 1;
	s_landuse.assign(size_t(s_landuseW) * size_t(s_landuseH), kWild);
	// Areas by scanline: each row's crossings with the ring, filled between pairs.
	std::vector<float> cross;
	for (const Json& a : json["areas"].items) {
		const uint8_t kind = uint8_t(std::clamp(int(a[0].num()) + 1, 1, 4));
		const size_t n = (a.items.size() - 1) / 2;
		// Orchards and vineyards are planted in rows along the field: its minimum bounding rectangle's long side
		// (which lies along one of its edges, near enough for a field's few).
		uint8_t angle = 0;
		if (kind >= kOrchard && n >= 3) {
			float best = FLT_MAX;
			for (size_t p = 0, q = n - 1; p < n; q = p++) {
				float ux = a[1 + 2 * p].num() - a[1 + 2 * q].num(), uz = a[2 + 2 * p].num() - a[2 + 2 * q].num();
				const float len = std::hypot(ux, uz);
				if (len < 1.0f)
					continue;
				ux /= len, uz /= len;
				float u0 = FLT_MAX, u1 = -FLT_MAX, v0 = FLT_MAX, v1 = -FLT_MAX;
				for (size_t r = 0; r < n; ++r) {
					const float x = a[1 + 2 * r].num(), z = a[2 + 2 * r].num(), u = x * ux + z * uz, v = z * ux - x * uz;
					u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v);
				}
				if ((u1 - u0) * (v1 - v0) < best) {
					best = (u1 - u0) * (v1 - v0);
					float radians = std::atan2(uz, ux) + (u1 - u0 < v1 - v0 ? 1.5707963f : 0.0f);
					radians = std::fmod(radians + 6.2831853f, 3.14159265f);
					angle = uint8_t(1 + std::lround(radians / 3.14159265f * 254.0f) % 255);
				}
			}
			if (s_rowAngle.empty())
				s_rowAngle.assign(s_landuse.size(), 0);
		}
		for (int j = 0; j < s_landuseH; ++j) {
			const float z = s_landuseZ0 + (float(j) + 0.5f) * kLanduseCell;
			cross.clear();
			for (size_t p = 0, q = n - 1; p < n; q = p++) {
				const float ax = a[1 + 2 * q].num(), az = a[2 + 2 * q].num(), bx = a[1 + 2 * p].num(), bz = a[2 + 2 * p].num();
				if ((az > z) != (bz > z))
					cross.push_back(ax + (z - az) * (bx - ax) / (bz - az));
			}
			std::sort(cross.begin(), cross.end());
			for (size_t k = 0; k + 1 < cross.size(); k += 2)
				for (int i = std::max(0, int((cross[k] - s_landuseX0) / kLanduseCell)); i < std::min(s_landuseW, int((cross[k + 1] - s_landuseX0) / kLanduseCell) + 1); ++i) {
					s_landuse[size_t(j) * size_t(s_landuseW) + size_t(i)] = kind;
					if (!s_rowAngle.empty())
						s_rowAngle[size_t(j) * size_t(s_landuseW) + size_t(i)] = angle;
				}
		}
	}
	// Water lines: every cell within reach of a segment.
	for (const Json& w : json["water"].items)
		for (size_t p = 0; p + 3 < w.items.size(); p += 2) {
			const float ax = w[p].num(), az = w[p + 1].num(), dx = w[p + 2].num() - ax, dz = w[p + 3].num() - az;
			const int i0 = std::max(0, int((std::min(ax, ax + dx) - kWaterReach - s_landuseX0) / kLanduseCell));
			const int i1 = std::min(s_landuseW - 1, int((std::max(ax, ax + dx) + kWaterReach - s_landuseX0) / kLanduseCell));
			const int j0 = std::max(0, int((std::min(az, az + dz) - kWaterReach - s_landuseZ0) / kLanduseCell));
			const int j1 = std::min(s_landuseH - 1, int((std::max(az, az + dz) + kWaterReach - s_landuseZ0) / kLanduseCell));
			for (int j = j0; j <= j1; ++j)
				for (int i = i0; i <= i1; ++i) {
					const float px = s_landuseX0 + (float(i) + 0.5f) * kLanduseCell - ax, pz = s_landuseZ0 + (float(j) + 0.5f) * kLanduseCell - az;
					const float t = std::clamp((px * dx + pz * dz) / std::max(dx * dx + dz * dz, 1e-6f), 0.0f, 1.0f);
					if (std::hypot(px - t * dx, pz - t * dz) < kWaterReach)
						s_landuse[size_t(j) * size_t(s_landuseW) + size_t(i)] |= kNearWater;
				}
		}
}

// ---- inland water (NOTES.md, Inland water): water.json's lakes and rivers (tools/import_water.py), each at its own level ----
// A lake's level is the low tenth of the ground round its shore; a river's runs down its course a little under the lowest
// ground so far. worldHeight shapes the ground by the signed distance from the shore (negative in the water): a bed sloping
// to a floor, the bank cut back above the water, and a lip where the ground outside falls away (a dam's wall). Lakes'
// distances are sampled every kWaterNode m in per-leaf tiles (a tile deep in a big one is a single value); rivers' are their
// segments', indexed per leaf.

constexpr float kWaterNode = 4.0f;                           // m between a lake tile's samples
constexpr int kWaterNodes = int(kLeafSize / kWaterNode) + 1; // a tile's side, its edges repeating its neighbours'
constexpr int kTileNodes = kWaterNodes * kWaterNodes;
constexpr float kBankReach = 16.0f; // m outside the water the ground is shaped
constexpr float kBedReach = 40.0f;  // m inside it the distance is kept (the beds reach their floors well before)
constexpr float kWaterEdge = 2.0f;  // m past the shore the surface is drawn (under the bank's lip)
constexpr float kLakeSlope = 0.15f, kRiverSlope = 0.4f; // a bed's fall, m a m in from the shore
namespace
{
	struct Lake
	{
		float level, depth; // its surface, and its floor that far under it
	};
	struct RiverSeg
	{
		float ax, az, bx, bz, la, lb; // ends and the levels there: the water's, a dry bed's own
		float half, depth;            // m: half its width; its floor under the level, 0 dry
		int river;
	};
	struct LakeNode // 4 bytes: the cape's lakes take 6.8 M of them
	{
		int16_t cm = int16_t(kBankReach * 100.0f); // m from the shore, in cm
		uint16_t id = 0xffff;                       // its lake, 0xffff none
		float d() const { return float(cm) * 0.01f; }
		int lake() const { return id == 0xffff ? -1 : int(id); }
	};
	struct WaterSample
	{
		float d = FLT_MAX; // m from the shore, negative in the water
		float level = 0.0f, depth = 0.0f, slope = 0.0f;
		bool lake = false;
		float keep = 6.0f; // m the ground may stand over the water and still be cut down to it (fading out to twice that)
	};
}
static std::vector<Lake> s_lakes;
static std::vector<int32_t> s_lakeTile;   // per leaf: -1 no lake near, >= 0 its tile of nodes, <= -2 all deep in lake -2 - k
static std::vector<LakeNode> s_lakeNodes; // kTileNodes a tile
static std::vector<RiverSeg> s_riverSegs; // each river's in order
static std::vector<uint32_t> s_riverFirst, s_riverIds; // per leaf, the river segments within reach (CSR)

static WaterSample lakeSample(float x, float z, size_t& tile)
{
	WaterSample w;
	const int n = int(s_map.size / kLeafSize);
	const float fx = (x + 0.5f * s_map.size) / kLeafSize, fz = (z + 0.5f * s_map.size) / kLeafSize;
	const int tx = int(std::floor(fx)), tz = int(std::floor(fz));
	tile = SIZE_MAX;
	if (s_lakeTile.empty() || tx < 0 || tz < 0 || tx >= n || tz >= n)
		return w;
	tile = size_t(tz) * size_t(n) + size_t(tx);
	if (const int32_t k = s_lakeTile[tile]; k <= -2) {
		const Lake& l = s_lakes[size_t(-2 - k)];
		w = {-kBedReach, l.level, l.depth, kLakeSlope, true};
	} else if (k >= 0) {
		const float u = (fx - float(tx)) * float(kWaterNodes - 1), v = (fz - float(tz)) * float(kWaterNodes - 1);
		const int i = std::min(int(u), kWaterNodes - 2), j = std::min(int(v), kWaterNodes - 2);
		const LakeNode* p = &s_lakeNodes[size_t(k) * kTileNodes + size_t(j) * kWaterNodes + size_t(i)];
		const LakeNode* c[4] = {p, p + 1, p + kWaterNodes, p + kWaterNodes + 1};
		const float a = u - float(i), b = v - float(j);
		const float d = (c[0]->d() * (1.0f - a) + c[1]->d() * a) * (1.0f - b) + (c[2]->d() * (1.0f - a) + c[3]->d() * a) * b;
		const LakeNode* most = nullptr; // the lake of the corner most in one
		for (const LakeNode* q : c)
			if (q->lake() >= 0 && (!most || q->cm < most->cm))
				most = q;
		if (most)
			w = {d, s_lakes[size_t(most->lake())].level, s_lakes[size_t(most->lake())].depth, kLakeSlope, true};
	}
	return w;
}

// The water nearest (most inside) at (x, z): a lake's or a river's.
static WaterSample waterSample(float x, float z)
{
	size_t t;
	WaterSample w = lakeSample(x, z, t);
	if (t == SIZE_MAX || s_riverFirst.empty())
		return w;
	for (uint32_t e = s_riverFirst[t]; e < s_riverFirst[t + 1]; ++e) {
		const RiverSeg& s = s_riverSegs[s_riverIds[e]];
		const float dx = s.bx - s.ax, dz = s.bz - s.az, px = x - s.ax, pz = z - s.az;
		const float along = std::clamp((px * dx + pz * dz) / std::max(dx * dx + dz * dz, 1e-6f), 0.0f, 1.0f);
		const float d = std::hypot(px - along * dx, pz - along * dz) - s.half;
		if (d < w.d)
			w = {d, s.la + along * (s.lb - s.la), s.depth, kRiverSlope, false, 12.0f};
	}
	return w;
}

// The ground h shaped by the water w: down to the bank's line (1:1 above the water, the bed's slope under it, to the floor),
// the cut fading out where the ground stands 6-12 m over a lake, 12-24 m over a river (the 32 m DEM's valley floors are
// higher than the river in a gorge: a slot is cut; where OSM's line runs up a valley side it isn't, and the water's hidden);
// outside, at least a lip 0.3 m over the water, falling away 1:2 past 2 m.
static float waterCarve(const WaterSample& w, float h)
{
	const float bank = std::max(w.level + (w.d < 0.0f ? w.slope * w.d : w.d), w.level - w.depth);
	if (h > bank)
		h -= (h - bank) * (1.0f - smoothstep(w.keep, 2.0f * w.keep, h - w.level));
	if (w.d > 0.0f)
		h = std::max(h, w.level + std::min(w.d, 0.3f) - 0.5f * std::max(w.d - 2.0f, 0.0f));
	return h;
}

float waterLevelAt(float x, float z)
{
	const float sea = s_map.sea ? s_map.seaLevel : -FLT_MAX;
	const WaterSample w = waterSample(x, z);
	return w.d < kWaterEdge && w.depth > 0.0f ? std::max(sea, w.level) : sea;
}

static void loadWater(const std::string& path)
{
	std::ifstream file(path);
	if (!file)
		return;
	std::stringstream text;
	text << file.rdbuf();
	const auto start = std::chrono::steady_clock::now();
	const Json json = Json::parse(text.str());
	const int n = int(s_map.size / kLeafSize), nodes = n * (kWaterNodes - 1) + 1; // the map's lattice of lake nodes
	const float half = 0.5f * s_map.size;
	s_lakeTile.assign(size_t(n) * size_t(n), -1);
	int climbs = 0;
	std::vector<float> shore, dist, cross;
	std::vector<uint8_t> inside;
	for (const Json& body : json["lakes"].items) {
		if (s_lakes.size() == 0xffff)
			break; // ponytail: LakeNode's 16-bit ids; a wider id if a map has more
		// Its level: the low tenth of the ground every 4 m round its rings (a dam's wall and the 32 m DEM's slopes into the
		// valley put the rest higher). Not a lake if half its shore stands 10 m over that (OSM's water on a slope).
		shore.clear();
		float x0 = FLT_MAX, z0 = FLT_MAX, x1 = -FLT_MAX, z1 = -FLT_MAX;
		for (const Json& ring : body.items)
			for (size_t p = 0; p + 3 < ring.items.size(); p += 2) {
				const float ax = ring[p].num(), az = ring[p + 1].num(), bx = ring[p + 2].num(), bz = ring[p + 3].num();
				const int steps = std::max(1, int(std::hypot(bx - ax, bz - az) / kWaterNode));
				for (int s = 0; s < steps; ++s)
					shore.push_back(worldDemHeight(ax + (bx - ax) * float(s) / float(steps), az + (bz - az) * float(s) / float(steps)));
				x0 = std::min(x0, ax), x1 = std::max(x1, ax), z0 = std::min(z0, az), z1 = std::max(z1, az);
			}
		const int i0 = std::max(0, int(std::floor((x0 - kBedReach + half) / kWaterNode))), i1 = std::min(nodes - 1, int(std::ceil((x1 + kBedReach + half) / kWaterNode)));
		const int j0 = std::max(0, int(std::floor((z0 - kBedReach + half) / kWaterNode))), j1 = std::min(nodes - 1, int(std::ceil((z1 + kBedReach + half) / kWaterNode)));
		if (shore.empty() || i0 > i1 || j0 > j1)
			continue; // off the map
		std::sort(shore.begin(), shore.end());
		const float level = shore[shore.size() / 10];
		if (shore[shore.size() / 2] > level + 10.0f) {
			++climbs;
			continue;
		}
		// Its nodes within kBedReach: m to the nearest shore (squared here), signed by even-odd crossings along each row.
		const int w = i1 - i0 + 1, h = j1 - j0 + 1;
		dist.assign(size_t(w) * size_t(h), kBedReach * kBedReach);
		inside.assign(dist.size(), 0);
		for (const Json& ring : body.items)
			for (size_t p = 0; p + 3 < ring.items.size(); p += 2) {
				const float ax = ring[p].num(), az = ring[p + 1].num(), dx = ring[p + 2].num() - ax, dz = ring[p + 3].num() - az;
				const int a0 = std::max(i0, int(std::floor((std::min(ax, ax + dx) - kBedReach + half) / kWaterNode)));
				const int a1 = std::min(i1, int(std::ceil((std::max(ax, ax + dx) + kBedReach + half) / kWaterNode)));
				const int b0 = std::max(j0, int(std::floor((std::min(az, az + dz) - kBedReach + half) / kWaterNode)));
				const int b1 = std::min(j1, int(std::ceil((std::max(az, az + dz) + kBedReach + half) / kWaterNode)));
				for (int j = b0; j <= b1; ++j)
					for (int i = a0; i <= a1; ++i) {
						const float px = float(i) * kWaterNode - half - ax, pz = float(j) * kWaterNode - half - az;
						const float t = std::clamp((px * dx + pz * dz) / std::max(dx * dx + dz * dz, 1e-6f), 0.0f, 1.0f);
						float& to = dist[size_t(j - j0) * size_t(w) + size_t(i - i0)];
						to = std::min(to, (px - t * dx) * (px - t * dx) + (pz - t * dz) * (pz - t * dz));
					}
			}
		for (int j = j0; j <= j1; ++j) {
			const float z = float(j) * kWaterNode - half;
			cross.clear();
			for (const Json& ring : body.items)
				for (size_t p = 0; p + 3 < ring.items.size(); p += 2) {
					const float ax = ring[p].num(), az = ring[p + 1].num(), bx = ring[p + 2].num(), bz = ring[p + 3].num();
					if ((az > z) != (bz > z))
						cross.push_back(ax + (z - az) * (bx - ax) / (bz - az));
				}
			std::sort(cross.begin(), cross.end());
			for (size_t k = 0; k + 1 < cross.size(); k += 2)
				for (int i = std::max(i0, int(std::ceil((cross[k] + half) / kWaterNode))); i <= std::min(i1, int(std::floor((cross[k + 1] + half) / kWaterNode))); ++i)
					inside[size_t(j - j0) * size_t(w) + size_t(i - i0)] = 1;
		}
		// Into each tile holding the node (two to four where it's on their edges), where it's the nearest lake's.
		const int lake = int(s_lakes.size());
		int wet = 0;
		for (int j = j0; j <= j1; ++j)
			for (int i = i0; i <= i1; ++i) {
				const size_t at = size_t(j - j0) * size_t(w) + size_t(i - i0);
				wet += inside[at];
				if (!inside[at] && dist[at] >= kBankReach * kBankReach)
					continue;
				const float d = inside[at] ? -std::sqrt(dist[at]) : std::sqrt(dist[at]);
				for (int tz = j / (kWaterNodes - 1); tz >= 0 && tz >= (j - 1) / (kWaterNodes - 1); --tz)
					for (int tx = i / (kWaterNodes - 1); tx >= 0 && tx >= (i - 1) / (kWaterNodes - 1); --tx) {
						if (tx >= n || tz >= n)
							continue;
						int32_t& k = s_lakeTile[size_t(tz) * size_t(n) + size_t(tx)];
						if (k < 0) {
							k = int32_t(s_lakeNodes.size() / kTileNodes);
							s_lakeNodes.resize(s_lakeNodes.size() + kTileNodes);
						}
						LakeNode& q = s_lakeNodes[size_t(k) * kTileNodes + size_t(j - tz * (kWaterNodes - 1)) * kWaterNodes + size_t(i - tx * (kWaterNodes - 1))];
						if (d < q.d())
							q.cm = int16_t(std::lround(d * 100.0f)), q.id = uint16_t(lake);
					}
			}
		// Deeper the bigger: a farm dam 1.5 m, a 200 m one 5 m, the big reservoirs 10 m.
		s_lakes.push_back({level, std::clamp(0.025f * kWaterNode * std::sqrt(float(wet)), 1.5f, 10.0f)});
	}
	// Tiles deep in one lake as that lake alone.
	std::vector<LakeNode> kept;
	for (int32_t& k : s_lakeTile) {
		if (k < 0)
			continue;
		const LakeNode* p = &s_lakeNodes[size_t(k) * kTileNodes];
		bool deep = true;
		for (int i = 0; i < kTileNodes && deep; ++i)
			deep = p[i].cm <= -int(kBedReach * 100.0f) && p[i].id == p[0].id;
		if (deep)
			k = -2 - p[0].lake();
		else {
			k = int32_t(kept.size() / kTileNodes);
			kept.insert(kept.end(), p, p + kTileNodes);
		}
	}
	s_lakeNodes = std::move(kept);

	// Rivers, highest source first: each one's level the lowest ground along it so far (every 8 m), carried on from where a
	// river above ends at its start; the water 0.5 m under that, a dry bed 0.8 m.
	std::vector<const Json*> rivers;
	for (const Json& r : json["rivers"].items)
		if (r.items.size() >= 6)
			rivers.push_back(&r);
	std::sort(rivers.begin(), rivers.end(), [](const Json* a, const Json* b) {
		return worldDemHeight((*a)[2].num(), (*a)[3].num()) > worldDemHeight((*b)[2].num(), (*b)[3].num());
	});
	std::map<std::pair<long, long>, float> ends; // at a river's last point (dm), its lowest
	auto key = [](float x, float z) { return std::make_pair(std::lround(x * 10.0f), std::lround(z * 10.0f)); };
	for (size_t r = 0; r < rivers.size(); ++r) {
		const Json& river = *rivers[r];
		const float width = std::max(river[0].num(), 2.0f);
		const bool dry = river[1].num() != 0.0f;
		const float depth = dry ? 0.0f : std::clamp(0.1f * width, 0.6f, 2.0f), under = dry ? 0.8f : 0.5f;
		const auto from = ends.find(key(river[2].num(), river[3].num()));
		float low = from == ends.end() ? FLT_MAX : from->second, last = 0.0f;
		for (size_t p = 2; p + 1 < river.items.size(); p += 2) {
			const float bx = river[p].num(), bz = river[p + 1].num();
			if (p > 2) {
				const float ax = river[p - 2].num(), az = river[p - 1].num();
				const int steps = std::max(1, int(std::hypot(bx - ax, bz - az) / 8.0f));
				for (int s = 1; s < steps; ++s)
					low = std::min(low, worldDemHeight(ax + (bx - ax) * float(s) / float(steps), az + (bz - az) * float(s) / float(steps)));
			}
			low = std::min(low, worldDemHeight(bx, bz));
			if (p > 2)
				s_riverSegs.push_back({river[p - 2].num(), river[p - 1].num(), bx, bz, last - under, low - under, 0.5f * width, depth, int(r)});
			last = low;
		}
		const auto end = key(river[river.items.size() - 2].num(), river[river.items.size() - 1].num());
		ends[end] = ends.count(end) ? std::min(ends[end], low) : low;
	}
	// The index: each segment in the leaves its reach's box touches.
	s_riverFirst.assign(size_t(n) * size_t(n) + 1, 0);
	for (int pass = 0; pass < 2; ++pass) {
		for (uint32_t s = 0; s < s_riverSegs.size(); ++s) {
			const RiverSeg& g = s_riverSegs[s];
			const float reach = g.half + kBankReach;
			const int tx0 = std::max(0, int(std::floor((std::min(g.ax, g.bx) - reach + half) / kLeafSize)));
			const int tx1 = std::min(n - 1, int(std::floor((std::max(g.ax, g.bx) + reach + half) / kLeafSize)));
			const int tz0 = std::max(0, int(std::floor((std::min(g.az, g.bz) - reach + half) / kLeafSize)));
			const int tz1 = std::min(n - 1, int(std::floor((std::max(g.az, g.bz) + reach + half) / kLeafSize)));
			for (int tz = tz0; tz <= tz1; ++tz)
				for (int tx = tx0; tx <= tx1; ++tx) {
					const size_t c = size_t(tz) * size_t(n) + size_t(tx);
					if (pass == 0)
						++s_riverFirst[c + 1];
					else
						s_riverIds[s_riverFirst[c]++] = s;
				}
		}
		if (pass == 0) {
			for (size_t c = 1; c < s_riverFirst.size(); ++c)
				s_riverFirst[c] += s_riverFirst[c - 1];
			s_riverIds.resize(s_riverFirst.back());
		} else { // each cell's first moved on to the next's: back one
			for (size_t c = s_riverFirst.size() - 1; c > 0; --c)
				s_riverFirst[c] = s_riverFirst[c - 1];
			s_riverFirst[0] = 0;
		}
	}
	std::fprintf(stderr, "water: %zu lakes (%d on slopes left out) in %zu tiles (%zu nodes), %zu river segments, in %.0f ms\n", s_lakes.size(), climbs,
		size_t(std::count_if(s_lakeTile.begin(), s_lakeTile.end(), [](int32_t k) { return k != -1; })), s_lakeNodes.size(), s_riverSegs.size(),
		std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
}

// The leaf's bounds widened for the beds carved in and the lips raised.
static void waterBounds(size_t leaf, float& lo, float& hi)
{
	auto take = [&](float level, float depth) { lo = std::min(lo, level - depth), hi = std::max(hi, level + 0.3f); };
	if (const int32_t k = s_lakeTile[leaf]; k <= -2)
		take(s_lakes[size_t(-2 - k)].level, s_lakes[size_t(-2 - k)].depth);
	else if (k >= 0)
		for (int i = 0; i < kTileNodes; ++i)
			if (const LakeNode& q = s_lakeNodes[size_t(k) * kTileNodes + size_t(i)]; q.lake() >= 0)
				take(s_lakes[size_t(q.lake())].level, s_lakes[size_t(q.lake())].depth);
	for (uint32_t e = s_riverFirst[leaf]; e < s_riverFirst[leaf + 1]; ++e) {
		const RiverSeg& s = s_riverSegs[s_riverIds[e]];
		take(std::min(s.la, s.lb), s.depth);
		take(std::max(s.la, s.lb), s.depth);
	}
}

void worldWaterQuads(std::vector<float>& xyz)
{
	xyz.clear();
	auto quad = [&](float ax, float az, float ya, float bx, float bz, float yb, float cx, float cz, float yc, float dx, float dz, float yd) {
		xyz.insert(xyz.end(), {ax, ya, az, bx, yb, bz, cx, yc, cz, dx, yd, dz});
	};
	// Lakes: a deep tile whole; else each row of cells within kWaterEdge of a lake, every run of them wholly in it (to a metre
	// out) as one, a cell on its edge with the corners outside sunk 2 m: the shore is where the ground meets the water, never
	// the mesh's edge hanging over ground that falls away (a sand spit, a dam's wall).
	const int n = int(s_map.size / kLeafSize);
	for (size_t t = 0; t < s_lakeTile.size(); ++t) {
		const int32_t k = s_lakeTile[t];
		const float x0 = float(t % size_t(n)) * kLeafSize - 0.5f * s_map.size, z0 = float(t / size_t(n)) * kLeafSize - 0.5f * s_map.size;
		if (k <= -2) {
			const float y = s_lakes[size_t(-2 - k)].level;
			quad(x0, z0, y, x0, z0 + kLeafSize, y, x0 + kLeafSize, z0 + kLeafSize, y, x0 + kLeafSize, z0, y);
			continue;
		}
		if (k < 0)
			continue;
		const LakeNode* p = &s_lakeNodes[size_t(k) * kTileNodes];
		for (int j = 0; j < kWaterNodes - 1; ++j) {
			const float za = z0 + float(j) * kWaterNode, zb = za + kWaterNode;
			int runLake = -1, runStart = 0;
			for (int i = 0; i <= kWaterNodes - 1; ++i) {
				int lake = -1;     // the cell's: its corner most in one, if within the edge
				bool whole = false; // all four corners in it
				const LakeNode* c[4] = {};
				if (i < kWaterNodes - 1) {
					c[0] = p + j * kWaterNodes + i, c[1] = c[0] + 1, c[2] = c[0] + kWaterNodes, c[3] = c[2] + 1;
					const LakeNode* most = nullptr;
					for (const LakeNode* q : c)
						if (q->lake() >= 0 && (!most || q->cm < most->cm))
							most = q;
					if (most && most->d() < kWaterEdge) {
						lake = most->lake(), whole = true;
						for (const LakeNode* q : c)
							whole = whole && q->id == most->id && q->d() < 1.0f;
					}
				}
				if (runLake >= 0 && (!whole || lake != runLake)) {
					const float y = s_lakes[size_t(runLake)].level;
					quad(x0 + float(runStart) * kWaterNode, za, y, x0 + float(runStart) * kWaterNode, zb, y, x0 + float(i) * kWaterNode, zb, y, x0 + float(i) * kWaterNode, za, y);
					runLake = -1;
				}
				if (whole && runLake < 0)
					runLake = lake, runStart = i;
				else if (lake >= 0 && !whole) {
					const float level = s_lakes[size_t(lake)].level, x = x0 + float(i) * kWaterNode;
					float y[4];
					for (int q = 0; q < 4; ++q)
						y[q] = c[q]->lake() == lake && c[q]->d() < 1.0f ? level : level - 2.0f;
					quad(x, za, y[0], x, zb, y[2], x + kWaterNode, zb, y[3], x + kWaterNode, za, y[1]);
				}
			}
		}
	}
	// Flowing rivers: a ribbon kWaterEdge past each bank, mitred at the bends; not where it's under a lake.
	for (size_t s = 0; s < s_riverSegs.size(); ++s) {
		const RiverSeg& g = s_riverSegs[s];
		size_t t;
		if (g.depth <= 0.0f || lakeSample(0.5f * (g.ax + g.bx), 0.5f * (g.az + g.bz), t).d < -g.half - kWaterEdge)
			continue;
		// m to the left at each end: the bend's mitre (from the next or previous segment of the same river), capped at 2x.
		auto side = [&](const RiverSeg* before, const RiverSeg* after, float* out) {
			float ux = after->bx - after->ax, uz = after->bz - after->az, vx = before->bx - before->ax, vz = before->bz - before->az;
			const float lu = std::max(std::hypot(ux, uz), 1e-3f), lv = std::max(std::hypot(vx, vz), 1e-3f);
			ux /= lu, uz /= lu, vx /= lv, vz /= lv;
			float mx = -(uz + vz), mz = ux + vx; // the mean direction turned left
			const float lm = std::max(std::hypot(mx, mz), 1e-3f), cosine = std::max((mx * -uz + mz * ux) / lm, 0.5f);
			out[0] = mx / lm / cosine * (g.half + kWaterEdge), out[1] = mz / lm / cosine * (g.half + kWaterEdge);
		};
		const RiverSeg* prev = s > 0 && s_riverSegs[s - 1].river == g.river ? &s_riverSegs[s - 1] : &g;
		const RiverSeg* next = s + 1 < s_riverSegs.size() && s_riverSegs[s + 1].river == g.river ? &s_riverSegs[s + 1] : &g;
		float a[2], b[2];
		side(prev, &g, a);
		side(&g, next, b);
		quad(g.ax - a[0], g.az - a[1], g.la, g.ax + a[0], g.az + a[1], g.la, g.bx + b[0], g.bz + b[1], g.lb, g.bx - b[0], g.bz - b[1], g.lb);
	}
}

// The two procedural maps.
static float syntheticHeight(float x, float z)
{
	return s_proving ? provingHeight(x, z) : generateHeight(x, z);
}

float worldDemHeight(float x, float z)
{
	return s_map.real ? bicubic(s_dem, x, z) : syntheticHeight(x, z);
}

float worldHeight(float x, float z, float spacing)
{
	if (!s_map.real) { // a proving-style map's river (its water.json) carved in, as below
		const float h = syntheticHeight(x, z);
		const WaterSample w = waterSample(x, z);
		return w.d < kBankReach ? waterCarve(w, h) : h;
	}
	const float ground = bicubic(s_dem, x, z);
	// Rougher where it's steep; valley floors stay drivable at speed.
	const float rough = 0.25f + 0.75f * smoothstep(0.05f, 0.35f, bilinear(s_demSlope, x, z));
	float noise = 0.0f;
	for (uint32_t o = 0; o < sizeof(kOctaves) / sizeof(kOctaves[0]); ++o) {
		const float wavelength = kOctaves[o][0];
		if (wavelength < 2.0f * spacing)
			break;
		noise += rough * kOctaves[o][1] * valueNoise(x / wavelength, z / wavelength, o + 1);
	}
	// Roads: flattened to their profile, faded out on the coarse LODs (64 m on, where the DEM is the detail).
	const RoadSample r = spacing < 64.0f ? roadSample(x, z, spacing, &ground) : RoadSample{};
	// Micro relief at 1 m only (physics, level 0, the scenery on it); the coarser levels geomorph it out
	// with distance. None on the roads, faded in from 2 to 8 m past the edge so the verges stay drivable;
	// stronger on the slopes, gentler on the dead flat (fields, sand flats) and gone on the beach sand.
	if (spacing <= 1.0f && s_map.roughness > 0.0f && r.edge > 2.0f) {
		const float shore = s_map.sea ? smoothstep(3.0f, 8.0f, bilinear(s_dem, x, z) - s_map.seaLevel) : 1.0f;
		const float slope = bilinear(s_demSlope, x, z);
		noise += s_map.roughness * smoothstep(2.0f, 8.0f, r.edge) * shore
			* ((0.8f + 0.4f * smoothstep(0.0f, 0.25f, slope)) * microRelief(x, z, slope) + runnels(x, z, slope));
	}
	float h = ground + noise;
	if (r.w > 0.0f)
		h += r.w * (1.0f - smoothstep(16.0f, 64.0f, spacing)) * (r.h + r.noise * noise - ground - noise);
	if (r.cap < h)
		h += (1.0f - smoothstep(16.0f, 64.0f, spacing)) * (r.cap - h);
	// Buildings: their pads flat, faded out on the coarse LODs like the roads.
	if (spacing < 64.0f && !s_buildFirst.empty()) {
		float pad;
		if (const float w = buildingPad(x, z, ground, pad); w > 0.0f)
			h += w * (1.0f - smoothstep(16.0f, 64.0f, spacing)) * (pad - h);
	}
	// Water: the beds and banks at every LOD (a lake is seen from far off), but not under a road (a ford, a causeway).
	if (const WaterSample w = waterSample(x, z); w.d < kBankReach)
		h += (1.0f - r.w * (1.0f - smoothstep(16.0f, 64.0f, spacing))) * (waterCarve(w, h) - h);
	return h;
}

float worldSlope(float x, float z)
{
	if (s_map.real)
		return bilinear(s_demSlope, x, z);
	const float dx = syntheticHeight(x + 1.0f, z) - syntheticHeight(x - 1.0f, z);
	const float dz = syntheticHeight(x, z + 1.0f) - syntheticHeight(x, z - 1.0f);
	return 0.5f * std::sqrt(dx * dx + dz * dz);
}

float worldRoad(float x, float z, float spacing, Surface* surface, RoadPoint* at)
{
	const RoadSample r = roadSample(x, z, spacing, nullptr);
	if (surface)
		*surface = r.surface;
	if (at) {
		*at = r.at;
		worldRoadMarks(*at);
	}
	return r.cover;
}

float worldRoadHalfWidth(int edge)
{
	return edge >= 0 && size_t(edge) < s_shapes.size() ? s_shapes[size_t(edge)].half : 0.0f;
}

Surface worldSurface(float x, float z, bool roads)
{
	Surface road;
	if (roads && !s_segs.empty() && worldRoad(x, z, 1.0f, &road) >= 0.5f)
		return road;
	const float slope = worldSlope(x, z);
	if (s_proving)
		return provingSurface(x, z);
	if (!s_map.real)
		return generateSurface(x, z, std::atan(slope) * 180.0f / kPi);
	// A lake's bed mud, a river's sand (flowing or dry), to just past the water.
	if (const WaterSample w = waterSample(x, z); w.d < 1.0f)
		return w.lake ? kMud : kSand;
	// ponytail: slope, altitude and curvature only; satellite land cover when it looks wrong.
	// Bare rock on the steep faces and the high plateau edges, scree below them, mud where the
	// gentle ground is hollow (streams and vleis), dirt everywhere else (grass or earth by slope).
	const float altitude = s_demOffset + bilinear(s_dem, x, z);
	// Past ~22 degrees loose scree: bare rock only on the faces past ~40 (rock grips best of all, so steeper had been
	// easier) and Sani's high plateau edges.
	if (slope > 0.84f || (slope > 0.35f && altitude > 2900.0f))
		return kRock;
	if (slope > 0.4f)
		return kScree;
	// Beach and seabed: sand from a few m above the sea down. ponytail: by height only, so a low vlei
	// shore inland is sand too, and rocky shores are sand unless steep; land cover data if it matters.
	if (s_map.sea && altitude < s_demOffset + s_map.seaLevel + 3.0f)
		return kSand;
	// Mud is where water collects: stream lines (D8 flow accumulation, in 32 m cells, so 400 is a
	// ~0.4 km2 catchment) on gentle ground, and bogs on near-flat hollows that have some inflow.
	// Plain "flat and hollow" made whole basins, the summit plateau included, into mud.
	const float flow = bilinear(s_demFlow, x, z);
	if ((flow > 400.0f && slope < 0.25f) || (flow > 50.0f && slope < 0.03f && bilinear(s_demCurve, x, z) > 4.0e-4f))
		return kMud;
	return kDirt;
}

float worldAltitude(float x, float z)
{
	return s_map.real ? s_demOffset + bilinear(s_dem, x, z) : syntheticHeight(x, z);
}

float worldGrassLine(float x, float z)
{
	if (s_map.grassLine > 1e8f)
		return 1.0f;
	return std::clamp((s_map.grassLine + 300.0f - worldAltitude(x, z)) / 300.0f, 0.0f, 1.0f);
}

float worldWetness(float x, float z)
{
	if (!s_map.real)
		return 0.0f;
	// log scale: 1 cell = 0, 30 cells (a trickle) = 0.5, 1000 cells (a stream) = 1; by a mapped water line (a
	// furrow, a stream the 32 m DEM misses) at least 0.75.
	const float wet = std::clamp(std::log(bilinear(s_demFlow, x, z)) / std::log(1000.0f), 0.0f, 1.0f);
	return worldLanduse(x, z) & kNearWater ? std::max(wet, 0.75f) : wet;
}

int worldLevels()
{
	return s_levels;
}

void worldNodeBounds(int level, int ix, int iz, float& lo, float& hi)
{
	const int n = 1 << (s_levels - level);
	const size_t i = size_t(std::clamp(iz, 0, n - 1)) * n + std::clamp(ix, 0, n - 1);
	lo = s_boundsLo[level][i];
	hi = s_boundsHi[level][i];
}

static float s_rangeFactor = 2.0f;

float worldSetRangeFactor(float factor)
{
	return std::exchange(s_rangeFactor, factor);
}

float worldMorphStart()
{
	return 0.55f + 0.5f / s_rangeFactor;
}

float worldNodeRange(int level)
{
	return s_rangeFactor * kLeafSize * float(1 << level);
}

void worldNodeBox(const WorldNode& node, float min[3], float max[3])
{
	const float size = kLeafSize * float(1 << node.level);
	min[0] = -0.5f * s_map.size + float(node.ix) * size;
	min[2] = -0.5f * s_map.size + float(node.iz) * size;
	max[0] = min[0] + size;
	max[2] = min[2] + size;
	worldNodeBounds(node.level, node.ix, node.iz, min[1], max[1]);
}

float worldBoxDistance(const float p[3], const float min[3], const float max[3])
{
	float d2 = 0.0f;
	for (int i = 0; i < 3; ++i) {
		const float d = p[i] < min[i] ? min[i] - p[i] : p[i] > max[i] ? p[i] - max[i] : 0.0f;
		d2 += d * d;
	}
	return std::sqrt(d2);
}

// Frustum planes (a, b, c, d with ax + by + cz + d >= 0 inside) from a column-major view-projection.
void worldFrustumPlanes(const float* m, float planes[6][4])
{
	auto row = [&](int i, float out[4]) {
		for (int c = 0; c < 4; ++c)
			out[c] = m[4 * c + i];
	};
	float r0[4], r1[4], r2[4], r3[4];
	row(0, r0);
	row(1, r1);
	row(2, r2);
	row(3, r3);
	for (int c = 0; c < 4; ++c) {
		planes[0][c] = r3[c] + r0[c];
		planes[1][c] = r3[c] - r0[c];
		planes[2][c] = r3[c] + r1[c];
		planes[3][c] = r3[c] - r1[c];
		planes[4][c] = r3[c] + r2[c]; // near, GL style: a little loose on Metal's 0..1 depth, which is harmless
		planes[5][c] = r3[c] - r2[c];
	}
}

bool worldBoxInFrustum(const float planes[6][4], const float min[3], const float max[3])
{
	for (int p = 0; p < 6; ++p) {
		// The box corner furthest along the plane normal; if even that is outside, the box is.
		const float x = planes[p][0] >= 0.0f ? max[0] : min[0];
		const float y = planes[p][1] >= 0.0f ? max[1] : min[1];
		const float z = planes[p][2] >= 0.0f ? max[2] : min[2];
		if (planes[p][0] * x + planes[p][1] * y + planes[p][2] * z + planes[p][3] < 0.0f)
			return false;
	}
	return true;
}

static void select(const WorldNode& node, const float eye[3], const float (*planes)[4],
	const std::function<bool(const WorldNode&, float)>& resident, std::vector<WorldNode>& out)
{
	float min[3], max[3];
	worldNodeBox(node, min, max);
	if (planes && !worldBoxInFrustum(planes, min, max))
		return;
	if (node.level > 0 && worldBoxDistance(eye, min, max) < worldNodeRange(node.level - 1)) {
		// All four children are asked for even if culled, so a culled one stays resident while its
		// siblings draw and the parent can keep splitting.
		WorldNode children[4];
		bool ready = true;
		for (int i = 0; i < 4; ++i) {
			children[i] = {node.level - 1, 2 * node.ix + (i & 1), 2 * node.iz + (i >> 1)};
			float cmin[3], cmax[3];
			worldNodeBox(children[i], cmin, cmax);
			ready &= resident(children[i], worldBoxDistance(eye, cmin, cmax));
		}
		if (ready) {
			for (const WorldNode& child : children)
				select(child, eye, planes, resident, out);
			return;
		}
	}
	out.push_back(node);
}

void worldSelect(const float eye[3], const float* viewProj,
	const std::function<bool(const WorldNode&, float)>& resident, std::vector<WorldNode>& out)
{
	float planes[6][4];
	if (viewProj)
		worldFrustumPlanes(viewProj, planes);
	select({s_levels, 0, 0}, eye, viewProj ? planes : nullptr, resident, out);
}

static void buildBounds()
{
	const int n0 = 1 << s_levels;
	s_boundsLo.assign(s_levels + 1, {});
	s_boundsHi.assign(s_levels + 1, {});
	s_boundsLo[0].resize(size_t(n0) * n0);
	s_boundsHi[0].resize(size_t(n0) * n0);
	for (int iz = 0; iz < n0; ++iz) {
		for (int ix = 0; ix < n0; ++ix) {
			float lo = 1e9f, hi = -1e9f;
			const float x0 = -0.5f * s_map.size + float(ix) * kLeafSize, z0 = -0.5f * s_map.size + float(iz) * kLeafSize;
			if (s_map.real) {
				// The DEM samples under the leaf plus one ring, which covers the bicubic overshoot.
				const int sx = int(x0 / s_demSpacing + 0.5f * s_demN), sz = int(z0 / s_demSpacing + 0.5f * s_demN);
				const int span = int(kLeafSize / s_demSpacing);
				for (int j = -1; j <= span + 1; ++j)
					for (int i = -1; i <= span + 1; ++i) {
						const float h = dem(s_dem, sx + i, sz + j);
						lo = std::min(lo, h);
						hi = std::max(hi, h);
					}
				for (float cz = 1.0f; cz < kLeafSize; cz += kRoadCell) // and the road profiles carved in (embankments, cuts)
					for (float cx = 1.0f; cx < kLeafSize; cx += kRoadCell) {
						uint32_t n;
						const uint32_t* ids = roadCell(x0 + cx, z0 + cz, n);
						for (uint32_t k = 0; k < n; ++k) {
							lo = std::min(lo, s_segs[ids[k]].lo);
							hi = std::max(hi, s_segs[ids[k]].hi);
						}
					}
				if (!s_lakeTile.empty())
					waterBounds(size_t(iz) * n0 + ix, lo, hi);
			} else {
				for (int j = 0; j <= 16; ++j)
					for (int i = 0; i <= 16; ++i) {
						const float h = syntheticHeight(x0 + float(i) * kLeafSize / 16.0f, z0 + float(j) * kLeafSize / 16.0f);
						lo = std::min(lo, h);
						hi = std::max(hi, h);
					}
				if (!s_lakeTile.empty())
					waterBounds(size_t(iz) * n0 + ix, lo, hi);
			}
			const float margin = kNoiseMargin + (s_map.real ? (1.2f * kMicroMax + kRunnelMax) * s_map.roughness : 0.0f);
			s_boundsLo[0][size_t(iz) * n0 + ix] = lo - margin;
			s_boundsHi[0][size_t(iz) * n0 + ix] = hi + margin;
		}
	}
	for (int level = 1; level <= s_levels; ++level) {
		const int n = 1 << (s_levels - level), c = 2 * n;
		s_boundsLo[level].resize(size_t(n) * n);
		s_boundsHi[level].resize(size_t(n) * n);
		for (int iz = 0; iz < n; ++iz)
			for (int ix = 0; ix < n; ++ix) {
				float lo = 1e9f, hi = -1e9f;
				for (int j = 0; j < 2; ++j)
					for (int i = 0; i < 2; ++i) {
						lo = std::min(lo, s_boundsLo[level - 1][size_t(2 * iz + j) * c + 2 * ix + i]);
						hi = std::max(hi, s_boundsHi[level - 1][size_t(2 * iz + j) * c + 2 * ix + i]);
					}
				s_boundsLo[level][size_t(iz) * n + ix] = lo;
				s_boundsHi[level][size_t(iz) * n + ix] = hi;
			}
	}
}

// MapInfo playEdges from playArea: each box's sides, less the stretches another box covers on the side's outward face
// (a side two boxes share goes; of two collinear sides facing the same way, the earlier box's stays).
static void playEdges()
{
	const std::vector<float>& boxes = s_map.playArea;
	std::vector<std::pair<float, float>> open, left;
	for (size_t b = 0; b + 3 < boxes.size(); b += 4)
		for (int axis = 0; axis < 2; ++axis) // the side's fixed coordinate: 0 a west or east side, 1 south or north
			for (int end = 0; end < 2; ++end) {
				const float c = boxes[b + size_t(axis + 2 * end)];
				open.assign(1, {boxes[b + size_t(1 - axis)], boxes[b + size_t(3 - axis)]});
				for (size_t o = 0; o + 3 < boxes.size(); o += 4) {
					const float olo = boxes[o + size_t(axis)], ohi = boxes[o + size_t(axis + 2)];
					const bool covers = o != b && (end == 0 ? (olo < c || (olo == c && o < b)) && c <= ohi
					                                         : olo <= c && (c < ohi || (c == ohi && o < b)));
					if (!covers)
						continue;
					const float lo = boxes[o + size_t(1 - axis)], hi = boxes[o + size_t(3 - axis)];
					left.clear();
					for (const auto& [a, e] : open) {
						if (a < lo)
							left.emplace_back(a, std::min(e, lo));
						if (e > hi)
							left.emplace_back(std::max(a, hi), e);
					}
					open.swap(left);
				}
				for (const auto& [a, e] : open)
					if (axis == 0)
						s_map.playEdges.insert(s_map.playEdges.end(), {c, a, c, e});
					else
						s_map.playEdges.insert(s_map.playEdges.end(), {a, c, e, c});
			}
}

float worldPlayEdge(float x, float z, float* nx, float* nz)
{
	const std::vector<float>& boxes = s_map.playArea;
	const std::vector<float>& edges = s_map.playEdges;
	bool inside = false;
	for (size_t b = 0; b + 3 < boxes.size(); b += 4)
		inside |= x >= boxes[b] && x <= boxes[b + 2] && z >= boxes[b + 1] && z <= boxes[b + 3];
	float best = FLT_MAX, px = x, pz = z;
	for (size_t e = 0; e + 3 < edges.size(); e += 4) { // axis-aligned, so clamping onto one is its nearest point
		const float ex = std::clamp(x, edges[e], edges[e + 2]), ez = std::clamp(z, edges[e + 1], edges[e + 3]);
		const float d = (ex - x) * (ex - x) + (ez - z) * (ez - z);
		if (d < best)
			best = d, px = ex, pz = ez;
	}
	if (nx)
		*nx = px, *nz = pz;
	return best == FLT_MAX ? FLT_MAX : inside ? std::sqrt(best) : -std::sqrt(best);
}

bool worldLoad(const char* name, const char* mapDir)
{
	worldUnload();
	s_name = name;
	s_map = {};
	s_map.name = s_name.c_str();
	if (s_name == "testground") {
		s_map.size = 512.0f;
		s_levels = 3;
		buildBounds();
		return true;
	}
	const std::string dir = std::string(mapDir ? mapDir : "") + name + "/";
	if (std::ifstream file{dir + "obstacles.json"}) { // a proving-ground style map: "proving", "elk"
		std::stringstream buffer;
		buffer << file.rdbuf();
		const Json json = Json::parse(buffer.str());
		if (json.type != Json::kObject) {
			std::fprintf(stderr, "can't read %sobstacles.json\n", dir.c_str());
			s_map = {};
			return false;
		}
		s_proving = true;
		s_map.size = 8192.0f; // room round the course (the hill, the river) before the edge wall
		s_levels = 7;
		s_map.spawnX = json["spawn"][0].num();
		s_map.spawnZ = json["spawn"][1].num();
		s_map.spawnHeading = json["spawn"][2].num();
		for (int i = 0; i < 4; ++i)
			s_gravel[i] = json["gravel"][i].num();
		static const char* const kSurfaceNames[kSurfaceCount] = {"dirt", "rock", "gravel", "mud", "sand", "tarmac", "scree"};
		for (const Json& j : json["terrain"].items) {
			Feature f;
			f.ditch = j["type"].is("ditch");
			f.hill = j["type"].is("hill");
			f.x = j["pos"][0].num();
			f.z = j["pos"][1].num();
			const float heading = j["heading"].num() * kPi / 180.0f;
			f.fx = std::sin(heading);
			f.fz = std::cos(heading);
			f.length = f.hill ? j["radius"].num(100.0f) : j["length"].num(10.0f);
			f.depth = f.hill ? j["height"].num(20.0f) : j["depth"].num(0.5f);
			f.edge = j["edge"].num(2.0f);
			f.tanSlope = std::tan(j["slope"].num(30.0f) * kPi / 180.0f);
			f.width = f.ditch ? 2.0f * f.depth / f.tanSlope : j["width"].num(5.0f);
			f.surface = kDirt;
			for (int k = 0; k < kSurfaceCount; ++k)
				if (j["surface"].is(kSurfaceNames[k]))
					f.surface = Surface(k);
			s_features.push_back(f);
		}
		// The edge wall, as on a real map without a playArea, so nothing drives off the end of the world.
		const float edge = 0.5f * s_map.size - 100.0f;
		s_map.playArea = {-edge, -edge, edge, edge};
		playEdges();
		loadWater(dir + "water.json"); // none: no water
		buildBounds();
		return true;
	}
	std::ifstream json(dir + "map.json");
	std::ifstream r16(dir + "height.r16", std::ios::binary);
	if (!json || !r16) {
		std::fprintf(stderr, "can't read %smap.json / height.r16\n", dir.c_str());
		s_map = {};
		return false;
	}
	std::stringstream buffer;
	buffer << json.rdbuf();
	const Json meta = Json::parse(buffer.str());
	s_map.real = true;
	s_map.size = meta["size"].num(16384.0f);
	s_demSpacing = meta["spacing"].num(32.0f);
	s_demN = int(meta["samples"].num(513.0f));
	s_demOffset = meta["heightOffset"].num(0.0f);
	const float scale = meta["heightScale"].num(1.0f);
	s_map.spawnHeading = meta["heading"].num(0.0f);
	s_map.lat = meta["lat"].num(s_map.lat);
	s_map.lon = meta["lon"].num(s_map.lon);
	s_map.utcOffset = meta["utcOffset"].num(std::round(s_map.lon / 15.0f));
	s_map.winterRain = meta["rainfall"].is("winter");
	s_map.evenRain = meta["rainfall"].is("even");
	s_map.capePalette = meta["buildingPalette"].is("cape");
	s_map.englandPalette = meta["buildingPalette"].is("england");
	s_map.spawnX = meta["spawn"][0].num(0.0f);
	s_map.spawnZ = meta["spawn"][1].num(0.0f);
	s_map.sea = meta["seaLevel"].type == Json::kNumber;
	s_map.seaLevel = meta["seaLevel"].num(0.0f) - s_demOffset; // altitude to worldHeight's scale
	if (std::ifstream file{dir + "places.json"}) {
		std::stringstream text;
		text << file.rdbuf();
		static constexpr const char* kKinds[] = {"town", "peak", "pass", "cape", "island", "bay", "area", "fuel"};
		for (const Json& p : Json::parse(text.str()).items) {
			Place place{Place::kTown, p["name"].str(), int(p["rank"].num(3.0f)), p["x"].num(), p["z"].num(), int(p["ele"].num())};
			for (int k = 0; k < 8; ++k)
				if (p["kind"].is(kKinds[k]))
					place.kind = Place::Kind(k);
			s_places.push_back(std::move(place));
		}
	}
	s_map.driveLeft = !meta["driveOn"].is("right");
	s_map.altitude = s_demOffset;
	s_map.haze = meta["haze"].num(1.0f);
	if (const Json& rock = meta["rock"]; rock.items.size() == 3)
		for (int c = 0; c < 3; ++c)
			s_map.rock[c] = std::pow(rock[c].num() / 255.0f, 2.2f); // as lighting.sh toLinear
	s_map.rock[3] = meta["strata"].num(0.0f);
	if (const Json& soil = meta["soil"]; soil.items.size() == 3)
		for (int c = 0; c < 3; ++c)
			s_map.soil[c] = std::pow(soil[c].num() / 255.0f, 2.2f);
	s_map.bareGround = std::clamp(meta["bareGround"].num(0.0f), 0.0f, 1.0f);
	s_map.grassLine = meta["grassLine"].num(1e9f);
	s_map.clouds = std::clamp(meta["clouds"].num(0.35f), 0.0f, 2.0f);
	s_map.cloudBase = meta["cloudBase"].num(1500.0f);
	s_map.roughness = std::clamp(meta["roughness"].num(1.0f), 0.0f, 2.0f);
	s_map.buildingRange = std::clamp(meta["buildingRange"].num(7000.0f), 1000.0f, 7000.0f);
	for (const Json& box : meta["playArea"].items)
		for (int k = 0; k < 4; ++k)
			s_map.playArea.push_back(box[k].num());
	if (s_map.playArea.empty()) {
		const float edge = 0.5f * s_map.size - 100.0f;
		s_map.playArea = {-edge, -edge, edge, edge};
	}
	playEdges();
	if (std::ifstream file{dir + "roads.json"}) { // tools/import_roads.py: the format is described there
		std::stringstream text;
		text << file.rdbuf();
		const Json roads = Json::parse(text.str());
		for (const Json& n : roads["nodes"].items)
			s_roads.nodes.insert(s_roads.nodes.end(), {n[0].num(), n[1].num()});
		for (const Json& w : roads["ways"].items) // in wayFields' order
			s_roads.ways.push_back({w[0].str(), w[1].str(), w[2].str(),
				w[3].is("paved") ? RoadWay::kPaved : w[3].is("gravel") ? RoadWay::kGravel : RoadWay::kDirt,
				w[4].num() != 0.0f, w[7].num() != 0.0f, w[8].num() != 0.0f, w[9].num() != 0.0f, int(w[5].num()), int(w[6].num(60.0f)),
				int(w[10].num())});
		const size_t nodes = s_roads.nodes.size() / 2;
		std::vector<int> kept; // the file's edge index to s_roads.edges' (-1: dropped), for the controls
		for (const Json& e : roads["edges"].items) { // [a, b, way, the points between]: the ends are the nodes
			kept.push_back(-1);
			RoadEdge edge{int(e[0].num()), int(e[1].num()), int(e[2].num()), {}, FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX};
			if (size_t(edge.a) >= nodes || size_t(edge.b) >= nodes || size_t(edge.way) >= s_roads.ways.size())
				continue; // the file is ours (and tested): a bad index only drops the edge
			edge.xz = {s_roads.nodes[size_t(edge.a) * 2], s_roads.nodes[size_t(edge.a) * 2 + 1]};
			for (size_t i = 3; i < e.items.size(); ++i)
				edge.xz.push_back(e[i].num());
			edge.xz.insert(edge.xz.end(), {s_roads.nodes[size_t(edge.b) * 2], s_roads.nodes[size_t(edge.b) * 2 + 1]});
			// A zero-length loop, a node to itself (the importer's leftover of a closed way, 7 on Swartberg): nothing to
			// drive, and smoothRoads made it a one-point edge that buildShape read past, so the roads' heights round it
			// (and the ground and buildings levelled on them) came from whatever lay after the buffer, a new value a load.
			float length = 0.0f;
			for (size_t i = 2; i + 1 < edge.xz.size(); i += 2)
				length += std::hypot(edge.xz[i] - edge.xz[i - 2], edge.xz[i + 1] - edge.xz[i - 1]);
			if (edge.a == edge.b && length < 0.01f)
				continue;
			kept.back() = int(s_roads.edges.size());
			s_roads.edges.push_back(std::move(edge));
		}
		for (const Json& c : roads["controls"].items) { // kind indexes RoadControl::Kind, as the tool's CONTROLS
			const int edge = int(c[3].num());
			s_roads.controls.push_back({RoadControl::Kind(std::clamp(int(c[0].num()), 0, 3)), c[1].num(), c[2].num(),
				edge >= 0 && size_t(edge) < kept.size() ? kept[size_t(edge)] : -1});
		}
	}
	s_levels = int(std::lround(std::log2(s_map.size / kLeafSize)));

	std::vector<uint16_t> raw(size_t(s_demN) * s_demN);
	r16.read(reinterpret_cast<char*>(raw.data()), std::streamsize(raw.size() * sizeof(uint16_t)));
	s_dem.resize(raw.size());
	for (size_t i = 0; i < raw.size(); ++i)
		s_dem[i] = float(raw[i]) * scale;
	// Inland pans: GLO-30's ~0 m flats away from the coast, which import_dem.py took for sea and gave a seabed. Only what the
	// open sea reaches from the map's edge stays under it; the rest is lifted to just over it (water.json's vleis carve
	// their own beds and levels).
	if (s_map.sea) {
		std::vector<uint8_t> open(s_dem.size(), 0);
		std::vector<size_t> stack;
		auto reach = [&](int ix, int iz) {
			const size_t i = size_t(iz) * s_demN + ix;
			if (ix >= 0 && iz >= 0 && ix < s_demN && iz < s_demN && !open[i] && s_dem[i] < s_map.seaLevel)
				open[i] = 1, stack.push_back(i);
		};
		for (int k = 0; k < s_demN; ++k)
			reach(k, 0), reach(k, s_demN - 1), reach(0, k), reach(s_demN - 1, k);
		while (!stack.empty()) {
			const int ix = int(stack.back() % size_t(s_demN)), iz = int(stack.back() / size_t(s_demN));
			stack.pop_back();
			reach(ix - 1, iz), reach(ix + 1, iz), reach(ix, iz - 1), reach(ix, iz + 1);
		}
		int lifted = 0;
		for (size_t i = 0; i < s_dem.size(); ++i)
			if (!open[i] && s_dem[i] < s_map.seaLevel) {
				raw[i] = uint16_t(std::lround((s_map.seaLevel + 0.5f) / scale));
				s_dem[i] = float(raw[i]) * scale;
				++lifted;
			}
		std::fprintf(stderr, "sea: %d inland samples under it lifted out\n", lifted);
	}
	// Slope and curvature per sample, for the surface rules and the noise roughness.
	s_demSlope.resize(raw.size());
	s_demCurve.resize(raw.size());
	for (int iz = 0; iz < s_demN; ++iz)
		for (int ix = 0; ix < s_demN; ++ix) {
			const float dx = (dem(s_dem, ix + 1, iz) - dem(s_dem, ix - 1, iz)) / (2.0f * s_demSpacing);
			const float dz = (dem(s_dem, ix, iz + 1) - dem(s_dem, ix, iz - 1)) / (2.0f * s_demSpacing);
			s_demSlope[size_t(iz) * s_demN + ix] = std::sqrt(dx * dx + dz * dz);
			s_demCurve[size_t(iz) * s_demN + ix] = (dem(s_dem, ix + 1, iz) + dem(s_dem, ix - 1, iz) + dem(s_dem, ix, iz + 1)
				+ dem(s_dem, ix, iz - 1) - 4.0f * dem(s_dem, ix, iz)) / (s_demSpacing * s_demSpacing);
		}
	// Flow accumulation: every sample sends its catchment to its steepest lower neighbour, highest
	// samples first, so each sample ends up with the number of cells draining through it.
	s_demFlow.assign(raw.size(), 1.0f);
	// Highest first by a counting sort on the raw samples (a comparison sort of the cape's 4.2M took
	// ~0.3 s of the load). Ties in any order: equal samples never drain into each other.
	std::vector<int> start(65537, 0), order(raw.size());
	for (const uint16_t r : raw)
		++start[65535 - r + 1];
	for (size_t b = 1; b < start.size(); ++b)
		start[b] += start[b - 1];
	for (size_t i = 0; i < raw.size(); ++i)
		order[size_t(start[65535 - raw[i]]++)] = int(i);
	for (const int i : order) {
		const int ix = i % s_demN, iz = i / s_demN;
		int best = -1;
		float steepest = 0.0f;
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx) {
				if ((dx == 0 && dz == 0) || ix + dx < 0 || ix + dx >= s_demN || iz + dz < 0 || iz + dz >= s_demN)
					continue;
				const float drop = (s_dem[size_t(i)] - s_dem[size_t(iz + dz) * s_demN + ix + dx]) / (dx && dz ? 1.41421f : 1.0f);
				if (drop > steepest) {
					steepest = drop;
					best = (iz + dz) * s_demN + ix + dx;
				}
			}
		if (best >= 0)
			s_demFlow[size_t(best)] += s_demFlow[size_t(i)];
	}
	const auto roadsStart = std::chrono::steady_clock::now();
	buildRoads();
	if (!s_segs.empty())
		std::fprintf(stderr, "roads: %zu edges profiled, %zu junction approaches, %zu fillets, %zu segments indexed (%zu cell entries) in %.0f ms\n",
			s_shapes.size(), s_joins.size(), s_fillets.size(), s_segs.size(), s_cellSegs.size(), std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - roadsStart).count());
	const auto buildingsStart = std::chrono::steady_clock::now();
	s_roadCells = int(s_map.size / kRoadCell);
	loadBuildings(dir + "buildings.json");
	loadLanduse(dir + "landuse.json");
	loadWater(dir + "water.json");
	paintRoads();
	if (!s_buildings.empty())
		std::fprintf(stderr, "buildings: %zu levelled and indexed in %.0f ms\n", s_buildings.size(),
			std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - buildingsStart).count());
	buildBounds();
	return true;
}

const MapInfo& worldMap()
{
	return s_map;
}

const std::vector<Place>& worldPlaces()
{
	return s_places;
}

const Roads& worldRoads()
{
	return s_roads;
}

void worldMapImage(int n, uint32_t* abgr, uint32_t (*dirt)(float x, float z, float spacing))
{
	const float px = s_map.size / float(n);
	// Gradients over at least a DEM cell: inside one the bilinear altitude is a flat facet.
	const float e = std::max(px, s_map.real ? s_demSpacing : 0.0f);
	const float contour = s_map.real ? 100.0f : 2.0f; // m between contour lines
	const float sea = s_demOffset + s_map.seaLevel;   // altitude of the water
	auto band = [=](int j0, int j1) {
		for (int j = j0; j < j1; ++j)
			for (int i = 0; i < n; ++i) {
				// Row 0 is north (+Z), column 0 west (+X): north up, west on the left.
				const float x = 0.5f * s_map.size - (float(i) + 0.5f) * px, z = 0.5f * s_map.size - (float(j) + 0.5f) * px;
				const float a = worldAltitude(x, z);
				const WaterSample lake = waterSample(x, z); // a lake or flowing river, as the sea by its bed's depth
				float r, g, b;
				if ((s_map.sea && a < sea) || (lake.d < 0.0f && lake.depth > 0.0f)) { // shallow turquoise to deep blue over 60 m
					const float d = lake.d < 0.0f && lake.depth > 0.0f ? std::min(lake.depth, -lake.slope * lake.d) / 60.0f : std::min((sea - a) / 60.0f, 1.0f);
					r = 70.0f - 55.0f * d, g = 160.0f - 115.0f * d, b = 175.0f - 75.0f * d;
				} else {
					const Surface s = worldSurface(x, z, false); // the roads are drawn over it
					const uint32_t c = dirt && s == kDirt ? dirt(x, z, px) : kSurfaces[s].abgr;
					const float aw = worldAltitude(x + e, z), an = worldAltitude(x, z + e);
					// Lambert from the north-west, 1 on the flat, relief doubled; contours darken a pixel the line crosses.
					const float gx = (aw - worldAltitude(x - e, z)) / e, gz = (an - worldAltitude(x, z - e)) / e;
					float shade = 0.3f + 0.7f * std::clamp((1.0f - (gx + gz) / 1.4f) / std::sqrt(1.0f + gx * gx + gz * gz), 0.2f, 1.4f);
					if (std::floor(a / contour) != std::floor(aw / contour) || std::floor(a / contour) != std::floor(an / contour))
						shade *= 0.8f;
					r = shade * float(c & 0xff), g = shade * float(c >> 8 & 0xff), b = shade * float(c >> 16 & 0xff);
				}
				abgr[size_t(j) * n + i] = 0xff000000u | uint32_t(std::min(b, 255.0f)) << 16 | uint32_t(std::min(g, 255.0f)) << 8
					| uint32_t(std::min(r, 255.0f));
			}
	};
	for (int j = 0; j < n; j += 64)
		worldPoolPush(0, [=] { band(j, std::min(j + 64, n)); });
	worldPoolDrain();
}

// ---- worker pool ----

namespace
{
	struct Job
	{
		int priority;
		uint64_t seq; // FIFO within a priority
		std::function<void()> fn;
		bool operator<(const Job& o) const { return priority > o.priority || (priority == o.priority && seq > o.seq); }
	};
}
static std::mutex s_poolMutex;
static std::condition_variable s_poolWake, s_poolIdle;
static std::vector<Job> s_jobs; // heap, see std::push_heap
static std::vector<std::thread> s_workers;
static int s_busy;
static bool s_poolQuit;
static uint64_t s_jobSeq;

static void worker()
{
	std::unique_lock<std::mutex> lock(s_poolMutex);
	for (;;) {
		s_poolWake.wait(lock, [] { return s_poolQuit || !s_jobs.empty(); });
		if (s_poolQuit)
			return;
		std::pop_heap(s_jobs.begin(), s_jobs.end());
		Job job = std::move(s_jobs.back());
		s_jobs.pop_back();
		++s_busy;
		lock.unlock();
		job.fn();
		lock.lock();
		if (--s_busy == 0 && s_jobs.empty())
			s_poolIdle.notify_all();
	}
}

void worldPoolPush(int priority, std::function<void()> job)
{
	std::lock_guard<std::mutex> lock(s_poolMutex);
	if (s_workers.empty()) {
		// Leave cores for the main thread and the audio.
		const unsigned n = std::clamp(std::thread::hardware_concurrency() - 2u, 1u, 4u);
		for (unsigned i = 0; i < n; ++i)
			s_workers.emplace_back(worker);
	}
	s_jobs.push_back({priority, s_jobSeq++, std::move(job)});
	std::push_heap(s_jobs.begin(), s_jobs.end());
	s_poolWake.notify_one();
}

void worldPoolDrain()
{
	std::unique_lock<std::mutex> lock(s_poolMutex);
	s_poolIdle.wait(lock, [] { return s_jobs.empty() && s_busy == 0; });
}

void worldUnload()
{
	worldPoolDrain();
	{
		std::lock_guard<std::mutex> lock(s_poolMutex);
		s_poolQuit = true;
	}
	s_poolWake.notify_all();
	for (std::thread& t : s_workers)
		t.join();
	s_workers.clear();
	s_poolQuit = false;
	s_map = {};
	s_places.clear();
	s_roads = {};
	s_shapes.clear();
	s_bridges.clear();
	s_junction.clear();
	s_paint.clear();
	s_segs.clear();
	s_joins.clear();
	s_fillets.clear();
	s_cellFirst.clear();
	s_cellSegs.clear();
	s_buildings.clear();
	s_buildFirst.clear();
	s_buildIds.clear();
	s_buildByZ.clear();
	s_landuse.clear();
	s_rowAngle.clear();
	s_landuseW = s_landuseH = 0;
	s_lakes.clear();
	s_lakeTile.clear();
	s_lakeNodes.clear();
	s_riverSegs.clear();
	s_riverFirst.clear();
	s_riverIds.clear();
	s_proving = false;
	s_features.clear();
	s_dem.clear();
	s_demSlope.clear();
	s_demCurve.clear();
	s_demFlow.clear();
	s_boundsLo.clear();
	s_boundsHi.clear();
}
