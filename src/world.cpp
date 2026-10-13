#include "world.h"
#include "json.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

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
}

// ---- proving: flat compacted gravel plus the terrain features of assets/maps/proving/obstacles.json
// (troughs and V ditches; the concrete and timber obstacles are meshes, see proving.cpp) ----

namespace
{
	struct Feature
	{
		bool ditch;               // else a trough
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

// The two procedural maps.
static float syntheticHeight(float x, float z)
{
	return s_proving ? provingHeight(x, z) : generateHeight(x, z);
}

float worldHeight(float x, float z, float spacing)
{
	if (!s_map.real)
		return syntheticHeight(x, z);
	float h = bicubic(s_dem, x, z);
	// Rougher where it's steep; valley floors stay drivable at speed.
	const float rough = 0.25f + 0.75f * smoothstep(0.05f, 0.35f, bilinear(s_demSlope, x, z));
	for (uint32_t o = 0; o < sizeof(kOctaves) / sizeof(kOctaves[0]); ++o) {
		const float wavelength = kOctaves[o][0];
		if (wavelength < 2.0f * spacing)
			break;
		h += rough * kOctaves[o][1] * valueNoise(x / wavelength, z / wavelength, o + 1);
	}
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

Surface worldSurface(float x, float z)
{
	const float slope = worldSlope(x, z);
	if (s_proving)
		return provingSurface(x, z);
	if (!s_map.real)
		return generateSurface(x, z, std::atan(slope) * 180.0f / kPi);
	// ponytail: slope, altitude and curvature only; satellite land cover when it looks wrong.
	// Bare rock on the steep faces and the high plateau edges, scree below them, mud where the
	// gentle ground is hollow (streams and vleis), dirt everywhere else (grass or earth by slope).
	const float altitude = s_demOffset + bilinear(s_dem, x, z);
	if (slope > 0.6f || (slope > 0.35f && altitude > 2900.0f))
		return kRock;
	if (slope > 0.4f)
		return kGravel;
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

float worldWetness(float x, float z)
{
	if (!s_map.real)
		return 0.0f;
	// log scale: 1 cell = 0, 30 cells (a trickle) = 0.5, 1000 cells (a stream) = 1.
	return std::clamp(std::log(bilinear(s_demFlow, x, z)) / std::log(1000.0f), 0.0f, 1.0f);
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

void worldSetRangeFactor(float factor)
{
	s_rangeFactor = factor;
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
			} else {
				for (int j = 0; j <= 16; ++j)
					for (int i = 0; i <= 16; ++i) {
						const float h = syntheticHeight(x0 + float(i) * kLeafSize / 16.0f, z0 + float(j) * kLeafSize / 16.0f);
						lo = std::min(lo, h);
						hi = std::max(hi, h);
					}
			}
			s_boundsLo[0][size_t(iz) * n0 + ix] = lo - kNoiseMargin;
			s_boundsHi[0][size_t(iz) * n0 + ix] = hi + kNoiseMargin;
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
	if (s_name == "proving") {
		std::ifstream file(dir + "obstacles.json");
		std::stringstream buffer;
		buffer << file.rdbuf();
		const Json json = Json::parse(buffer.str());
		if (json.type != Json::kObject) {
			std::fprintf(stderr, "can't read %sobstacles.json\n", dir.c_str());
			s_map = {};
			return false;
		}
		s_proving = true;
		s_map.size = 512.0f;
		s_levels = 3;
		s_map.spawnX = json["spawn"][0].num();
		s_map.spawnZ = json["spawn"][1].num();
		s_map.spawnHeading = json["spawn"][2].num();
		for (int i = 0; i < 4; ++i)
			s_gravel[i] = json["gravel"][i].num();
		static const char* const kSurfaceNames[kSurfaceCount] = {"dirt", "rock", "gravel", "mud", "sand"};
		for (const Json& j : json["terrain"].items) {
			Feature f;
			f.ditch = j["type"].is("ditch");
			f.x = j["pos"][0].num();
			f.z = j["pos"][1].num();
			const float heading = j["heading"].num() * kPi / 180.0f;
			f.fx = std::sin(heading);
			f.fz = std::cos(heading);
			f.length = j["length"].num(10.0f);
			f.depth = j["depth"].num(0.5f);
			f.edge = j["edge"].num(2.0f);
			f.tanSlope = std::tan(j["slope"].num(30.0f) * kPi / 180.0f);
			f.width = f.ditch ? 2.0f * f.depth / f.tanSlope : j["width"].num(5.0f);
			f.surface = kDirt;
			for (int k = 0; k < kSurfaceCount; ++k)
				if (j["surface"].is(kSurfaceNames[k]))
					f.surface = Surface(k);
			s_features.push_back(f);
		}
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
	s_map.winterRain = meta["rainfall"].is("winter");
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
	if (std::ifstream file{dir + "roads.json"}) { // tools/import_roads.py: the format is described there
		std::stringstream text;
		text << file.rdbuf();
		const Json roads = Json::parse(text.str());
		for (const Json& n : roads["nodes"].items)
			s_roads.nodes.insert(s_roads.nodes.end(), {n[0].num(), n[1].num()});
		for (const Json& w : roads["ways"].items) // in wayFields' order
			s_roads.ways.push_back({w[0].str(), w[1].str(), w[2].str(),
				w[3].is("paved") ? RoadWay::kPaved : w[3].is("gravel") ? RoadWay::kGravel : RoadWay::kDirt,
				w[4].num() != 0.0f, w[7].num() != 0.0f, w[8].num() != 0.0f, w[9].num() != 0.0f, int(w[5].num()), int(w[6].num(60.0f))});
		const size_t nodes = s_roads.nodes.size() / 2;
		for (const Json& e : roads["edges"].items) { // [a, b, way, the points between]: the ends are the nodes
			RoadEdge edge{int(e[0].num()), int(e[1].num()), int(e[2].num()), {}, FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX};
			if (size_t(edge.a) >= nodes || size_t(edge.b) >= nodes || size_t(edge.way) >= s_roads.ways.size())
				continue; // the file is ours (and tested): a bad index only drops the edge
			edge.xz = {s_roads.nodes[size_t(edge.a) * 2], s_roads.nodes[size_t(edge.a) * 2 + 1]};
			for (size_t i = 3; i < e.items.size(); ++i)
				edge.xz.push_back(e[i].num());
			edge.xz.insert(edge.xz.end(), {s_roads.nodes[size_t(edge.b) * 2], s_roads.nodes[size_t(edge.b) * 2 + 1]});
			for (size_t i = 0; i + 1 < edge.xz.size(); i += 2) {
				edge.minX = std::min(edge.minX, edge.xz[i]);
				edge.maxX = std::max(edge.maxX, edge.xz[i]);
				edge.minZ = std::min(edge.minZ, edge.xz[i + 1]);
				edge.maxZ = std::max(edge.maxZ, edge.xz[i + 1]);
			}
			s_roads.edges.push_back(std::move(edge));
		}
		for (const Json& c : roads["controls"].items) // kind indexes RoadControl::Kind, as the tool's CONTROLS
			s_roads.controls.push_back({RoadControl::Kind(std::clamp(int(c[0].num()), 0, 3)), c[1].num(), c[2].num(), int(c[3].num())});
	}
	s_levels = int(std::lround(std::log2(s_map.size / kLeafSize)));

	std::vector<uint16_t> raw(size_t(s_demN) * s_demN);
	r16.read(reinterpret_cast<char*>(raw.data()), std::streamsize(raw.size() * sizeof(uint16_t)));
	s_dem.resize(raw.size());
	for (size_t i = 0; i < raw.size(); ++i)
		s_dem[i] = float(raw[i]) * scale;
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
	std::vector<int> order(raw.size());
	for (size_t i = 0; i < order.size(); ++i)
		order[i] = int(i);
	std::sort(order.begin(), order.end(), [](int a, int b) { return s_dem[size_t(a)] > s_dem[size_t(b)]; });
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
				float r, g, b;
				if (s_map.sea && a < sea) { // shallow turquoise to deep blue over 60 m
					const float d = std::min((sea - a) / 60.0f, 1.0f);
					r = 70.0f - 55.0f * d, g = 160.0f - 115.0f * d, b = 175.0f - 75.0f * d;
				} else {
					const Surface s = worldSurface(x, z);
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
	s_proving = false;
	s_features.clear();
	s_dem.clear();
	s_demSlope.clear();
	s_demCurve.clear();
	s_demFlow.clear();
	s_boundsLo.clear();
	s_boundsHi.clear();
}
