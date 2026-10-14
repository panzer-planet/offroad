// Headless scenery checks (no bgfx): placement is deterministic, LOD choice is monotonic in
// distance and doesn't flap at a threshold; grass clumps are deterministic per cell and only grow
// on gentle dirt.
#include "../src/grass.h"
#include "../src/render.h"
#include "../src/scenery.h"
#include "../src/world.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static int s_failures = 0;

static void check(bool ok, const char* what, float value)
{
	std::printf("%s %-50s %.3f\n", ok ? "PASS" : "FAIL", what, value);
	s_failures += ok ? 0 : 1;
}

// vs_grass's morph at its end: a LOD's blades widened by the width ratio, the dropped ones thinned to nothing.
static TexturedVertex morphed(const TexturedVertex& v, float ratio)
{
	const float len = std::sqrt(v.nz * v.nz + v.nx * v.nx), width = v.u >= 1.0f ? 0.0f : ratio;
	TexturedVertex m = v;
	m.x += v.nz / len * v.v * (width - 1.0f);
	m.z += -v.nx / len * v.v * (width - 1.0f);
	return m;
}

int main()
{
	// Grass LODs: fully morphed, a clump's blades are the next LOD's at their roots and tips (the rows
	// between differ: fewer of them), and the blades it drops have no width.
	{
		const float kRatio[2] = {0.022f / 0.012f, 0.04f / 0.022f};
		float worst = 0.0f;
		int matched = 0, dropped = 0, wide = 0;
		for (int lod = 0; lod < 2; ++lod) {
			std::vector<TexturedVertex> a, b;
			std::vector<uint32_t> ia, ib;
			grassClump(lod, a, ia);
			grassClump(lod + 1, b, ib);
			const int rowsA = lod == 0 ? 3 : 2, rowsB = rowsA - 1, perA = 2 * rowsA + 1, perB = 2 * rowsB + 1;
			for (size_t i = 0; i < a.size(); i += size_t(perA)) {
				const TexturedVertex l = morphed(a[i], kRatio[lod]), r = morphed(a[i + 1], kRatio[lod]), tip = a[i + size_t(perA) - 1];
				if (a[i].u >= 1.0f) {
					++dropped;
					wide += std::abs(l.x - r.x) + std::abs(l.z - r.z) > 1e-6f;
					continue;
				}
				for (size_t j = 0; j < b.size(); j += size_t(perB))
					if (std::abs(std::fmod(b[j].u, 1.0f) - a[i].u) < 1e-6f) { // u + 1: dropped by the LOD after
						const TexturedVertex& bl = b[j];
						const TexturedVertex& br = b[j + 1];
						const TexturedVertex& bt = b[j + size_t(perB) - 1];
						worst = std::max({worst, std::abs(l.x - bl.x), std::abs(l.z - bl.z), std::abs(r.x - br.x), std::abs(r.z - br.z),
							std::abs(tip.x - bt.x), std::abs(tip.y - bt.y), std::abs(tip.z - bt.z)});
						++matched;
					}
			}
		}
		check(matched == 7 + 4 && dropped == 7 + 3 && wide == 0, "grass LODs nest: blades matched / dropped", float(matched));
		check(worst < 1e-5f, "grass LOD morph ends on the next LOD (worst m)", worst);
	}
	for (const char* map : {"sani", "testground", "proving"}) {
		if (!worldLoad(map, OFFROAD_MAP_DIR)) {
			check(false, "map loads", 0.0f);
			continue;
		}
		sceneryInit(nullptr, OFFROAD_BIOME_FILE);
		check(sceneryKinds() >= 1, "biome kinds loaded", float(sceneryKinds()));

		// Grass: the same clumps for a cell every time and after a reload, and only where it may
		// grow. Cells: the Sani tree valley, near the testground's centre, the proving ground's
		// gravel (none) and the dirt beside it.
		{
			const bool proving = std::strcmp(map, "proving") == 0;
			const int cells[2][2] = {{std::strcmp(map, "sani") == 0 ? -968 : 3, std::strcmp(map, "sani") == 0 ? 896 : -2},
				{proving ? 14 : 5, proving ? 0 : 7}};
			std::vector<float> ga(8 * 2000), gb(8 * 2000);
			int clumps = 0, repeat = 1, misplaced = 0, onGravel = 0;
			for (int c = 0; c < 2; ++c) {
				const int na = grassCellInstances(cells[c][0], cells[c][1], ga.data(), int(ga.size()));
				const int nb = grassCellInstances(cells[c][0], cells[c][1], gb.data(), int(gb.size()));
				repeat &= na == nb && std::memcmp(ga.data(), gb.data(), size_t(na) * 8 * sizeof(float)) == 0;
				worldLoad(map, OFFROAD_MAP_DIR);
				const int nr = grassCellInstances(cells[c][0], cells[c][1], gb.data(), int(gb.size()));
				repeat &= na == nr && std::memcmp(ga.data(), gb.data(), size_t(na) * 8 * sizeof(float)) == 0;
				for (int i = 0; i < na; ++i) {
					const float x = ga[size_t(i) * 8], z = ga[size_t(i) * 8 + 2];
					misplaced += worldSurface(x, z) != kDirt || worldSlope(x, z) > 0.55f;
				}
				if (proving && c == 0)
					onGravel = na;
				clumps += na;
			}
			check(repeat && clumps > 0, "grass clumps deterministic per cell (clumps)", float(clumps));
			check(misplaced == 0, "grass only on gentle dirt (misplaced)", float(misplaced));
			if (proving)
				check(onGravel == 0, "no grass on the proving ground's gravel", float(onGravel));
		}

		// Same cell, same instances, every time and after a reload.
		std::vector<float> a(4000), b(4000);
		int total = 0, same = 1;
		for (int k = 0; k < sceneryKinds(); ++k) {
			const int na = sceneryCellInstances(3, -2, k, a.data(), int(a.size()));
			sceneryShutdown();
			worldLoad(map, OFFROAD_MAP_DIR);
			sceneryInit(nullptr, OFFROAD_BIOME_FILE);
			const int nb = sceneryCellInstances(3, -2, k, b.data(), int(b.size()));
			same &= na == nb && std::memcmp(a.data(), b.data(), size_t(na) * 4 * sizeof(float)) == 0;
			total += na;
		}
		check(same && total > 0, "cell placement deterministic across reloads (instances)", float(total));

		// Walking away, the level only ever gets coarser; sitting on a threshold, it never flaps.
		int monotonic = 1, flaps = 0;
		for (int k = 0; k < sceneryKinds(); ++k) {
			int level = sceneryLodFor(k, 1000.0f, -2);
			for (float px = 1000.0f; px > 0.5f; px *= 0.97f) {
				const int next = sceneryLodFor(k, px, level);
				monotonic &= next >= level || next == -1;
				if (level == -1 && next != -1)
					monotonic = 0;
				level = next;
			}
			for (float px = 0.5f; px < 1000.0f; px *= 1.03f) { // and back
				const int next = sceneryLodFor(k, px, level);
				monotonic &= next <= level || level == -1;
				level = next;
			}
			level = sceneryLodFor(k, 60.0f, -2);
			for (int i = 0; i < 200; ++i) { // jitter of +-5 % around a size: inside the hysteresis band
				const int next = sceneryLodFor(k, 60.0f * (1.0f + 0.05f * std::sin(float(i))), level);
				flaps += next != level;
				level = next;
			}
		}
		check(monotonic, "LOD level monotonic with distance", float(monotonic));
		check(flaps == 0, "no LOD flapping within the hysteresis band", float(flaps));
		sceneryShutdown();
		worldUnload();
	}
	std::printf(s_failures ? "%d FAILED\n" : "all passed\n", s_failures);
	return s_failures ? 1 : 0;
}
