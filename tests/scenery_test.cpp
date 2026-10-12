// Headless scenery checks (no bgfx): placement is deterministic, LOD choice is monotonic in
// distance and doesn't flap at a threshold; grass clumps are deterministic per cell and only grow
// on gentle dirt.
#include "../src/grass.h"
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

int main()
{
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
