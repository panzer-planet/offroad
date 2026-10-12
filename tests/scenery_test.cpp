// Headless scenery checks (no bgfx): placement is deterministic, LOD choice is monotonic in
// distance and doesn't flap at a threshold.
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
	for (const char* map : {"sani", "testground"}) {
		if (!worldLoad(map, OFFROAD_MAP_DIR)) {
			check(false, "map loads", 0.0f);
			continue;
		}
		sceneryInit(nullptr, OFFROAD_BIOME_FILE);
		check(sceneryKinds() >= 3, "biome kinds loaded", float(sceneryKinds()));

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
