#pragma once

// Where the game's files are: relative is under the game's root, which is
// the folder holding the executable when an assets folder sits beside it (a packaged build, tools/package.py), else
// the source tree it was built from. The result lives as long as the program.
const char* offroadPath(const char* relative);

// The game's folders and files under that root; the tests define their own, in the source tree.
#ifndef OFFROAD_MAP_DIR
#	define OFFROAD_VEHICLE_DIR offroadPath("vehicles/")
#	define OFFROAD_SETTINGS_FILE offroadPath("params/settings.json")
#	define OFFROAD_MODEL_DIR offroadPath("assets/models/")
#	define OFFROAD_TEXTURE_DIR offroadPath("assets/textures/")
#	define OFFROAD_SCENERY_DIR offroadPath("assets/models/foliage/")
#	define OFFROAD_ANIMAL_DIR offroadPath("assets/animals/")
#	define OFFROAD_MAP_DIR offroadPath("assets/maps/")
#	define OFFROAD_BIOME_FILE offroadPath("assets/scenery/biome.json")
#	define OFFROAD_CLOUD_CACHE offroadPath(".cache/clouds.bin")
#endif
