#include "rut.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

static std::unordered_map<int64_t, RutChunk> s_chunks; // nodes don't move, so rutDirty's pointers hold
static std::vector<RutChunk*> s_dirty;
static int s_generation;

static int64_t key(int cx, int cz)
{
	return (int64_t(cx) << 32) ^ uint32_t(cz);
}

void rutClear()
{
	s_chunks.clear();
	s_dirty.clear();
	++s_generation;
}

int rutGeneration()
{
	return s_generation;
}

// The cell holding (x, z), or null where its chunk doesn't exist. create makes the chunk.
static uint16_t* cellAt(float x, float z, bool create)
{
	const int ix = int(std::floor(x / kRutCell)), iz = int(std::floor(z / kRutCell));
	const int cx = int(std::floor(float(ix) / kRutChunkCells)), cz = int(std::floor(float(iz) / kRutChunkCells));
	auto it = s_chunks.find(key(cx, cz));
	if (it == s_chunks.end()) {
		if (!create)
			return nullptr;
		it = s_chunks.emplace(key(cx, cz), RutChunk{cx, cz, {}, false}).first;
	}
	RutChunk& chunk = it->second;
	if (create && !chunk.dirty) {
		chunk.dirty = true;
		s_dirty.push_back(&chunk);
	}
	return &chunk.depth[(iz - cz * kRutChunkCells) * kRutChunkCells + (ix - cx * kRutChunkCells)];
}

float rutDepth(float x, float z)
{
	const uint16_t* cell = cellAt(x, z, false);
	return cell ? float(*cell) * kRutUnit : 0.0f;
}

float rutDeepen(float x, float z, float depth, float cap)
{
	const uint16_t want = uint16_t(std::max(0.0f, std::ceil(std::min(depth, cap) / kRutUnit - 0.01f))); // up: to nearest stalled a yield's last 4 mm
	const uint16_t* peek = cellAt(x, z, false);
	if (want == 0 || (peek && *peek >= want))
		return 0.0f; // no chunk made, none marked dirty, for a press that changes nothing
	uint16_t* cell = cellAt(x, z, true);
	const uint16_t before = *cell;
	*cell = want;
	return float(want - before) * kRutUnit;
}

std::vector<RutChunk*>& rutDirty()
{
	return s_dirty;
}

const RutChunk* rutChunkAt(int cx, int cz)
{
	const auto it = s_chunks.find(key(cx, cz));
	return it == s_chunks.end() ? nullptr : &it->second;
}

int rutChunkCount()
{
	return int(s_chunks.size());
}

float rutMaxDepth()
{
	uint16_t deepest = 0;
	for (const auto& entry : s_chunks)
		deepest = std::max(deepest, *std::max_element(std::begin(entry.second.depth), std::end(entry.second.depth)));
	return float(deepest) * kRutUnit;
}

void rutCells(float x, float z, float radius, float minDepth, std::vector<float>& out)
{
	out.clear();
	constexpr float kChunk = kRutCell * kRutChunkCells;
	for (const auto& entry : s_chunks) {
		const RutChunk& chunk = entry.second;
		const float x0 = float(chunk.cx) * kChunk, z0 = float(chunk.cz) * kChunk;
		if (x0 > x + radius || x0 + kChunk < x - radius || z0 > z + radius || z0 + kChunk < z - radius)
			continue;
		for (int i = 0; i < kRutChunkCells * kRutChunkCells; ++i) {
			const float d = float(chunk.depth[i]) * kRutUnit;
			if (d <= minDepth)
				continue;
			const float cellX = x0 + (float(i % kRutChunkCells) + 0.5f) * kRutCell;
			const float cellZ = z0 + (float(i / kRutChunkCells) + 0.5f) * kRutCell;
			if (std::hypot(cellX - x, cellZ - z) <= radius) {
				out.push_back(cellX);
				out.push_back(d);
				out.push_back(cellZ);
			}
		}
	}
}
