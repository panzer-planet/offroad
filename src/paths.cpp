#include "paths.h"

#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <system_error>

#ifdef _WIN32
#	define WIN32_LEAN_AND_MEAN
#	include <windows.h>
#elif defined(__APPLE__)
#	include <mach-o/dyld.h>
#endif

namespace fs = std::filesystem;

static fs::path executableDir()
{
#ifdef _WIN32
	wchar_t buffer[MAX_PATH];
	const DWORD n = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
	return n > 0 && n < MAX_PATH ? fs::path(buffer).parent_path() : fs::path();
#elif defined(__APPLE__)
	char buffer[4096];
	uint32_t size = sizeof buffer;
	return _NSGetExecutablePath(buffer, &size) == 0 ? fs::path(buffer).parent_path() : fs::path();
#else
	std::error_code error;
	const fs::path exe = fs::read_symlink("/proc/self/exe", error);
	return error ? fs::path() : exe.parent_path();
#endif
}

static const std::string& root()
{
	static const std::string path = [] {
		std::error_code error;
		const fs::path beside = executableDir();
		if (!beside.empty() && fs::is_directory(beside / "assets", error))
			return (beside / "").generic_string();
		return std::string(OFFROAD_SOURCE_DIR "/");
	}();
	return path;
}

const char* offroadPath(const char* relative)
{
	// A deque, so the strings handed out never move.
	static std::mutex mutex;
	static std::deque<std::string> paths;
	const std::string path = root() + relative;
	std::lock_guard lock(mutex);
	for (const std::string& p : paths)
		if (p == path)
			return p.c_str();
	return paths.emplace_back(path).c_str();
}
