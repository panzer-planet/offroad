#include "marlene.h"
#include "audio.h"
#include "marlene_text.h"
#include "paths.h"
#include "photo.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

#ifdef _WIN32
#	define WIN32_LEAN_AND_MEAN
#	define NOMINMAX
#	include <winsock2.h>
#	include <ws2tcpip.h>
#	include <windows.h>
using Socket = SOCKET;
static void closeSocket(Socket s)
{
	closesocket(s);
}
#else
#	include <arpa/inet.h>
#	include <netinet/in.h>
#	include <sys/socket.h>
#	include <sys/time.h>
#	include <unistd.h>
using Socket = int;
constexpr Socket INVALID_SOCKET = -1;
static void closeSocket(Socket s)
{
	close(s);
}
#endif

namespace
{
	constexpr int kPort = 13431;            // lemond's, on 127.0.0.1 only
	constexpr float kNpuTopsNeeded = 40.0f; // Microsoft's Copilot+ bar: under it the NPU isn't used

	MarlenePersona s_persona;
	MarleneModel s_model;       // loaded, empty name until then
	bool s_speaks = false;      // the voice model loaded too
	std::string s_key;          // the API key lemond is started with
	std::string s_status = "marlene: off (no ai/lemonade)";
	std::mutex s_mutex;
	std::condition_variable s_wake;
	std::thread s_thread;
	std::atomic<bool> s_quit{false};
	bool s_ready = false;
	// One request at a time: the photo waiting (or being answered), and the answer.
	bool s_asked = false, s_taken = false, s_done = false;
	PhotoScore s_score;
	std::string s_note, s_info;
	uint64_t s_reference = 0;
#ifdef _WIN32
	HANDLE s_job = nullptr, s_process = nullptr;
#endif

	void setStatus(const std::string& text)
	{
		std::lock_guard<std::mutex> lock(s_mutex);
		s_status = text;
		std::fprintf(stderr, "%s\n", text.c_str());
	}

	// A blocking HTTP/1.1 request to lemond; the body, or empty with status 0 if it couldn't be had.
	std::string http(const char* method, const char* path, const std::string& body, int timeoutMs, int& status)
	{
		status = 0;
		const Socket s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
		if (s == INVALID_SOCKET)
			return {};
#ifdef _WIN32
		const DWORD timeout = DWORD(timeoutMs);
#else
		const timeval timeout{timeoutMs / 1000, (timeoutMs % 1000) * 1000};
#endif
		setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof timeout);
		sockaddr_in address{};
		address.sin_family = AF_INET;
		address.sin_port = htons(uint16_t(kPort));
		inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
		if (connect(s, reinterpret_cast<sockaddr*>(&address), sizeof address) != 0) {
			closeSocket(s);
			return {};
		}
		const std::string request = std::string(method) + " " + path + " HTTP/1.1\r\nHost: 127.0.0.1\r\nAuthorization: Bearer " + s_key
			+ "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
		for (size_t sent = 0; sent < request.size();) {
			const int n = int(send(s, request.data() + sent, int(request.size() - sent), 0));
			if (n <= 0) {
				closeSocket(s);
				return {};
			}
			sent += size_t(n);
		}
		std::string reply;
		char buffer[8192];
		for (int n; (n = int(recv(s, buffer, sizeof buffer, 0))) > 0;)
			reply.append(buffer, size_t(n));
		closeSocket(s);
		const size_t end = reply.find("\r\n\r\n");
		if (reply.compare(0, 9, "HTTP/1.1 ") != 0 || end == std::string::npos)
			return {};
		status = std::atoi(reply.c_str() + 9);
		std::string content = reply.substr(end + 4);
		std::string head = reply.substr(0, end);
		std::transform(head.begin(), head.end(), head.begin(), [](char c) { return char(std::tolower(uint8_t(c))); });
		if (head.find("transfer-encoding: chunked") != std::string::npos) { // sizes in hex, each chunk after a line
			std::string joined;
			for (size_t at = 0;;) {
				const size_t line = content.find("\r\n", at);
				if (line == std::string::npos)
					break;
				const size_t size = std::strtoul(content.c_str() + at, nullptr, 16);
				if (size == 0 || line + 2 + size > content.size())
					break;
				joined += content.substr(line + 2, size);
				at = line + 2 + size + 2;
			}
			content = joined;
		}
		return content;
	}

	// The reply as speech: the voice model's WAV (float or 16-bit, any rate; mono from the first channel), or false.
	bool speak(const std::string& note, std::vector<float>& samples, int& sampleRate)
	{
		int status = 0;
		const std::string wav = http("POST", "/v1/audio/speech", "{\"model\": \"" + marleneEscaped(s_persona.voiceModel) + "\", \"voice\": \""
			+ marleneEscaped(s_persona.voice) + "\", \"response_format\": \"wav\", \"input\": \"" + marleneEscaped(note) + "\"}", 60000, status);
		if (status != 200 || wav.size() < 44 || wav.compare(0, 4, "RIFF") != 0 || wav.compare(8, 4, "WAVE") != 0) {
			std::fprintf(stderr, "marlene: no speech (%d, %zu bytes)\n", status, wav.size());
			return false;
		}
		auto u16 = [&](size_t at) { return uint32_t(uint8_t(wav[at])) | uint32_t(uint8_t(wav[at + 1])) << 8; };
		auto u32 = [&](size_t at) { return u16(at) | u16(at + 2) << 16; };
		uint32_t format = 0, channels = 1, rate = 24000, bits = 16;
		for (size_t at = 12; at + 8 <= wav.size();) {
			const std::string id = wav.substr(at, 4);
			uint32_t size = u32(at + 4);
			if (id == "fmt ") {
				format = u16(at + 8), channels = std::max(u16(at + 10), 1u), rate = u32(at + 12), bits = u16(at + 22);
			} else if (id == "data") {
				if (size == 0xffffffffu || at + 8 + size > wav.size()) // streamed: no size, the rest of the file
					size = uint32_t(wav.size() - at - 8);
				const size_t frame = channels * std::max(bits / 8, 1u);
				samples.assign(size / frame, 0.0f);
				for (size_t i = 0; i < samples.size(); ++i) {
					const char* p = wav.data() + at + 8 + i * frame;
					if (format == 3 && bits == 32)
						std::memcpy(&samples[i], p, 4);
					else if (format == 1 && bits == 16)
						samples[i] = float(int16_t(uint16_t(uint8_t(p[0]) | uint8_t(p[1]) << 8))) / 32768.0f;
				}
				sampleRate = int(rate);
				return !samples.empty();
			}
			at += 8 + size + (size & 1);
		}
		return false;
	}

	// The thread: wait for lemond, find the hardware, load a model (and the voice), then answer one photo at a time.
	void run()
	{
		int status = 0;
		std::string info;
		for (int i = 0; i < 60 && !s_quit; ++i) { // up to a minute for it to listen
			info = http("GET", "/v1/system-info", "", 2000, status);
			if (status == 200)
				break;
			std::this_thread::sleep_for(std::chrono::seconds(1));
		}
		if (status != 200) {
			setStatus("marlene: off (lemond didn't answer)");
			return;
		}
		// The NPU: Lemonade names its family but not its TOPS. XDNA2 (Strix Point, Strix Halo, Krackan) is ~50; XDNA1
		// (Phoenix, Hawk Point) 10-16, and its own models aren't Lemonade's anyway.
		const size_t npuAt = info.find("\"amd_npu\"");
		const std::string npu = npuAt == std::string::npos ? "" : info.substr(npuAt, info.find('}', npuAt) - npuAt);
		const bool npuAvailable = npu.find("\"available\":true") != std::string::npos;
		const float tops = npuAvailable && npu.find("\"family\":\"XDNA2\"") != std::string::npos ? 50.0f : 0.0f;
		const bool useNpu = tops >= kNpuTopsNeeded;
		// The persona's first model that's downloaded (/v1/models lists those: loading another would fetch gigabytes unasked).
		const std::string models = http("GET", "/v1/models", "", 5000, status);
		const MarleneModel* chosen = nullptr;
		for (const MarleneModel& m : s_persona.models)
			if ((!m.npu || useNpu) && models.find("\"" + m.name + "\"") != std::string::npos) {
				chosen = &m;
				break;
			}
		if (!chosen) {
			setStatus(std::string("marlene: off (no model downloaded") + (useNpu ? " for the NPU or GPU)" : " for the GPU or CPU)"));
			return;
		}
		const std::string where = chosen->npu ? "NPU, XDNA2 ~50 TOPS" : useNpu ? "GPU/CPU" : npuAvailable ? "GPU/CPU (NPU under 40 TOPS)" : "GPU/CPU (no NPU)";
		setStatus("marlene: loading " + chosen->name + " on the " + where + " ...");
		const auto loadStart = std::chrono::steady_clock::now();
		http("POST", "/v1/load", "{\"model_name\": \"" + marleneEscaped(chosen->name) + "\"}", 600000, status);
		if (status != 200) {
			setStatus("marlene: off (" + chosen->name + " didn't load: " + std::to_string(status) + ")");
			return;
		}
		// The voice, if its model's downloaded too.
		if (!s_persona.voiceModel.empty() && models.find("\"" + s_persona.voiceModel + "\"") != std::string::npos) {
			http("POST", "/v1/load", "{\"model_name\": \"" + marleneEscaped(s_persona.voiceModel) + "\"}", 300000, status);
			s_speaks = status == 200;
			if (!s_speaks)
				std::fprintf(stderr, "marlene: %s didn't load (%d): no voice\n", s_persona.voiceModel.c_str(), status);
		}
		char took[64];
		std::snprintf(took, sizeof took, s_speaks ? " with a voice (loaded in %.0f s)" : " (loaded in %.0f s)",
			std::chrono::duration<float>(std::chrono::steady_clock::now() - loadStart).count());
		{
			std::lock_guard<std::mutex> lock(s_mutex);
			s_model = *chosen;
			s_ready = true;
			s_status = "marlene: " + s_model.name + " on the " + where + took;
		}
		std::fprintf(stderr, "%s\n", s_status.c_str());

		while (!s_quit) {
			PhotoScore score;
			uint64_t reference;
			{
				std::unique_lock<std::mutex> lock(s_mutex);
				s_wake.wait(lock, [] { return s_quit || (s_asked && !s_taken); });
				if (s_quit)
					break;
				score = s_score, reference = s_reference;
				s_taken = true; // a newer photo clears this and puts its own score here
			}
			// One try, then another under a different reference (another mood, another path) if it fails its checks.
			std::string note, mood, why;
			const auto start = std::chrono::steady_clock::now();
			for (int attempt = 0; attempt < 2 && note.empty() && !s_quit; ++attempt) {
				const uint64_t ref = reference + uint64_t(attempt) * 7919;
				mood = marleneMood(s_persona, ref);
				const std::string body = marleneRequest(s_persona, s_model, score, ref);
				std::fprintf(stderr, "marlene: asking (%s): %s\n", mood.c_str(), marleneBrief(score).c_str());
				const std::string reply = http("POST", "/v1/chat/completions", body, 60000, status);
				const std::string raw = status == 200 ? marleneReplyText(reply) : "";
				note = marleneClean(raw, score.species, s_persona, &why);
				std::fprintf(stderr, "marlene: reply (%d)%s: %s\n", status, note.empty() ? (" rejected, " + why).c_str() : "", raw.c_str());
			}
			const float seconds = std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
			char json[1024];
			std::snprintf(json, sizeof json, "{\"reference\": %llu, \"mood\": \"%s\", \"model\": \"%s\", \"seconds\": %.1f, \"note\": \"%s\"}",
				static_cast<unsigned long long>(reference), mood.c_str(), s_model.name.c_str(), seconds, marleneEscaped(note).c_str());
			// Read aloud: the speech first, then the text and the voice together (the card says it's being looked at until
			// then); without a voice, the text alone.
			std::vector<float> voice;
			int rate = 0;
			const bool speaking = s_speaks && !note.empty() && !s_quit && speak(note, voice, rate);
			std::lock_guard<std::mutex> lock(s_mutex);
			if (s_asked && s_taken && s_reference == reference) { // not overtaken by a newer photo
				s_note = note;
				s_info = json;
				s_done = true;
				if (speaking)
					audioPlayVoice(std::move(voice), rate);
			}
		}
	}
}

void marleneInit()
{
	if (!marlenePersonaLoad(offroadPath("assets/marlene/persona.json"), s_persona) || s_persona.models.empty()) {
		s_status = "marlene: off (no assets/marlene/persona.json)";
		return;
	}
	const std::filesystem::path dir = offroadPath("ai/lemonade/");
#ifdef _WIN32
	const std::filesystem::path exe = dir / "lemond.exe";
	if (!std::filesystem::exists(exe))
		return;
	WSADATA wsa;
	if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
		return;
	std::random_device random;
	s_key = std::to_string(random()) + std::to_string(random());
	_putenv_s("LEMONADE_API_KEY", s_key.c_str()); // the child's, inherited
	// A job object kills lemond with the game, however the game ends.
	s_job = CreateJobObjectW(nullptr, nullptr);
	JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
	limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
	SetInformationJobObject(s_job, JobObjectExtendedLimitInformation, &limits, sizeof limits);
	SECURITY_ATTRIBUTES inherit{sizeof inherit, nullptr, TRUE};
	const HANDLE log = CreateFileW((dir / "lemond-game.log").c_str(), GENERIC_WRITE, FILE_SHARE_READ, &inherit, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
	STARTUPINFOW start{sizeof start};
	start.dwFlags = STARTF_USESTDHANDLES;
	start.hStdOutput = start.hStdError = log;
	PROCESS_INFORMATION process{};
	std::wstring command = L"\"" + exe.wstring() + L"\" ./ --port " + std::to_wstring(kPort);
	if (!CreateProcessW(nullptr, command.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW | CREATE_SUSPENDED, nullptr, dir.wstring().c_str(),
			&start, &process)) {
		CloseHandle(log);
		s_status = "marlene: off (lemond didn't start)";
		return;
	}
	AssignProcessToJobObject(s_job, process.hProcess);
	ResumeThread(process.hThread);
	CloseHandle(process.hThread);
	CloseHandle(log);
	s_process = process.hProcess;
	s_status = "marlene: starting lemond ...";
	s_thread = std::thread(run);
#else
	// ponytail: Windows only so far; elsewhere the canned notes stand.
	(void)dir;
#endif
}

void marleneShutdown()
{
	s_quit = true;
	s_wake.notify_all();
#ifdef _WIN32
	if (s_job)
		CloseHandle(s_job); // kills lemond, which also ends any request the thread is waiting on
	if (s_process)
		CloseHandle(s_process);
	s_job = s_process = nullptr;
#endif
	if (s_thread.joinable())
		s_thread.join();
}

const char* marleneStatus()
{
	static std::string copy;
	std::lock_guard<std::mutex> lock(s_mutex);
	copy = s_status;
	return copy.c_str();
}

const char* marleneWaiting()
{
	return s_persona.waiting.c_str();
}

bool marleneAsk(const PhotoScore& score)
{
	std::lock_guard<std::mutex> lock(s_mutex);
	if (!s_ready)
		return false;
	std::random_device random;
	s_reference = (uint64_t(random()) << 32 | random()) % 1000000000000000ull;
	s_score = score;
	s_asked = true;
	s_taken = s_done = false;
	s_wake.notify_all();
	return true;
}

bool marleneReply(std::string& note, std::string& info)
{
	std::lock_guard<std::mutex> lock(s_mutex);
	if (!s_asked || !s_done)
		return false;
	note = s_note, info = s_info;
	s_asked = s_taken = s_done = false;
	return true;
}
