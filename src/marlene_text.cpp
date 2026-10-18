#include "marlene_text.h"
#include "json.h"
#include "photo.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>

namespace
{
	// Each scorer fact (photo.cpp's ids) as a plain observation of the scene.
	const char* observation(const std::string& id)
	{
		static const std::pair<const char*, const char*> kObservations[] = {
			{"head-cut", "its head is outside the frame"}, {"head-hidden", "its head is hidden behind a rise in the ground"},
			{"horns-cut", "the tips of its horns are outside the frame"}, {"ears-cut", "its ears are outside the frame"},
			{"body-hidden", "half its body is hidden behind the ground"}, {"legs-cut", "its legs are outside the frame"},
			{"foot-cut", "a foot is outside the frame"},
			{"speck", "the animal was so far away it is only a dot; the photographer needed to get much closer or zoom in"},
			{"too-small", "the animal was far away and looks small; it needed to be closer or zoomed in"},
			{"small", "the animal is a bit small; a little closer would have helped"},
			{"fills-frame", "the animal is close and fills the picture nicely"}, {"edge", "it sits right at the edge of the frame"},
			{"third", "it sits on a third of the frame"}, {"looking-room", "it faces into the open part of the frame"},
			{"looking-out", "it faces out of the frame"}, {"eye-contact", "it is looking straight at the camera"},
			{"facing", "it faces the camera"}, {"profile", "it stands side-on"}, {"backside", "it faces away, showing its back end"},
			{"action", "it is running"}, {"alert", "it is alert with its head up"}, {"grazing", "its head is down, grazing"},
			{"group", "several more of its kind are in the picture"}, {"dark", "it was dark, after sunset"},
			{"dim", "the light was dim, just after sunset"}, {"golden-hour", "the light was low, golden evening sun"},
			{"low-sun", "the sun was low and warm"}, {"harsh", "the sun was high and harsh"}, {"into-sun", "the camera faced into the sun, so the animal was lit from behind"},
			{"sun-behind", "the sun was behind the photographer, lighting the animal from the front"}, {"soft-camera", "the camera is a cheap one with soft pictures"}};
		for (const auto& [key, text] : kObservations)
			if (id == key)
				return text;
		return nullptr;
	}

	std::string lowered(std::string s)
	{
		std::transform(s.begin(), s.end(), s.begin(), [](char c) { return char(std::tolower(uint8_t(c))); });
		return s;
	}

	// word found in text (both lower case) as a word or phrase of its own: not "hare" in "share", not "again" in "against".
	bool hasWord(const std::string& text, const std::string& word)
	{
		for (size_t at = text.find(word); at != std::string::npos; at = text.find(word, at + 1)) {
			const size_t end = at + word.size();
			if ((at == 0 || !std::isalpha(uint8_t(text[at - 1]))) && (end == text.size() || !std::isalpha(uint8_t(text[end]))))
				return true;
		}
		return false;
	}
}

bool marlenePersonaLoad(const char* path, MarlenePersona& persona)
{
	std::ifstream file(path);
	if (!file)
		return false;
	std::stringstream text;
	text << file.rdbuf();
	const Json j = Json::parse(text.str());
	if (j.type != Json::kObject)
		return false;
	MarlenePersona p;
	p.waiting = j["waiting"].str(p.waiting.c_str());
	p.system = j["system"].str();
	for (const Json& m : j["moods"].items)
		p.moods.push_back(m.str());
	for (const Json& f : j["forbidden"].items)
		p.forbidden.push_back(lowered(f.str()));
	for (const Json& e : j["examples"].items)
		p.examples.push_back({e["mood"].str(), e["brief"].str(), e["reply"].str()});
	for (const Json& m : j["models"].items)
		p.models.push_back({m["name"].str(), m["npu"].num() != 0.0f, m["fewShot"].num() != 0.0f});
	p.maxTokens = int(j["maxTokens"].num(float(p.maxTokens)));
	p.voiceModel = j["voice"]["model"].str();
	p.voice = j["voice"]["voice"].str();
	if (p.moods.empty())
		p.moods.push_back("in a good mood");
	persona = std::move(p);
	return true;
}

std::string marleneBrief(const PhotoScore& s)
{
	if (s.species.empty())
		return "There is no animal in the photo, only landscape. Verdict: we can't use it.";
	std::string seen;
	for (const PhotoFact& f : s.facts)
		if (const char* o = observation(f.id))
			seen += (seen.empty() ? "" : "; ") + std::string(o);
	const float r = float(s.price) / float(std::max(s.subjectValue, 1));
	const char* verdict = r >= 1.2f ? "excellent" : r >= 0.8f ? "good" : r >= 0.45f ? "usable" : r >= 0.15f ? "weak" : "not usable";
	return "Subject: a " + s.species + ". Observations: " + (seen.empty() ? "nothing remarkable" : seen) + ". Verdict: " + verdict + ".";
}

std::string marleneMood(const MarlenePersona& persona, uint64_t reference)
{
	std::mt19937_64 rnd(reference);
	return persona.moods[size_t(rnd() % persona.moods.size())];
}

std::string marleneRequest(const MarlenePersona& persona, const MarleneModel& model, const PhotoScore& score, uint64_t reference)
{
	const std::string mood = marleneMood(persona, reference);
	auto message = [](const char* role, const std::string& content) {
		return std::string("{\"role\": \"") + role + "\", \"content\": \"" + marleneEscaped(content) + "\"}";
	};
	std::string messages;
	if (model.fewShot) {
		messages = message("system", persona.system);
		uint64_t exampleReference = 48213; // filing numbers of the same shape as the real one's
		for (const MarleneExample& e : persona.examples) {
			messages += ", " + message("user", "Mood: " + e.mood + ".\nPhoto reference: " + std::to_string(exampleReference) + "\nBrief: " + e.brief);
			messages += ", " + message("assistant", e.reply);
			exampleReference += 977;
		}
		messages += ", " + message("user", "Mood: " + mood + ".\nPhoto reference: " + std::to_string(reference) + "\nBrief: " + marleneBrief(score));
	} else {
		messages = message("system", persona.system + " Today you are " + mood + ".");
		messages += ", " + message("user", "Photo reference: " + std::to_string(reference) + "\nBrief: " + marleneBrief(score));
	}
	return "{\"model\": \"" + marleneEscaped(model.name) + "\", \"max_tokens\": " + std::to_string(persona.maxTokens) + ", \"messages\": ["
		+ messages + "]}";
}

std::string marleneReplyText(const std::string& text)
{
	size_t at = text.find("\"content\"");
	if (at == std::string::npos || (at = text.find('"', text.find(':', at) + 1)) == std::string::npos)
		return {};
	std::string out;
	auto utf8 = [&](uint32_t c) {
		if (c < 0x80)
			out += char(c);
		else if (c < 0x800)
			out += char(0xc0 | c >> 6), out += char(0x80 | (c & 0x3f));
		else if (c < 0x10000)
			out += char(0xe0 | c >> 12), out += char(0x80 | (c >> 6 & 0x3f)), out += char(0x80 | (c & 0x3f));
		else
			out += char(0xf0 | c >> 18), out += char(0x80 | (c >> 12 & 0x3f)), out += char(0x80 | (c >> 6 & 0x3f)), out += char(0x80 | (c & 0x3f));
	};
	for (size_t i = at + 1; i < text.size() && text[i] != '"'; ++i) {
		if (text[i] != '\\') {
			out += text[i];
			continue;
		}
		const char e = text[++i];
		if (e == 'n' || e == 'r' || e == 't')
			out += ' ';
		else if (e == 'u' && i + 4 < text.size()) {
			uint32_t c = uint32_t(std::strtoul(text.substr(i + 1, 4).c_str(), nullptr, 16));
			i += 4;
			if (c >= 0xd800 && c < 0xdc00 && text.compare(i + 1, 2, "\\u") == 0) { // a surrogate pair
				const uint32_t low = uint32_t(std::strtoul(text.substr(i + 3, 4).c_str(), nullptr, 16));
				c = 0x10000 + ((c - 0xd800) << 10) + (low - 0xdc00);
				i += 6;
			}
			utf8(c);
		} else
			out += e;
	}
	return out;
}

std::string marleneClean(std::string text, const std::string& species, const MarlenePersona& persona, std::string* why)
{
	auto reject = [&](const std::string& reason) {
		if (why)
			*why = reason;
		return std::string();
	};
	static const std::pair<const char*, const char*> kSwaps[] = {{"\xe2\x80\x98", "'"}, {"\xe2\x80\x99", "'"}, {"\xe2\x80\x9c", "\""},
		{"\xe2\x80\x9d", "\""}, {"\xe2\x80\x93", " - "}, {"\xe2\x80\x94", " - "}, {"\xe2\x80\xa6", "..."}, {"\xe2\x96\x81", " "}, {"*", ""},
		{"\xe2\x80\x90", "-"}, {"\xe2\x80\x91", "-"}, {"\xc2\xa0", " "}, {"\xe2\x80\xaf", " "}}; // Unicode hyphens; non-breaking spaces
	for (const auto& [from, to] : kSwaps)
		for (size_t at; (at = text.find(from)) != std::string::npos;)
			text.replace(at, std::strlen(from), to);
	// Dashes between words as commas (Kokoro reads a dash badly); a hyphen inside a word stays.
	for (const char* dash : {" -- ", " - ", " -", "- "})
		for (size_t at; (at = text.find(dash)) != std::string::npos;)
			text.replace(at, std::strlen(dash), ", ");
	for (const char* doubled : {" ,", ",,", ", ,"})
		for (size_t at; (at = text.find(doubled)) != std::string::npos;)
			text.replace(at, std::strlen(doubled), ",");
	std::string out;
	for (char c : text)
		if (c != ' ' || (!out.empty() && out.back() != ' '))
			out += c;
	while (!out.empty() && (out.back() == ' ' || out.back() == ','))
		out.pop_back();
	while (!out.empty() && (out.front() == ' ' || out.front() == ','))
		out.erase(out.begin());
	if (out.empty())
		return reject("empty");
	int ends = 0;
	for (size_t i = 0; i < out.size(); ++i) {
		const unsigned char c = uint8_t(out[i]);
		if (c >= '0' && c <= '9')
			return reject("a number");
		if (c < 0x20 || c > 0x7e)
			return reject("not plain text"); // an emoji, a stray symbol
		if ((c == '.' || c == '!' || c == '?') && (i + 1 == out.size() || out[i + 1] == ' '))
			++ends;
	}
	if (out.size() > 400 || ends > 4)
		return reject("too long");
	const std::string lower = lowered(out), subject = lowered(species);
	static const char* const kAnimals[] = {"leopard", "lion", "kudu", "springbok", "hare", "rhino", "elephant", "jackal", "zebra",
		"giraffe", "eland", "baboon", "buffalo", "cheetah", "eagle", "ostrich", "antelope"};
	for (const char* a : kAnimals)
		if (subject.find(a) == std::string::npos && (hasWord(lower, a) || hasWord(lower, std::string(a) + "s")))
			return reject(std::string("another animal: ") + a);
	for (const std::string& phrase : persona.forbidden)
		if (hasWord(lower, phrase))
			return reject("forbidden: " + phrase);
	// "Another springbok", "another one": history with the photographer the brief never gave.
	const std::string kind = subject.substr(subject.find_last_of(' ') + 1);
	for (const std::string& again : {"another " + kind, std::string("another one")})
		if (!kind.empty() && hasWord(lower, again))
			return reject("history: " + again);
	return out;
}

std::string marleneEscaped(const std::string& s)
{
	std::string out;
	for (char c : s) {
		if (c == '\n') {
			out += "\\n";
			continue;
		}
		if (c == '"' || c == '\\')
			out += '\\';
		out += c;
	}
	return out;
}
