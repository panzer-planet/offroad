#pragma once

#include <cstdint>
#include <string>
#include <vector>

struct PhotoScore;

// Marlene's text, no network (marlene.h has the rest): the persona from its file, the brief from a photo's score, the
// request for lemond, the reply decoded, and the checks a reply must pass to be shown and spoken. Checked headless
// (tests/marlene_test.cpp).

struct MarleneModel
{
	std::string name;
	bool npu = false;     // an NPU build: only on an NPU of 40+ TOPS
	bool fewShot = false; // given the persona's examples as earlier turns (Gemma 3 4B copies them: off for it)
};

struct MarleneExample
{
	std::string mood, brief, reply;
};

struct MarlenePersona
{
	std::string waiting = "Looking at it..."; // on the card until the reply comes
	std::string system;
	std::vector<std::string> moods, forbidden;
	std::vector<MarleneExample> examples;
	std::vector<MarleneModel> models;
	int maxTokens = 90;
	std::string voiceModel, voice; // empty: no voice
};

// False if the file is missing or not JSON; the persona is left as it was.
bool marlenePersonaLoad(const char* path, MarlenePersona& persona);

// What the model is handed about the photo: the subject, the scorer's facts as plain observations (no judgement in them:
// a small model read "small in the frame" as "tight"), and a verdict word from the price (never the price: a 4B model
// invented prices when given one).
std::string marleneBrief(const PhotoScore& score);
// The mood for this reference: the persona's moods, one picked by it.
std::string marleneMood(const MarlenePersona& persona, uint64_t reference);
// The chat request's JSON body: the system text, the examples as earlier turns for a fewShot model (else the mood goes
// in the system text), then this photo's mood, reference and brief. The reference is the variety: the NPU's decoding is
// greedy, and the same request gives the same reply word for word.
std::string marleneRequest(const MarlenePersona& persona, const MarleneModel& model, const PhotoScore& score, uint64_t reference);

// The reply's text from lemond's JSON (its "content"), escapes decoded to UTF-8 (the game's Json reader doesn't).
std::string marleneReplyText(const std::string& responseJson);
// The reply made fit to show and speak (ImGui's ASCII font; dashes as commas, which Kokoro reads better; the tokenizer's
// leaked newline marks gone), or empty if it can't be used, with why: a number, another animal, a forbidden phrase,
// not plain text, too long.
std::string marleneClean(std::string text, const std::string& species, const MarlenePersona& persona, std::string* why = nullptr);

// A string for inside a JSON string literal.
std::string marleneEscaped(const std::string& text);
