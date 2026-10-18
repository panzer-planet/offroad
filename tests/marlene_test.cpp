// Headless checks of Marlene's text (src/marlene_text.h): the persona file loads, the brief carries the scorer's facts as
// observations and never the price, the request has the examples for a fewShot model and not otherwise, replies are
// decoded and cleaned for the card and the voice, and the replies that mustn't be shown are refused, with why.
#include "../src/marlene_text.h"
#include "../src/photo.h"

#include <cstdio>
#include <string>

static int s_failures = 0;

static void check(bool ok, const char* what, const std::string& detail = "")
{
	std::printf("%s %-62s %s\n", ok ? "PASS" : "FAIL", what, detail.c_str());
	s_failures += ok ? 0 : 1;
}

static bool has(const std::string& text, const char* part)
{
	return text.find(part) != std::string::npos;
}

int main()
{
	MarlenePersona persona;
	check(marlenePersonaLoad(OFFROAD_SOURCE_DIR "assets/marlene/persona.json", persona), "the persona file loads");
	check(!persona.system.empty() && persona.moods.size() >= 3 && persona.examples.size() >= 2 && !persona.models.empty(),
		"...with its system text, moods, examples and models", std::to_string(persona.moods.size()) + " moods");
	check(persona.voiceModel == "kokoro-v1" && !persona.voice.empty(), "...and a voice", persona.voice);

	// A springbok side-on at golden hour, a hoof clipped: R1060 of R600.
	PhotoScore score;
	score.species = "springbok";
	score.subjectValue = 600;
	score.price = 1060;
	score.facts = {{"action", 1.3f, ""}, {"golden-hour", 1.3f, ""}, {"profile", 1.1f, ""}, {"foot-cut", 0.9f, ""}};
	const std::string brief = marleneBrief(score);
	std::printf("     %s\n", brief.c_str());
	check(has(brief, "a springbok") && has(brief, "it is running") && has(brief, "golden evening sun") && has(brief, "a foot is outside"),
		"the brief has the subject and each fact as an observation");
	check(has(brief, "Verdict: excellent") && !has(brief, "1060") && !has(brief, "600") && !has(brief, "R1"),
		"...a verdict word, never the price");
	PhotoScore empty;
	check(has(marleneBrief(empty), "no animal"), "an empty frame's brief says there's no animal");

	MarleneModel fewShot{"Meta-Llama-3.1-8B-Instruct-NPU", true, true}, plain{"Gemma-3-4b-it-mm-NPU", true, false};
	const std::string a = marleneRequest(persona, fewShot, score, 320980942389234ull);
	const std::string b = marleneRequest(persona, plain, score, 320980942389234ull);
	check(has(a, "\"model\": \"Meta-Llama-3.1-8B-Instruct-NPU\"") && has(a, "\"role\": \"assistant\"") && has(a, "Photo reference: 320980942389234"),
		"a fewShot request has the examples as earlier turns");
	check(!has(b, "\"role\": \"assistant\"") && has(b, "Today you are"), "a plain request has no examples, the mood in the system text");
	check(!has(a, "\n") && has(a, "\\nBrief: "), "...and its line breaks are escaped in the JSON");
	check(marleneMood(persona, 1) == marleneMood(persona, 1), "the same reference, the same mood", marleneMood(persona, 1));

	const std::string reply = "{\"choices\":[{\"message\":{\"role\":\"assistant\",\"content\":\"That\\u2019s a lovely run \\u2013 shame about the foot.\\nNext time.\"}}]}";
	check(marleneReplyText(reply) == "That\xe2\x80\x99s a lovely run \xe2\x80\x93 shame about the foot. Next time.", "a reply's escapes are decoded",
		marleneReplyText(reply));

	std::string why;
	const std::string clean = marleneClean(marleneReplyText(reply), "springbok", persona, &why);
	check(clean == "That's a lovely run, shame about the foot. Next time.", "curly quotes plain, a dash between words a comma", clean);
	check(marleneClean("A close-up▁▁would help.", "springbok", persona) == "A close-up would help.", "a hyphen in a word stays; the newline leak goes",
		marleneClean("A close-up▁▁would help.", "springbok", persona));
	check(marleneClean("A side\xe2\x80\x91on bok.", "springbok", persona) == "A side-on bok.", "a non-breaking hyphen becomes a plain one",
		marleneClean("A side\xe2\x80\x91on bok.", "springbok", persona));
	check(marleneClean("That's a lovely share of the frame.", "springbok", persona) != "", "\"share\" isn't a hare");
	check(marleneClean("Nice springboks, all of them.", "springbok", persona) != "", "the subject's plural is fine");
	auto refused = [&](const char* text, const char* species, const char* reason) {
		why.clear();
		const bool out = marleneClean(text, species, persona, &why).empty() && has(why, reason);
		check(out, (std::string("refused: ") + text).c_str(), why);
	};
	refused("We'll pay R500 for it.", "springbok", "number");
	refused("Lovely, but where's the leopard?", "springbok", "another animal");
	refused("Not again with the chopped-off heads.", "springbok", "forbidden");
	refused("Same old problems as last time.", "scrub hare", "forbidden");
	refused("That's a weirdly specific reference number.", "scrub hare", "forbidden");
	refused("Lovely shot \xf0\x9f\x93\xb7", "scrub hare", "plain text");
	refused("One. Two. Three. Four. Five.", "scrub hare", "too long");
	refused("Another springbok, another missed opportunity.", "springbok", "history");
	refused("Ah, another one from afar.", "scrub hare", "history");
	check(marleneClean("Try another angle next time.", "springbok", persona) != "", "\"another angle\" is fine");
	check(marleneClean("Sorry, no animals here. Try again next time.", "", persona) != "", "\"try again\" is encouragement, not history");
	check(marleneClean("A bit distant. Crop in tighter? The others add interest. Good job on the pose!", "scrub hare", persona) != "",
		"four short sentences are fine");
	check(marleneClean("Close against the light, a bit dark.", "springbok", persona) != "", "\"against\" isn't \"again\"");

	std::printf(s_failures ? "%d FAILED\n" : "all passed\n", s_failures);
	return s_failures ? 1 : 0;
}
