#pragma once

#include <string>

struct PhotoScore;

// Marlene (a codename): the engine that gives a local language model a voice in the game. For now it reacts to each
// photo from the scorer's facts (photo.h), never setting the price; who speaks is assets/marlene/persona.json, a stand-in
// picture editor until the character is decided. Embeddable Lemonade (ai/lemonade/lemond, git-ignored, an optional
// download) runs the models as a child process: on an AMD XDNA2 NPU (~50 TOPS, past Microsoft's 40) the NPU builds, else
// GGUFs on the GPU or CPU, whichever the persona lists first and is downloaded; Kokoro reads the reply aloud on the CPU.
// Without it, or when a reply fails its checks (marlene_text.h), the scorer's canned note stands. All the waiting is on
// a thread of its own. Windows only so far.

// Loads the persona, starts lemond if it's there and warms the models up in the background (a first load takes a while).
void marleneInit();
void marleneShutdown();
// A line for the debug view: what it found and what it's doing.
const char* marleneStatus();
// The persona's line for the card while a reply is being written.
const char* marleneWaiting();
// Asks for a reply to this score (a newer photo replaces one still waiting); false if it can't be asked (no Lemonade, no
// model, still warming up), and the canned note stands.
bool marleneAsk(const PhotoScore& score);
// The reply asked for, once it's done (and its voice, if any, starting): true then, with note empty if it failed (keep
// the canned one) and info as JSON for the photo's file (the reference, the mood, the model, the time).
bool marleneReply(std::string& note, std::string& info);
