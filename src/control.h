#pragma once

#include <string>

// Remote control for scripted and live testing (tools/ctl.py): with OFFROAD_CONTROL=<port> the game listens on
// 127.0.0.1:<port> for one client at a time, a command a line, and answers each with a line. A thread of its own
// reads the socket; the commands run on the main thread, between frames (main.cpp's drive loop says what they are).

// False (and nothing started) without OFFROAD_CONTROL.
bool controlInit();
void controlShutdown();
// The next command received, if any; reply to it with controlReply before taking another.
bool controlNext(std::string& line);
void controlReply(const std::string& text);
