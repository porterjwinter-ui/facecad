// The end-to-end test of the AI side (SelfTest.cpp runs it as its section "ai").
// Nothing in it leaves this computer: the services are stood in for by a
// server of its own.
#pragma once

#include <functional>
#include <string>

class MainWindow;

void selfTestAi(MainWindow& w, const std::function<void(bool, const std::string&)>& check);

// Pictures of constraining a sketch and of the AI column. With
// FACECAD_AI_ASK set to a request, that is put to the first connection there is
// -- the real one -- and the part it makes is pictured.
void selfShotAi(MainWindow& w, const std::function<void(const char*)>& shot);
