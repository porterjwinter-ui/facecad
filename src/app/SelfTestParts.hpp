// The end-to-end test and the pictures of parts and fits (SelfTest.cpp runs
// them as its section "parts and fits" and at the end of --shot).
#pragma once

#include <functional>
#include <string>

class MainWindow;

void selfTestParts(MainWindow& w, const std::function<void(bool, const std::string&)>& check);
void selfShotParts(MainWindow& w, const std::function<void(const char*)>& shot);
