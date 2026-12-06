#pragma once
#include <string>
#include "simulation.h"
bool writeOutputs(Simulation &sim, const std::string &dir, const std::string &report_template, std::string &err);
std::string jsonEscape(const std::string &s);
