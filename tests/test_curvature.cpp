#include <cassert>
#include <cstdint>
#include <string>

using String = std::string;
using byte = uint8_t;
using PGM_P = const char*;
#define IRAM_ATTR
#include "../include/domesphelper.h"

int main() {
  JsonDocument config;
  for (const CurvatureEntry& entry : curvatureTable) {
    int result = -1;
    config["Curvature"] = entry.value;
    assert(readCurvature(config["Curvature"], result) && result == entry.value);
    result = -1;
    config["Curvature"] = entry.name;
    assert(readCurvature(config["Curvature"], result) && result == entry.value);
  }
  int result = 20;
  config["Curvature"] = 25;
  assert(!readCurvature(config["Curvature"], result) && result == 20);
  config["Curvature"] = "invalid";
  assert(!readCurvature(config["Curvature"], result) && result == 20);
}
