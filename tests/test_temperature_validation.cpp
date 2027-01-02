#include <cassert>
#include <cstdint>
#include <string>

using String = std::string;
using byte = uint8_t;
using PGM_P = const char*;
#define IRAM_ATTR
#include "../include/domesphelper.h"

int main() {
  assert(isNumericTemperature("0"));
  assert(isNumericTemperature(" -12.5 "));
  assert(isNumericTemperature("+20.25"));
  assert(!isNumericTemperature(nullptr));
  assert(!isNumericTemperature(""));
  assert(!isNumericTemperature("unavailable"));
  assert(!isNumericTemperature("12 degrees"));
  assert(!isNumericTemperature("nan"));
  assert(!isNumericTemperature("inf"));
  assert(!isNumericTemperature("1e999"));
  assert(temperatureMessageRecent(900000, 0, TEMPERATURE_STATUS_TIMEOUT_MS));
  assert(!temperatureMessageRecent(900001, 0, TEMPERATURE_STATUS_TIMEOUT_MS));
  assert(temperatureMessageRecent(10, UINT32_MAX - 10, TEMPERATURE_STATUS_TIMEOUT_MS));
}
