#include <cassert>
#include <cstdint>
#include <string>

using String = std::string;
using byte = uint8_t;
using PGM_P = const char*;
#define IRAM_ATTR
#include "../include/domesphelper.h"

int main() {
  LogBuffer<12> logs(64);

  logs.append("short");
  assert(std::string(logs.get(1)) == "short");

  logs.append("123456789012");
  assert(std::string(logs.get(2)) == "12345678...");

  logs.append("1234567\xc3\xa9" "123");
  assert(std::string(logs.get(3)) == "1234567...");

  logs.append("123456\xc3\xa9" "1234");
  assert(std::string(logs.get(4)) == "123456\xc3\xa9...");

  std::string encoded;
  writeLogEntry(3, logs.get(3), [&encoded](const char* data, size_t length) {
    encoded.append(data, length);
  });
  assert(encoded == "[3,\"1234567...\"]\n");

  // Short messages only take their own length, so many more fit.
  LogBuffer<12> small(16);
  for (int i = 0; i < 8; ++i) small.append("a");
  assert(small.size() == 8 && std::string(small.get(1)) == "a");

  // A longer message evicts as many old entries as it needs.
  small.append("bcde");
  assert(small.size() == 6 && small.get(3) == nullptr);
  assert(std::string(small.get(4)) == "a" && std::string(small.get(9)) == "bcde");

  // Grow and shrink while keeping the newest entries.
  assert(small.resize(32));
  assert(small.size() == 6 && std::string(small.get(9)) == "bcde");
  small.append("fg");
  assert(small.resize(12));
  assert(small.size() == 4 && small.get(6) == nullptr);
  assert(std::string(small.get(7)) == "a" && std::string(small.get(10)) == "fg");
  assert(!small.resize(11));
}
