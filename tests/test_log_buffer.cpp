#include "../include/log_buffer.h"

#include <cassert>
#include <string>

int main() {
  LogBuffer<12> logs(4);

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

  // Wrap around, then grow and shrink while keeping the newest entries.
  logs.append("five");
  assert(logs.resize(6));
  assert(logs.size() == 4 && logs.get(1) == nullptr);
  assert(std::string(logs.get(2)) == "12345678...");
  logs.append("six");
  logs.append("seven");
  logs.append("eight");
  assert(logs.size() == 6 && std::string(logs.get(8)) == "eight");

  assert(logs.resize(2));
  assert(logs.size() == 2 && logs.get(6) == nullptr);
  assert(std::string(logs.get(7)) == "seven");
  logs.append("nine");
  assert(std::string(logs.get(8)) == "eight" && std::string(logs.get(9)) == "nine");
}
