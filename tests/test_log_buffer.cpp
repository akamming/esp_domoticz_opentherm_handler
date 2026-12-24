#include "../include/log_buffer.h"

#include <cassert>
#include <string>

int main() {
  LogBuffer<4, 12> logs;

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
}
