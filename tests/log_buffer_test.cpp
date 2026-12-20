#include "../include/log_buffer.h"

#include <assert.h>
#include <string.h>

int main() {
  LogBuffer<2, 8> buffer;
  assert(buffer.size() == 0);

  buffer.append("first");
  buffer.append("1234567");
  assert(buffer.size() == 2);
  assert(strcmp(buffer.at(0), "first") == 0);
  assert(strcmp(buffer.at(1), "1234567") == 0);

  buffer.append("12345678");
  assert(buffer.size() == 2);
  assert(strcmp(buffer.at(0), "1234567") == 0);
  assert(strcmp(buffer.at(1), "1234...") == 0);

  buffer.append("");
  assert(strcmp(buffer.at(0), "1234...") == 0);
  assert(strcmp(buffer.at(1), "") == 0);
}
