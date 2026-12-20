#pragma once

#include <stddef.h>
#include <string.h>

template <size_t Capacity, size_t EntrySize>
class LogBuffer {
  static_assert(Capacity > 0 && EntrySize >= 4, "Invalid log buffer size");

 public:
  void append(const char* message) {
    size_t length = strlen(message);
    if (length >= EntrySize) {
      memcpy(entries[next], message, EntrySize - 4);
      memcpy(entries[next] + EntrySize - 4, "...", 4);
    } else {
      memcpy(entries[next], message, length + 1);
    }
    next = (next + 1) % Capacity;
    if (used < Capacity) ++used;
  }

  size_t size() const { return used; }

  const char* at(size_t index) const {
    return entries[(next + Capacity - used + index) % Capacity];
  }

 private:
  char entries[Capacity][EntrySize] = {};
  size_t next = 0;
  size_t used = 0;
};
