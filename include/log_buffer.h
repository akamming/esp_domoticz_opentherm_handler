#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <inttypes.h>
#include <stdio.h>
#include <memory>
#include <new>

template <size_t EntrySize>
class LogBuffer {
  static_assert(EntrySize >= 4, "Invalid log buffer size");

 public:
  explicit LogBuffer(size_t initialCapacity) { resize(initialCapacity); }

  // Keeps the newest entries; the old buffer stays in use if allocation fails.
  bool resize(size_t newCapacity) {
    if (newCapacity == 0) return false;
    if (newCapacity == capacity) return true;
    std::unique_ptr<Entry[]> fresh(new (std::nothrow) Entry[newCapacity]);
    if (!fresh) return false;
    size_t keep = used < newCapacity ? used : newCapacity;
    for (size_t i = 0; i < keep; ++i) {
      memcpy(fresh[i], get(sequence - keep + 1 + i), EntrySize);
    }
    entries = std::move(fresh);
    capacity = newCapacity;
    used = keep;
    next = keep % newCapacity;
    return true;
  }

  void append(const char* message) {
    if (capacity == 0) return;
    size_t length = strlen(message);
    if (length >= EntrySize) {
      size_t prefixLength = EntrySize - 4;
      while (prefixLength > 0 &&
             (static_cast<unsigned char>(message[prefixLength]) & 0xc0) == 0x80) {
        --prefixLength;
      }
      memcpy(entries[next], message, prefixLength);
      memcpy(entries[next] + prefixLength, "...", 4);
    } else {
      memcpy(entries[next], message, length + 1);
    }
    next = (next + 1) % capacity;
    if (used < capacity) ++used;
    ++sequence;
  }

  size_t size() const { return used; }

  uint64_t latestSequence() const { return sequence; }

  const char* get(uint64_t id) const {
    if (id == 0 || id > sequence || sequence - id >= used) return nullptr;
    return entries[(next + capacity - 1 - (sequence - id)) % capacity];
  }

 private:
  using Entry = char[EntrySize];
  std::unique_ptr<Entry[]> entries;
  size_t capacity = 0;
  size_t next = 0;
  size_t used = 0;
  uint64_t sequence = 0;
};

template <typename Write>
void writeLogEntry(uint64_t id, const char* message, Write write) {
  char line[256];
  size_t length = snprintf(line, sizeof(line), "[%" PRIu64 ",\"", id);
  const char* hex = "0123456789abcdef";
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(message); *p; ++p) {
    if (length + 9 > sizeof(line)) {
      write(line, length);
      length = 0;
    }
    if (*p == '"' || *p == '\\') {
      line[length++] = '\\';
      line[length++] = *p;
    } else if (*p < 0x20) {
      line[length++] = '\\';
      line[length++] = 'u';
      line[length++] = '0';
      line[length++] = '0';
      line[length++] = hex[*p >> 4];
      line[length++] = hex[*p & 0x0f];
    } else {
      line[length++] = *p;
    }
  }
  line[length++] = '"';
  line[length++] = ']';
  line[length++] = '\n';
  write(line, length);
}
