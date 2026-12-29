#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <inttypes.h>
#include <stdio.h>
#include <memory>
#include <new>

// Messages are packed back to back (oldest first), so each only occupies its own length.
template <size_t EntrySize>
class LogBuffer {
  static_assert(EntrySize >= 4, "Invalid log buffer size");

 public:
  explicit LogBuffer(size_t initialBytes) { resize(initialBytes); }

  // Keeps the newest entries; the old buffer stays in use if allocation fails.
  bool resize(size_t newCapacity) {
    if (newCapacity < EntrySize) return false;
    if (newCapacity == capacity) return true;
    std::unique_ptr<char[]> fresh(new (std::nothrow) char[newCapacity]);
    if (!fresh) return false;
    dropOldestUntil(newCapacity);
    if (used) memcpy(fresh.get(), data.get(), used);
    data = std::move(fresh);
    capacity = newCapacity;
    return true;
  }

  void append(const char* message) {
    if (capacity == 0) return;
    size_t length = strlen(message);
    const char* suffix = "";
    if (length >= EntrySize) {
      length = EntrySize - 4;
      while (length > 0 &&
             (static_cast<unsigned char>(message[length]) & 0xc0) == 0x80) {
        --length;
      }
      suffix = "...";
    }
    size_t suffixSize = strlen(suffix) + 1;
    dropOldestUntil(capacity - length - suffixSize);
    memcpy(data.get() + used, message, length);
    memcpy(data.get() + used + length, suffix, suffixSize);
    used += length + suffixSize;
    ++count;
    ++sequence;
  }

  size_t size() const { return count; }

  uint64_t latestSequence() const { return sequence; }

  // The returned pointer is only valid until the next append or resize.
  const char* get(uint64_t id) const {
    if (id == 0 || id > sequence || sequence - id >= count) return nullptr;
    const char* entry = data.get();
    for (size_t skip = count - 1 - static_cast<size_t>(sequence - id); skip; --skip) {
      entry += strlen(entry) + 1;
    }
    return entry;
  }

 private:
  void dropOldestUntil(size_t limit) {
    size_t drop = 0;
    while (used - drop > limit) {
      drop += strlen(data.get() + drop) + 1;
      --count;
    }
    if (drop) {
      used -= drop;
      memmove(data.get(), data.get() + drop, used);
    }
  }

  std::unique_ptr<char[]> data;
  size_t capacity = 0;
  size_t used = 0;
  size_t count = 0;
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
