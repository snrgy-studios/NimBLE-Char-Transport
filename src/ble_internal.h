#pragma once

// Internal helpers shared by the buffers. Not part of the public API.

#include <stddef.h>
#include <stdlib.h>
#include <cctype>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace ble_detail {

// Allocate preferring PSRAM, falling back to the default heap. Returns nullptr
// for size == 0 so callers get a single "did it work" test instead of having to
// reason about malloc(0)'s implementation-defined non-null result.
inline void* allocPreferPsram(size_t size) {
  if (size == 0) return nullptr;
  void* p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (p == nullptr) p = malloc(size);
  return p;
}

// Scoped FreeRTOS mutex. A null handle or a timed-out take leaves the guard
// unheld rather than tripping a FreeRTOS assert, so callers can degrade
// gracefully instead of crashing; always check held() when passing a timeout.
class MutexGuard {
 public:
  explicit MutexGuard(SemaphoreHandle_t m, TickType_t wait = portMAX_DELAY)
      : m_mutex(m), m_held(m != nullptr && xSemaphoreTake(m, wait) == pdTRUE) {}

  ~MutexGuard() {
    if (m_held) xSemaphoreGive(m_mutex);
  }

  MutexGuard(const MutexGuard&)            = delete;
  MutexGuard& operator=(const MutexGuard&) = delete;

  bool held() const { return m_held; }

 private:
  SemaphoreHandle_t m_mutex;
  bool m_held;
};

enum class ChunkParse { Ok, Syntax, Range };

struct ChunkRequest {
  ChunkParse result = ChunkParse::Syntax;
  size_t start      = 0;
  size_t end        = 0;
};

// Parses "<start> <end>" as a half-open range.
//
// Rejects a missing or non-numeric bound, and any range where end <= start.
// That last check is load-bearing: `end - start` is unsigned, so an inverted
// range underflows to a huge value that survives every later clamp against a
// per-chunk byte limit.
inline ChunkRequest parseChunkBounds(const char* ptr) {
  ChunkRequest req;
  if (ptr == nullptr) return req;

  while (*ptr == ' ') ptr++;
  if (!std::isdigit(static_cast<unsigned char>(*ptr))) return req;

  char* pEnd                = nullptr;
  const unsigned long start = strtoul(ptr, &pEnd, 10);
  if (*pEnd != ' ') return req;

  ptr = pEnd;
  while (*ptr == ' ') ptr++;
  if (!std::isdigit(static_cast<unsigned char>(*ptr))) return req;
  const unsigned long end = strtoul(ptr, &pEnd, 10);

  if (end <= start) {
    req.result = ChunkParse::Range;
    return req;
  }

  req.start  = start;
  req.end    = end;
  req.result = ChunkParse::Ok;
  return req;
}

// Byte count to serve for a validated request, given how much data is actually
// staged (`filled`) and the per-notification cap (`limit`).
//
// Requires start < filled and end > start. Under those preconditions the result
// is in (0, filled - start], so a caller reading `filled` bytes from `start`
// stays inside the staged data — and therefore inside the allocation — no
// matter what the peer asked for.
inline size_t clampChunkLength(size_t start, size_t end, size_t filled,
                               size_t limit) {
  if (start >= filled || end <= start) return 0;
  const size_t bounded = (end < filled) ? end : filled;
  const size_t len     = bounded - start;
  return (len > limit) ? limit : len;
}

}  // namespace ble_detail
