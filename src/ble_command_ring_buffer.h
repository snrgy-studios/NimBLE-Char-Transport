#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ble_internal.h"

// Task-safe (NOT ISR-safe — it blocks on a mutex) queue of length-prefixed byte
// records. Producers run on the NimBLE host task, consumers on the application
// task. Records are opaque bytes: NUL is data, not a terminator.
//
// Layout per record: 2-byte little-endian length, then that many payload bytes.
// One slot is reserved to disambiguate full from empty, so the usable capacity
// is capacity() - 1 bytes.
class BleCommandRingBuffer {
 public:
  // Longest record accepted. Matches BLE_ATT_ATTR_MAX_LEN: a single ATT write
  // cannot deliver more, and it keeps a consumer's fixed staging buffer
  // bounded.
  static constexpr size_t kMaxRecordSize = 512;

  // bufferSize is rounded *down* to a power of two so the wrap-around masks are
  // a bitwise AND instead of a modulo. Rounding down guarantees the allocation
  // never exceeds what the caller asked for; check capacity() for the result.
  explicit BleCommandRingBuffer(size_t bufferSize) {
    const size_t rounded = floorPow2(bufferSize);
    if (rounded < kHeaderSize + 2) return;

    m_buffer = static_cast<uint8_t*>(ble_detail::allocPreferPsram(rounded));
    if (m_buffer == nullptr) return;

    m_size = rounded;
    m_mask = rounded - 1;

    m_mutex = xSemaphoreCreateMutex();
    if (m_mutex == nullptr) {
      free(m_buffer);
      m_buffer = nullptr;
      m_size   = 0;
      m_mask   = 0;
    }
  }

  ~BleCommandRingBuffer() {
    if (m_buffer) free(m_buffer);
    if (m_mutex) vSemaphoreDelete(m_mutex);
  }

  BleCommandRingBuffer(const BleCommandRingBuffer&)            = delete;
  BleCommandRingBuffer& operator=(const BleCommandRingBuffer&) = delete;

  // True once both the backing store and the mutex were acquired. Every other
  // method is a safe no-op when this is false.
  bool isValid() const { return m_buffer != nullptr && m_mutex != nullptr; }

  size_t capacity() const { return m_size; }

  // Enqueue one record. Returns false if the queue is invalid, the record is
  // larger than kMaxRecordSize, or there is not enough free space.
  bool push(const uint8_t* data, size_t len) {
    if (!isValid()) return false;
    if (len > kMaxRecordSize) return false;
    if (data == nullptr && len > 0) return false;

    ble_detail::MutexGuard guard(m_mutex);
    if (!guard.held()) return false;

    if (availableSpace() < len + kHeaderSize) return false;

    const uint8_t header[kHeaderSize] = {
        static_cast<uint8_t>(len & 0xFF),
        static_cast<uint8_t>((len >> 8) & 0xFF)};
    writeSpan(header, kHeaderSize);
    writeSpan(data, len);
    return true;
  }

  // Dequeue the oldest record into dst. Returns the number of bytes written, or
  // 0 when the queue is empty. A record too large for cap is dropped (and 0
  // returned) rather than left to block the queue forever; size dst at
  // kMaxRecordSize, or consult peekSize() first, to make that unreachable.
  size_t pop(uint8_t* dst, size_t cap) {
    if (!isValid() || dst == nullptr) return 0;

    ble_detail::MutexGuard guard(m_mutex);
    if (!guard.held()) return 0;

    const size_t pending = availableData();
    if (pending < kHeaderSize) return 0;

    const size_t len = readHeader();
    if (pending < kHeaderSize + len) {
      // Only reachable if the backing store was corrupted from outside; the
      // stream is unrecoverable at this point, so drop everything.
      m_tail = m_head;
      return 0;
    }

    m_tail = (m_tail + kHeaderSize) & m_mask;
    if (len > cap) {
      m_tail = (m_tail + len) & m_mask;
      return 0;
    }

    readSpan(dst, len);
    return len;
  }

  // Length of the next record without consuming it; 0 when empty.
  size_t peekSize() {
    if (!isValid()) return 0;
    ble_detail::MutexGuard guard(m_mutex);
    if (!guard.held()) return 0;
    if (availableData() < kHeaderSize) return 0;
    return readHeader();
  }

  // Total queued bytes, records plus their length prefixes.
  size_t available() {
    if (!isValid()) return 0;
    ble_detail::MutexGuard guard(m_mutex);
    return guard.held() ? availableData() : 0;
  }

 private:
  static constexpr size_t kHeaderSize = 2;

  uint8_t* m_buffer         = nullptr;
  size_t m_size             = 0;  // power of two
  size_t m_mask             = 0;  // m_size - 1
  size_t m_head             = 0;
  size_t m_tail             = 0;
  SemaphoreHandle_t m_mutex = nullptr;

  static size_t floorPow2(size_t v) {
    size_t p = 1;
    while (p <= v / 2) p <<= 1;
    return (v == 0) ? 0 : p;
  }

  // The helpers below assume the mutex is held.

  size_t availableData() const { return (m_head - m_tail) & m_mask; }
  size_t availableSpace() const { return m_size - 1 - availableData(); }

  size_t readHeader() const {
    const size_t hi = (m_tail + 1) & m_mask;
    return static_cast<size_t>(m_buffer[m_tail]) |
           (static_cast<size_t>(m_buffer[hi]) << 8);
  }

  // Copy in/out as at most two contiguous spans, split at the wrap point.
  void writeSpan(const uint8_t* src, size_t n) {
    if (n == 0) return;
    const size_t untilEnd = m_size - m_head;
    const size_t first    = (n < untilEnd) ? n : untilEnd;
    memcpy(m_buffer + m_head, src, first);
    if (n > first) memcpy(m_buffer, src + first, n - first);
    m_head = (m_head + n) & m_mask;
  }

  void readSpan(uint8_t* dst, size_t n) {
    if (n == 0) return;
    const size_t untilEnd = m_size - m_tail;
    const size_t first    = (n < untilEnd) ? n : untilEnd;
    memcpy(dst, m_buffer + m_tail, first);
    if (n > first) memcpy(dst + first, m_buffer, n - first);
    m_tail = (m_tail + n) & m_mask;
  }
};
