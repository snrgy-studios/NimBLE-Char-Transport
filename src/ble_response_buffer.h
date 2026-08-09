#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "Print.h"
#include "Stream.h"
#include "ble_internal.h"

// Staging area for an outgoing payload, PSRAM-backed when available. Implements
// Print, so anything that can print to Serial can fill it.
//
// The contents are always NUL-terminated one byte past size(), so text payloads
// can be read as a C string via data(); binary payloads must use size().
//
// Reads and writes cross task boundaries — the application task fills the
// buffer while the NimBLE host task serves chunks out of it — so callers must
// hold Lock for the duration of any operation whose result must be coherent.
// BleControl does this for you: it holds the lock across your request handler,
// and takes it with a zero timeout on the BLE side so the host task never
// stalls on application code.
class BleResponseBuffer : public Print {
 public:
  // Byte filter applied by loadFromStream.
  enum class Filter : uint8_t {
    None,          // store every byte verbatim (binary-safe)
    StripControl,  // drop every byte < 0x20, which includes \r \n \t
  };

  explicit BleResponseBuffer(size_t size) {
    if (size == 0) return;  // malloc(0) may return non-null; refuse outright

    m_buffer = static_cast<uint8_t*>(ble_detail::allocPreferPsram(size));
    if (m_buffer == nullptr) return;

    m_capacity  = size;
    m_buffer[0] = 0;

    m_mutex = xSemaphoreCreateMutex();
    if (m_mutex == nullptr) {
      free(m_buffer);
      m_buffer   = nullptr;
      m_capacity = 0;
    }
  }

  ~BleResponseBuffer() {
    if (m_buffer) free(m_buffer);
    if (m_mutex) vSemaphoreDelete(m_mutex);
  }

  BleResponseBuffer(const BleResponseBuffer&)            = delete;
  BleResponseBuffer& operator=(const BleResponseBuffer&) = delete;

  // Scoped lock over the buffer contents. Pass a timeout of 0 for a try-lock
  // and check held() before touching the buffer.
  class Lock {
   public:
    explicit Lock(BleResponseBuffer& buf, TickType_t wait = portMAX_DELAY)
        : m_guard(buf.m_mutex, wait) {}

    bool held() const { return m_guard.held(); }

   private:
    ble_detail::MutexGuard m_guard;
  };

  // True once both the backing store and the mutex were acquired. Every other
  // method is a safe no-op when this is false.
  bool isValid() const { return m_buffer != nullptr && m_mutex != nullptr; }

  const uint8_t* data() const { return m_buffer; }
  size_t size() const { return m_cursor; }
  size_t capacity() const { return m_capacity; }

  // True if any write since the last reset() was truncated for lack of room.
  bool overflowed() const { return m_overflowed; }

  void reset() {
    m_cursor     = 0;
    m_overflowed = false;
    if (m_buffer) m_buffer[0] = 0;
  }

  using Print::write;

  size_t write(uint8_t c) override {
    if (m_buffer == nullptr) return 0;
    if (m_cursor >= m_capacity - 1) {
      m_overflowed = true;
      return 0;
    }
    m_buffer[m_cursor++] = c;
    m_buffer[m_cursor]   = 0;
    return 1;
  }

  size_t write(const uint8_t* buf, size_t size) override {
    if (m_buffer == nullptr || buf == nullptr) return 0;

    const size_t room = (m_capacity - 1) - m_cursor;
    if (size > room) {
      size         = room;
      m_overflowed = true;
    }
    if (size == 0) return 0;

    memcpy(m_buffer + m_cursor, buf, size);
    m_cursor += size;
    m_buffer[m_cursor] = 0;
    return size;
  }

  int availableForWrite() override {
    if (m_buffer == nullptr) return 0;
    return static_cast<int>((m_capacity - 1) - m_cursor);
  }

  // Drain a byte stream into the buffer. Caller owns the stream (open/close);
  // the library stays FS-agnostic, so File, Serial, WiFiClient or any other
  // Stream works. Returns the number of bytes stored by this call; check
  // overflowed() to tell a complete load from a truncated one.
  //
  // Filter::StripControl minifies JSON by dropping every byte < 0x20. It will
  // corrupt binary data — pass Filter::None for that.
  size_t loadFromStream(Stream& src, Filter filter = Filter::StripControl,
                        bool resetFirst = true) {
    if (m_buffer == nullptr) return 0;
    if (resetFirst) reset();

    static constexpr size_t kChunkSize = 256;
    uint8_t chunk[kChunkSize];
    const size_t startCursor = m_cursor;

    int pending;
    while ((pending = src.available()) > 0) {
      // Cap the request at what is actually buffered: readBytes() blocks until
      // it has the full count or the stream times out, which would stall a
      // second per partial chunk on a socket.
      const size_t want =
          (static_cast<size_t>(pending) < kChunkSize) ? pending : kChunkSize;
      const size_t got = src.readBytes(chunk, want);
      if (got == 0) break;

      for (size_t i = 0; i < got; i++) {
        if (m_cursor >= m_capacity - 1) {
          m_overflowed = true;
          break;
        }
        const uint8_t b = chunk[i];
        if (filter == Filter::StripControl && b < 32) continue;
        m_buffer[m_cursor++] = b;
      }
      if (m_overflowed) break;
    }

    m_buffer[m_cursor] = 0;
    return m_cursor - startCursor;
  }

 private:
  uint8_t* m_buffer         = nullptr;
  size_t m_capacity         = 0;
  size_t m_cursor           = 0;
  bool m_overflowed         = false;
  SemaphoreHandle_t m_mutex = nullptr;
};
