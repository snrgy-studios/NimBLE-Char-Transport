#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "Arduino.h"
#include "Print.h"
#include "Stream.h"

class BleResponseBuffer : public Print {
 public:
  uint8_t* buffer = nullptr;
  size_t capacity = 0;
  size_t cursor = 0;

  BleResponseBuffer(const BleResponseBuffer&) = delete;
  BleResponseBuffer& operator=(const BleResponseBuffer&) = delete;

  BleResponseBuffer(size_t size) : capacity(size) {
    if (psramFound()) {
      buffer = (uint8_t*)ps_malloc(capacity);
    }
    if (buffer == nullptr) {
      buffer = (uint8_t*)malloc(capacity);
    }
    if (buffer == nullptr) {
      capacity = 0;
    } else {
      buffer[0] = 0;
    }
  }

  ~BleResponseBuffer() {
    if (buffer) free(buffer);
  }

  void reset() {
    cursor = 0;
    if (capacity > 0) buffer[0] = 0;
  }

  size_t write(uint8_t c) override {
    if (capacity == 0) return 0;
    if (cursor < capacity - 1) {
      buffer[cursor++] = c;
      buffer[cursor] = 0;  // Null-terminate continuously
      return 1;
    }
    return 0;
  }

  size_t write(const uint8_t* buf, size_t size) override {
    if (capacity == 0) return 0;
    size_t available = (capacity - 1) - cursor;
    if (size > available) size = available;
    if (size > 0) {
      memcpy(&buffer[cursor], buf, size);
      cursor += size;
      buffer[cursor] = 0;
      return size;
    }
    return 0;
  }

  // Drain a byte stream into the buffer, skipping ASCII control chars (\r\n\t)
  // for JSON minification. Caller owns the stream (open/close). Returns true
  // if anything was read. The library stays FS-agnostic — pass File, Serial,
  // WiFiClient, or any other Stream.
  bool loadFromStream(Stream& src, bool resetFirst = true) {
    if (resetFirst) reset();
    if (!buffer || capacity == 0) return false;

    const size_t chunkSize = 512;
    uint8_t chunk[chunkSize];
    bool any = false;

    while (src.available()) {
      size_t bytesRead = src.readBytes(chunk, chunkSize);
      if (bytesRead == 0) break;
      any = true;

      for (size_t i = 0; i < bytesRead; i++) {
        if (cursor >= capacity - 1) break;
        uint8_t b = chunk[i];
        if (b >= 32) buffer[cursor++] = b;  // skip \r \n \t
      }
      if (cursor >= capacity - 1) break;
    }

    buffer[cursor] = 0;
    return any;
  }
};