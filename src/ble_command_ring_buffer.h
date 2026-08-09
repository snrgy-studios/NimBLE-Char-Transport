#pragma once

#include <string>

#include "Arduino.h"
#include "WString.h"

class BleCommandRingBuffer {
 private:
  uint8_t* buffer = nullptr;
  size_t size = 0;
  volatile size_t head = 0;
  volatile size_t tail = 0;

  SemaphoreHandle_t mutex = nullptr;

  class MutexGuard {
   private:
    SemaphoreHandle_t _mutex;

   public:
    explicit MutexGuard(SemaphoreHandle_t m) : _mutex(m) {
      // Wait forever to get the lock (standard mutex behavior)
      xSemaphoreTake(_mutex, portMAX_DELAY);
    }
    ~MutexGuard() { xSemaphoreGive(_mutex); }
    MutexGuard(const MutexGuard&) = delete;
    MutexGuard& operator=(const MutexGuard&) = delete;
  };

 public:
  BleCommandRingBuffer(const BleCommandRingBuffer&) = delete;
  BleCommandRingBuffer& operator=(const BleCommandRingBuffer&) = delete;

  BleCommandRingBuffer(size_t bufferSize) : size(bufferSize) {
    if (psramFound()) buffer = (uint8_t*)ps_malloc(size);
    if (!buffer) buffer = (uint8_t*)malloc(size);
    if (!buffer) size = 0;

    mutex = xSemaphoreCreateMutex();
  }

  ~BleCommandRingBuffer() {
    if (buffer) free(buffer);
    if (mutex) vSemaphoreDelete(mutex);
  }

  // Helper: Calculates used bytes (Thread-unsafe, must be called inside lock)
  size_t _availableData() const {
    if (head >= tail) return head - tail;
    return size - (tail - head);
  }

  // Helper: Calculates free space (Thread-unsafe, must be called inside lock)
  size_t _availableSpace() const { return size - 1 - _availableData(); }

  bool push(const std::string& data) {
    if (!buffer || size == 0) return false;
    size_t len = data.length();

    // LOCK ACQUIRED HERE
    MutexGuard guard(mutex);
    if (_availableSpace() < len + 2) {
      return false;
    }

    // 1. Write Length (2 bytes)
    buffer[head] = (uint8_t)(len & 0xFF);
    head = (head + 1) % size;
    buffer[head] = (uint8_t)((len >> 8) & 0xFF);
    head = (head + 1) % size;

    // 2. Write Data
    for (size_t i = 0; i < len; i++) {
      buffer[head] = (uint8_t)data[i];
      head = (head + 1) % size;
    }

    return true;
  }

  bool pop(String& out) {
    if (!buffer || size == 0) return false;

    // LOCK ACQUIRED HERE
    MutexGuard guard(mutex);

    if (head == tail) {
      return false;
    }

    // 1. Read Length
    uint16_t len = buffer[tail];
    tail = (tail + 1) % size;
    len |= (buffer[tail] << 8);
    tail = (tail + 1) % size;

    // 2. Read Data
    out = "";
    out.reserve(len);
    for (size_t i = 0; i < len; i++) {
      out += (char)buffer[tail];
      tail = (tail + 1) % size;
    }

    return true;
  }
};
