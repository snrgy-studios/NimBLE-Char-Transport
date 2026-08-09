// Exercises the shipped ble_command_ring_buffer.h against host shims for
// FreeRTOS and the ESP heap allocator. The index arithmetic (power-of-two
// masking, the two-span wrap-around copies, the reserved slot that separates
// full from empty) is the part that is impossible to inspect on target.

#include "ble_command_ring_buffer.h"

#include <string.h>

#include "check.h"

int main() {
  // --- rounding: floorPow2 must never exceed the request ---
  {
    BleCommandRingBuffer r(4096);
    CHECK(r.capacity() == 4096);
  }
  {
    BleCommandRingBuffer r(5000);
    CHECK(r.capacity() == 4096);
  }
  {
    BleCommandRingBuffer r(0);
    CHECK(!r.isValid());
    CHECK(r.capacity() == 0);
  }
  {
    BleCommandRingBuffer r(3);
    CHECK(!r.isValid());
  }

  // --- invalid buffer is a safe no-op ---
  {
    BleCommandRingBuffer r(0);
    uint8_t b[4] = {1, 2, 3, 4};
    CHECK(!r.push(b, 4));
    CHECK(r.pop(b, 4) == 0);
    CHECK(r.peekSize() == 0);
  }

  // --- basic round trip, binary payload with an embedded NUL ---
  {
    BleCommandRingBuffer r(64);
    const uint8_t in[5] = {'A', 'B', 0, 'C', 'D'};
    CHECK(r.push(in, 5));
    CHECK(r.peekSize() == 5);
    CHECK(r.available() == 7);  // 5 payload + 2 header
    uint8_t out[16] = {0};
    CHECK(r.pop(out, sizeof(out)) == 5);
    CHECK(memcmp(out, in, 5) == 0);  // NUL survived
    CHECK(r.available() == 0);
    CHECK(r.pop(out, sizeof(out)) == 0);  // now empty
  }

  // --- zero-length record is a valid record, distinct from "empty" ---
  {
    BleCommandRingBuffer r(64);
    CHECK(r.push(nullptr, 0));
    CHECK(r.available() == 2);
    uint8_t out[4];
    CHECK(r.pop(out, sizeof(out)) == 0);  // 0 bytes written...
    CHECK(r.available() == 0);            // ...but the record was consumed
  }

  // --- FIFO order and repeated wrap-around ---
  {
    BleCommandRingBuffer r(64);
    uint8_t out[64];
    for (int round = 0; round < 200; round++) {
      uint8_t a[7], b[11];
      memset(a, (uint8_t)round, sizeof(a));
      memset(b, (uint8_t)(round + 128), sizeof(b));
      CHECK(r.push(a, sizeof(a)));
      CHECK(r.push(b, sizeof(b)));
      CHECK(r.pop(out, sizeof(out)) == sizeof(a));
      CHECK(out[0] == (uint8_t)round && out[6] == (uint8_t)round);
      CHECK(r.pop(out, sizeof(out)) == sizeof(b));
      CHECK(out[0] == (uint8_t)(round + 128));
      CHECK(out[10] == (uint8_t)(round + 128));
    }
    CHECK(r.available() == 0);
  }

  // --- payload straddling the wrap point stays byte-exact ---
  {
    BleCommandRingBuffer r(64);
    uint8_t out[64];
    uint8_t filler[20];
    memset(filler, 0xAA, sizeof(filler));
    // Advance head/tail so the next record must split across the end.
    for (int i = 0; i < 5; i++) {
      CHECK(r.push(filler, 20));
      CHECK(r.pop(out, sizeof(out)) == 20);
    }
    uint8_t pattern[30];
    for (int i = 0; i < 30; i++) pattern[i] = (uint8_t)i;
    CHECK(r.push(pattern, 30));
    memset(out, 0, sizeof(out));
    CHECK(r.pop(out, sizeof(out)) == 30);
    CHECK(memcmp(out, pattern, 30) == 0);
  }

  // --- capacity boundary: usable space is capacity-1 ---
  {
    BleCommandRingBuffer r(64);
    uint8_t big[61];  // 61 + 2 header = 63 == capacity-1
    memset(big, 0x5A, sizeof(big));
    CHECK(r.push(big, 61));
    CHECK(r.available() == 63);
    uint8_t one[1] = {9};
    CHECK(!r.push(one, 1));  // genuinely full
    uint8_t out[64];
    CHECK(r.pop(out, sizeof(out)) == 61);
    CHECK(memcmp(out, big, 61) == 0);
  }
  {
    BleCommandRingBuffer r(64);
    uint8_t toobig[62];  // 62 + 2 = 64 > capacity-1
    CHECK(!r.push(toobig, 62));
    CHECK(r.available() == 0);
  }

  // --- oversize records rejected, not truncated ---
  {
    BleCommandRingBuffer r(4096);
    static uint8_t huge[BleCommandRingBuffer::kMaxRecordSize + 1];
    CHECK(!r.push(huge, sizeof(huge)));
    CHECK(r.push(huge, BleCommandRingBuffer::kMaxRecordSize));
  }

  // --- a record too big for the caller's dst is dropped, not left to block ---
  {
    BleCommandRingBuffer r(64);
    uint8_t in[20];
    memset(in, 7, sizeof(in));
    CHECK(r.push(in, 20));
    CHECK(r.push(in, 5));
    uint8_t small[10];
    CHECK(r.pop(small, sizeof(small)) == 0);  // dropped
    CHECK(r.pop(small, sizeof(small)) == 5);  // queue still usable
  }

  return checkReport("ring_buffer");
}
