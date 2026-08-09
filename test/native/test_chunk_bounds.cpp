// Regression tests for the /get_chunk_data range handling.
//
// Before these bounds were enforced, an inverted or malformed range underflowed
// `end - start` into a huge size_t. The subsequent clamp used the per-chunk MTU
// limit rather than the staged length, so the reply was always `limit` bytes
// read from `start` regardless of how much data existed — leaking stale buffer
// contents, and reading past the allocation entirely when the staged length was
// near the buffer capacity.

#include "ble_internal.h"

#include "check.h"

using ble_detail::ChunkParse;
using ble_detail::ChunkRequest;
using ble_detail::clampChunkLength;
using ble_detail::parseChunkBounds;

int main() {
  // --- well-formed ranges ---
  {
    const ChunkRequest r = parseChunkBounds(" 0 180");
    CHECK(r.result == ChunkParse::Ok);
    CHECK(r.start == 0);
    CHECK(r.end == 180);
  }
  {
    const ChunkRequest r = parseChunkBounds("   12    34  ");
    CHECK(r.result == ChunkParse::Ok);
    CHECK(r.start == 12);
    CHECK(r.end == 34);
  }

  // --- malformed input is a syntax error, never a range ---
  CHECK(parseChunkBounds("").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds("   ").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds(" 100").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds(" 100 ").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds(" abc def").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds(" -5 10").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds(" 100 x").result == ChunkParse::Syntax);  // was: end=0
  CHECK(parseChunkBounds(" 5x 10").result == ChunkParse::Syntax);
  CHECK(parseChunkBounds(nullptr).result == ChunkParse::Syntax);

  // --- inverted and empty ranges are rejected, not underflowed ---
  CHECK(parseChunkBounds(" 100 50").result == ChunkParse::Range);
  CHECK(parseChunkBounds(" 100 0").result == ChunkParse::Range);
  CHECK(parseChunkBounds(" 7 7").result == ChunkParse::Range);
  CHECK(parseChunkBounds(" 0 0").result == ChunkParse::Range);

  // --- clamp: normal in-range read ---
  CHECK(clampChunkLength(0, 100, 1000, 180) == 100);
  CHECK(clampChunkLength(50, 100, 1000, 180) == 50);

  // --- clamp: end beyond the staged data is truncated to it ---
  CHECK(clampChunkLength(0, 5000, 1000, 4096) == 1000);
  CHECK(clampChunkLength(900, 5000, 1000, 4096) == 100);

  // --- clamp: the MTU limit applies on top ---
  CHECK(clampChunkLength(0, 5000, 1000, 180) == 180);

  // --- clamp: never reads past the staged data, whatever the peer asks ---
  // This is the heap over-read. capacity 16384, cursor 16383, limit 180:
  // the old code returned 180 bytes from offset 16300, i.e. 96 past the end.
  CHECK(clampChunkLength(16300, 10, 16383, 180) == 0);
  CHECK(clampChunkLength(16300, 20000, 16383, 180) == 83);
  CHECK(clampChunkLength(16382, 20000, 16383, 180) == 1);

  // --- clamp: stale-data leak past the cursor ---
  // cursor 100, limit 180: the old code returned bytes [50, 230) — 130 bytes of
  // whatever the previous response left behind.
  CHECK(clampChunkLength(50, 0, 100, 180) == 0);
  CHECK(clampChunkLength(50, 60, 100, 180) == 10);
  CHECK(clampChunkLength(50, 100, 100, 180) == 50);

  // --- clamp: degenerate inputs yield nothing rather than a huge length ---
  CHECK(clampChunkLength(100, 200, 100, 180) == 0);  // start == filled
  CHECK(clampChunkLength(200, 300, 100, 180) == 0);  // start > filled
  CHECK(clampChunkLength(0, 100, 0, 180) == 0);      // nothing staged
  CHECK(clampChunkLength(10, 5, 100, 180) == 0);     // inverted
  CHECK(clampChunkLength(10, 10, 100, 180) == 0);    // empty

  // --- exhaustive: the result can never exceed what is actually staged ---
  for (size_t filled = 0; filled <= 40; filled++) {
    for (size_t start = 0; start <= 45; start++) {
      for (size_t end = 0; end <= 45; end++) {
        for (size_t limit = 1; limit <= 8; limit++) {
          const size_t len = clampChunkLength(start, end, filled, limit);
          CHECK(len <= limit);
          if (len > 0) {
            CHECK(start < filled);
            CHECK(start + len <= filled);
          }
        }
      }
    }
  }

  return checkReport("chunk_bounds");
}
