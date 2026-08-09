# NimBLE-Char-Transport

Wrapper for NimBLE to transport data as chunks via Bluetooth.

A BLE peripheral exposes one GATT characteristic (READ | WRITE | NOTIFY). Clients
write requests to it; the device answers with a notification. Responses larger
than the negotiated MTU are staged in a buffer and pulled by the client in
chunks. The library owns the transport only — it never parses your payloads, so
the request format and the application protocol are entirely yours.

Depends on [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) 2.5.1 or
newer. For NimBLE 1.4.3 use the `main` branch — 2.x reworked the callback
signatures this library overrides, so the two are not interchangeable.

Extended advertising is not supported; building with
`CONFIG_BT_NIMBLE_EXT_ADV` fails with a clear `#error` rather than a type
mismatch deep in the stack.

Header-only; ESP32 / Arduino framework.

## Usage

```cpp
#include <ble_control.h>

BleControl ble;

void setup() {
  BleControl::Config cfg;
  cfg.device_name  = "my-device";
  cfg.service_uuid = "6E400004-B5A3-F393-E0A9-E50E24DCCA9E";
  cfg.char_uuid    = "6E400005-B5A3-F393-E0A9-E50E24DCCA9E";

  ble.onRequest([](const char* data, size_t len) {
    // Runs on the main loop, never in the BLE callback.
    auto& buf = ble.responseBuffer();
    buf.reset();
    buf.print("{\"hello\":\"world\"}");
    ble.notifyDataSize(buf.size());   // tells the client how much to fetch
  });

  if (!ble.begin(cfg)) {
    // Allocation failed — the buffers below are sized in bytes of heap.
    Serial.println("BLE transport failed to start");
  }
}

void loop() {
  ble.loop();   // drains the queue, calls onRequest per command
}
```

The client must **subscribe to notifications** (write the CCCD). NimBLE silently
drops notifications to a peer that hasn't, so replies would vanish without a
visible error.

### Config

| Field | Default | Meaning |
| --- | --- | --- |
| `device_name` | — | BLE advertised name |
| `service_uuid` | — | GATT service UUID |
| `char_uuid` | — | GATT characteristic UUID |
| `chunk_command` | `/get_chunk_data` | reserved write prefix; empty disables it |
| `response_buffer_size` | 16384 | staging buffer for outgoing payloads |
| `ring_buffer_size` | 4096 | inbound command queue |
| `mtu_size` | 0 | max bytes per chunk; 0 derives it from the negotiated MTU |
| `max_tasks_per_loop` | 3 | commands drained per `loop()` call |
| `loop_time_budget_ms` | 45 | time budget per `loop()` call |
| `single_connection` | true | drop older peers when a new one connects |

Both buffers prefer PSRAM and fall back to internal RAM, where the 20 KB of
defaults is a sizeable slice of an ESP32's heap — size them down if you are
tight. `begin()` returns `false` if either allocation fails; check it.

`ring_buffer_size` is rounded **down** to a power of two, so the library never
allocates more than you asked for.

## Wire protocol

Everything a client writes is queued and handed to `onRequest` verbatim, with one
reserved command handled inside the library:

```
/get_chunk_data <start> <end>
```

Returns `response_buffer[start, end)` — half-open, so `end` must be greater than
`start` — capped at the per-chunk limit, as a notification. The range is clamped
to the amount of data actually staged, so a read can never run past it.

The prefix is `Config::chunk_command`, so you can rename it to match whatever
your client library sends:

```cpp
cfg.chunk_command = "$chunk";        // client writes "$chunk 0 180"
cfg.chunk_command = "";              // no reserved command at all
```

`BleControl::defaultChunkCommand()` returns the built-in spelling, and
`chunkCommand()` reads back what an instance is using. The match is a plain
prefix test on the raw write, so pick something your own protocol never sends.
An empty string disables the built-in chunk server and routes every write to
your handler — you then serve ranges yourself out of `responseBuffer()`.

| Reply | Cause |
| --- | --- |
| `{"error":"invalid_syntax"}` | a bound is missing or not a number |
| `{"error":"range"}` | `end <= start` |
| `{"error":"bounds"}` | `start` is at or past the staged length |
| `{"error":"busy"}` | a request handler is mid-refill; retry |
| `{"error":"queue_full"}` | the inbound queue has no room |

The typical exchange is: client writes a request → handler fills
`responseBuffer()` and calls `notifyDataSize(n)` → client reads `n` bytes with
successive `/get_chunk_data` calls.

Helpers for replying: `notifyRaw(const uint8_t*, size_t, connHandle)`,
`notifyJson(String)`, `notifyDataSize(size_t, connHandle)`,
`notifyError(const char*, connHandle)`, `notifyError(int, connHandle)`. All send
without overwriting the characteristic's readable value, so concurrent senders on
different tasks cannot clobber each other.

`connHandle` is optional and defaults to every subscriber. The built-in chunk
server passes the requesting peer's handle, so its replies and errors go only to
the client that asked.

### Payloads are raw bytes

`onRequest` receives `(const char* data, size_t len)`. NUL is data, not a
terminator, so binary payloads arrive intact — use `len`, not `strlen`. As a
convenience `data[len]` is set to `0`, so text payloads can still be handed
straight to `strcmp`, `strtoul` or a JSON parser.

## Concurrency

Writes arrive on the NimBLE host task; `loop()` drains them on your task, so
handlers never run in a BLE callback.

The response buffer is shared between those two tasks and is mutex-protected.
`loop()` holds the lock across your handler, so a `/get_chunk_data` arriving
mid-refill cannot observe a half-written payload. The BLE side takes the lock
with a zero timeout and answers `{"error":"busy"}` rather than blocking the host
task — so **keep handlers short**, or clients will see `busy` and have to retry.

## Components

- `ble_control.h` — `BleControl`, the peripheral, GATT callbacks and chunk server.
- `ble_response_buffer.h` — `BleResponseBuffer`, a `Print`-derived staging buffer
  (PSRAM when available). `loadFromStream()` drains any `Stream` into it, so a
  file or socket can be shipped without an intermediate copy. It defaults to
  `Filter::StripControl`, which drops every byte below `0x20` to minify JSON;
  pass `Filter::None` for binary data.
- `ble_command_ring_buffer.h` — `BleCommandRingBuffer`, a task-safe (not
  ISR-safe) queue of length-prefixed byte records.
- `ble_internal.h` — shared internals: scoped mutex, PSRAM-preferring allocator,
  chunk-range parsing. Not part of the public API.

## Tests

`test/native/` covers the two framework-independent pieces — the ring buffer's
index arithmetic and the `/get_chunk_data` bounds logic — by compiling the real
headers against host shims. No hardware needed:

```sh
./test/native/run.sh
```

Runs under ASan and UBSan with `-Werror`.

## Suggested NimBLE options

Optional. The library works with NimBLE's defaults; these just trim flash and
raise the chunk size for a peripheral-only device:

```ini
build_flags =
  -D CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU=256
  -D CONFIG_BT_NIMBLE_ROLE_CENTRAL_DISABLED    ; peripheral only, saves ~7kB
  -D CONFIG_BT_NIMBLE_ROLE_OBSERVER_DISABLED   ; no scanning, saves ~26kB
```

Chunk size follows the negotiated MTU automatically; set `Config::mtu_size` only
if you want a lower cap.

## License

MIT
