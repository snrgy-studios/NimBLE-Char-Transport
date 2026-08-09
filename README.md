# NimBLE-Char-Transport

Wrapper for NimBLE to transport data as chunks via Bluetooth.

A BLE peripheral exposes one GATT characteristic (READ | WRITE | NOTIFY). Clients
write requests to it; the device answers with a notification. Responses larger
than the negotiated MTU are staged in a buffer and pulled by the client in
chunks. The library owns the transport only — it never parses your payloads, so
the request format and the application protocol are entirely yours.

Depends on [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) 1.4.3.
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

  ble.onRequest([](const String& raw) {
    // Runs on the main loop, never in the BLE callback.
    auto& buf = ble.responseBuffer();
    buf.reset();
    buf.print("{\"hello\":\"world\"}");
    ble.notifyDataSize(buf.cursor);   // tells the client how much to fetch
  });

  ble.begin(cfg);
}

void loop() {
  ble.loop();   // drains the queue, calls onRequest per command
}
```

### Config

| Field | Default | Meaning |
| --- | --- | --- |
| `device_name` | — | BLE advertised name |
| `service_uuid` | — | GATT service UUID |
| `char_uuid` | — | GATT characteristic UUID |
| `response_buffer_size` | 16384 | staging buffer for outgoing payloads |
| `ring_buffer_size` | 4096 | inbound command queue |
| `mtu_size` | 180 | max bytes returned per chunk read |
| `max_tasks_per_loop` | 3 | commands drained per `loop()` call |
| `loop_time_budget_ms` | 45 | time budget per `loop()` call |

## Wire protocol

Everything a client writes is queued and handed to `onRequest` verbatim, with one
reserved command handled inside the library:

```
/get_chunk_data <start> <end>
```

Returns `response_buffer[start..end)`, capped at `mtu_size` bytes, as a
notification. Errors come back as `{"error":"invalid_syntax"}`,
`{"error":"bounds"}` or `{"error":"queue_full"}`.

The typical exchange is: client writes a request → handler fills
`responseBuffer()` and calls `notifyDataSize(n)` → client reads `n` bytes with
successive `/get_chunk_data` calls.

Helpers for replying: `notifyJson(String)`, `notifyDataSize(size_t)`,
`notifyError(String)`, `notifyError(int)`.

## Components

- `ble_control.h` — `BleControl`, the peripheral, GATT callbacks and chunk server.
- `ble_response_buffer.h` — `BleResponseBuffer`, a `Print`-derived staging buffer
  (PSRAM when available). `loadFromStream()` drains any `Stream` into it while
  stripping ASCII control characters, so a file or socket can be shipped without
  an intermediate copy.
- `ble_command_ring_buffer.h` — `BleCommandRingBuffer`, mutex-protected
  length-prefixed queue. Writes arrive on the NimBLE host task; `loop()` drains
  them on your task, so handlers never run in a BLE callback.

## Suggested NimBLE options

Optional. The library works with NimBLE's defaults; these just trim flash and
raise the chunk size for a peripheral-only device:

```ini
build_flags =
  -D CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU=256
  -D CONFIG_BT_NIMBLE_ROLE_CENTRAL_DISABLED    ; peripheral only, saves ~7kB
  -D CONFIG_BT_NIMBLE_ROLE_OBSERVER_DISABLED   ; no scanning, saves ~26kB
```

Set `Config::mtu_size` to match the MTU you negotiate.

## License

MIT
