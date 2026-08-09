#pragma once

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <new>
#include <string>

#include "Arduino.h"
#include "NimBLEDevice.h"
#include "ble_command_ring_buffer.h"
#include "ble_response_buffer.h"

class BleControl {
 public:
  // Reserved command prefix used when Config::chunk_command is left alone.
  // Exposed so firmware and client can agree on one spelling.
  static const char* defaultChunkCommand() { return "/get_chunk_data"; }

  struct Config {
    std::string device_name;
    std::string service_uuid;
    std::string char_uuid;
    // Write prefix the library answers itself, as "<cmd> <start> <end>".
    // Anything not starting with it is queued for the request handler, so pick
    // something your own protocol will never send. Set it empty to disable the
    // built-in chunk server and route every write to the handler.
    std::string chunk_command   = defaultChunkCommand();
    size_t response_buffer_size = 16384;
    size_t ring_buffer_size     = 4096;
    // Upper bound on bytes returned per chunk. 0 (the default) derives it from
    // the connection's negotiated MTU, which is what NimBLE would truncate a
    // notification to anyway; a non-zero value caps it further.
    size_t mtu_size              = 0;
    size_t max_tasks_per_loop    = 3;
    uint32_t loop_time_budget_ms = 45;
    // Disconnect older peers when a new one connects.
    bool single_connection = true;
  };

  // Called from loop() per dequeued command. Receives the raw write payload —
  // the library does NOT parse url/json. The caller decides protocol on top.
  //
  // `data` is the exact bytes written, `len` their count. NUL is data, not a
  // terminator, so binary payloads survive intact; `data[len]` is set to 0 as a
  // convenience for handlers that want to treat text payloads as a C string.
  //
  // Runs while the response buffer's lock is held, so it may fill
  // responseBuffer() without racing a concurrent chunk read. Keep it short:
  // chunk requests arriving meanwhile are answered {"error":"busy"}.
  using RequestHandler = std::function<void(const char* data, size_t len)>;

  BleControl()                             = default;
  BleControl(const BleControl&)            = delete;
  BleControl& operator=(const BleControl&) = delete;

  // Detaches the GATT callbacks before the buffers are released, so a write
  // arriving during teardown hits NimBLE's default no-op rather than freed
  // memory. It does not deinit the stack — call NimBLEDevice::deinit(true)
  // yourself if you need the radio released too.
  ~BleControl() {
    if (m_characteristic == nullptr) return;

    NimBLEDevice::stopAdvertising();
    m_characteristic->setCallbacks(nullptr);
    NimBLEServer* server = NimBLEDevice::getServer();
    if (server != nullptr) server->setCallbacks(nullptr, false);
    m_characteristic = nullptr;
  }

  bool begin(const Config& cfg) {
    if (m_characteristic) return true;  // idempotent: already started

    // Allocate into locals first so a partial failure leaves nothing behind and
    // begin() can be retried without leaking.
    std::unique_ptr<BleResponseBuffer> response(
        new (std::nothrow) BleResponseBuffer(cfg.response_buffer_size));
    if (!response || !response->isValid()) return false;

    std::unique_ptr<BleCommandRingBuffer> ring(
        new (std::nothrow) BleCommandRingBuffer(cfg.ring_buffer_size));
    if (!ring || !ring->isValid()) return false;

    m_cfg = cfg;

    NimBLEDevice::init(m_cfg.device_name);
    NimBLEDevice::setDeviceName(m_cfg.device_name);

    NimBLEServer* server = NimBLEDevice::createServer();
    if (server == nullptr) return false;
    // false: the callbacks are a member of this object, not the server's to
    // free
    server->setCallbacks(&m_server_cb, false);

    NimBLEService* service = server->createService(m_cfg.service_uuid);
    if (service == nullptr) return false;

    NimBLECharacteristic* characteristic = service->createCharacteristic(
        m_cfg.char_uuid, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
                             NIMBLE_PROPERTY::NOTIFY);
    if (characteristic == nullptr) return false;
    characteristic->setCallbacks(&m_char_cb);

    if (!service->start()) return false;

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(m_cfg.service_uuid);
    adv->setScanResponse(true);
    adv->setMinPreferred(0x06);
    adv->setName(m_cfg.device_name);
    NimBLEDevice::startAdvertising();

    // Publish last: m_characteristic doubles as the "ready" flag that the write
    // callback and isReady() test.
    m_response_buffer = std::move(response);
    m_ring_buffer     = std::move(ring);
    m_characteristic  = characteristic;
    return true;
  }

  // Drains queued commands into the request handler. Returns how many ran.
  size_t loop() {
    if (!m_ring_buffer || !m_response_buffer || !m_on_request) return 0;

    size_t processed          = 0;
    const unsigned long start = millis();

    while (processed < m_cfg.max_tasks_per_loop) {
      // Budget is checked after the first command so one always makes progress.
      if (processed > 0 && (millis() - start) >= m_cfg.loop_time_budget_ms) {
        break;
      }

      // Held across the handler so a /get_chunk_data landing on the host task
      // mid-refill cannot observe a half-written payload.
      BleResponseBuffer::Lock lock(*m_response_buffer);

      const size_t len = m_ring_buffer->pop(m_task_buf, kMaxCommandSize);
      if (len == 0) break;

      m_task_buf[len] = 0;
      m_on_request(reinterpret_cast<const char*>(m_task_buf), len);
      processed++;
    }
    return processed;
  }

  bool isReady() const { return m_characteristic != nullptr; }

  // The prefix this instance reserves; empty when the chunk server is disabled.
  const std::string& chunkCommand() const { return m_cfg.chunk_command; }

  void onRequest(RequestHandler h) { m_on_request = std::move(h); }

  // Only valid once begin() has returned true.
  BleResponseBuffer& responseBuffer() { return *m_response_buffer; }

  // Send bytes as a notification. Unlike setValue() + notify(), this leaves the
  // characteristic's readable value alone, so concurrent senders on different
  // tasks cannot clobber each other's payload.
  void notifyRaw(const uint8_t* data, size_t len) {
    if (!m_characteristic || data == nullptr) return;
    m_characteristic->notify(data, len);
  }

  void notifyJson(const String& json) {
    notifyRaw(reinterpret_cast<const uint8_t*>(json.c_str()), json.length());
  }

  void notifyDataSize(size_t bytes) {
    char buf[40];
    notifyFormatted(buf, sizeof(buf), "{\"data_size\":%lu}",
                    static_cast<unsigned long>(bytes));
  }

  void notifyError(const char* msg) {
    char buf[96];
    notifyFormatted(buf, sizeof(buf), "{\"error\":\"%s\"}", msg ? msg : "");
  }

  void notifyError(const String& msg) { notifyError(msg.c_str()); }

  void notifyError(int code) {
    char buf[32];
    notifyFormatted(buf, sizeof(buf), "{\"error\":%d}", code);
  }

 private:
  static constexpr size_t kMaxCommandSize =
      BleCommandRingBuffer::kMaxRecordSize;
  // ATT default MTU (23) minus the 3-byte notification header.
  static constexpr size_t kFallbackChunkLimit = 20;

  class CharCallbacks : public NimBLECharacteristicCallbacks {
   public:
    explicit CharCallbacks(BleControl* c) : m_ctrl(c) {}

   private:
    BleControl* m_ctrl;

    // NimBLE invokes both onWrite overloads for every write, so only this one
    // is overridden — implementing both would process each command twice.
    void onWrite(NimBLECharacteristic* pChar,
                 ble_gap_conn_desc* desc) override {
      if (!m_ctrl->isReady()) return;

      const NimBLEAttValue value = pChar->getValue();
      const size_t len           = value.length();

      // m_cfg is written once in begin() and published before isReady() turns
      // true, so reading it from the host task needs no lock.
      const std::string& cmd = m_ctrl->m_cfg.chunk_command;
      const size_t cmdLength = cmd.size();

      // An empty prefix would match every write, so it means "disabled".
      if (cmdLength > 0 && len >= cmdLength &&
          memcmp(value.data(), cmd.data(), cmdLength) == 0) {
        serveChunk(value.c_str() + cmdLength, desc);
        return;
      }

      if (!m_ctrl->m_ring_buffer->push(value.data(), len)) {
        m_ctrl->notifyError("queue_full");
      }
    }

    void serveChunk(const char* args, ble_gap_conn_desc* desc) {
      const ble_detail::ChunkRequest req = ble_detail::parseChunkBounds(args);
      if (req.result == ble_detail::ChunkParse::Syntax) {
        m_ctrl->notifyError("invalid_syntax");
        return;
      }
      if (req.result == ble_detail::ChunkParse::Range) {
        m_ctrl->notifyError("range");
        return;
      }

      // Try-lock: this runs on the NimBLE host task, which must never block on
      // application code that might be reading a file.
      BleResponseBuffer::Lock lock(*m_ctrl->m_response_buffer, 0);
      if (!lock.held()) {
        m_ctrl->notifyError("busy");
        return;
      }

      const size_t filled = m_ctrl->m_response_buffer->size();
      if (req.start >= filled) {
        m_ctrl->notifyError("bounds");
        return;
      }

      const size_t len = ble_detail::clampChunkLength(
          req.start, req.end, filled, m_ctrl->chunkLimit(desc));

      m_ctrl->notifyRaw(m_ctrl->m_response_buffer->data() + req.start, len);
    }
  };

  class ServerCallbacks : public NimBLEServerCallbacks {
   public:
    explicit ServerCallbacks(BleControl* c) : m_ctrl(c) {}

   private:
    BleControl* m_ctrl;

    void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
      if (!m_ctrl->m_cfg.single_connection) return;

      const uint16_t keep = desc->conn_handle;
      for (uint16_t handle : pServer->getPeerDevices()) {
        if (handle != keep) pServer->disconnect(handle);
      }
    }

    void onDisconnect(NimBLEServer* /*pServer*/) override {
      NimBLEDevice::startAdvertising();
    }
  };

  // Largest payload this connection can carry in one notification.
  size_t chunkLimit(ble_gap_conn_desc* desc) const {
    size_t limit = 0;

    NimBLEServer* server = NimBLEDevice::getServer();
    if (server != nullptr && desc != nullptr) {
      const uint16_t mtu = server->getPeerMTU(desc->conn_handle);
      if (mtu > 3) limit = static_cast<size_t>(mtu - 3);
    }
    if (limit == 0) limit = kFallbackChunkLimit;

    if (m_cfg.mtu_size != 0 && m_cfg.mtu_size < limit) limit = m_cfg.mtu_size;
    return limit;
  }

  void notifyFormatted(char* buf, size_t cap, const char* fmt, ...)
      __attribute__((format(printf, 4, 5))) {
    va_list args;
    va_start(args, fmt);
    const int n = vsnprintf(buf, cap, fmt, args);
    va_end(args);
    if (n <= 0) return;

    const size_t len = (static_cast<size_t>(n) < cap) ? n : cap - 1;
    notifyRaw(reinterpret_cast<const uint8_t*>(buf), len);
  }

  Config m_cfg;
  NimBLECharacteristic* m_characteristic = nullptr;
  std::unique_ptr<BleResponseBuffer> m_response_buffer;
  std::unique_ptr<BleCommandRingBuffer> m_ring_buffer;
  RequestHandler m_on_request;
  CharCallbacks m_char_cb{this};
  ServerCallbacks m_server_cb{this};
  // Staging for the command currently being dispatched. Sized so pop() can
  // never find a record too large, plus one byte for the courtesy NUL.
  uint8_t m_task_buf[kMaxCommandSize + 1];
};
