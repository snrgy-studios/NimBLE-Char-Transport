#pragma once

#include <cctype>
#include <cstring>
#include <functional>
#include <string>

#include "Arduino.h"
#include "NimBLEDevice.h"
#include "ble_command_ring_buffer.h"
#include "ble_response_buffer.h"

class BleControl {
 public:
  struct Config {
    std::string device_name;
    std::string service_uuid;
    std::string char_uuid;
    size_t response_buffer_size  = 16384;
    size_t ring_buffer_size      = 4096;
    size_t mtu_size              = 180;
    size_t max_tasks_per_loop    = 3;
    uint32_t loop_time_budget_ms = 45;
  };

  // Called from loop() per dequeued command. Receives the raw write payload —
  // the library does NOT parse url/json. The caller decides protocol on top.
  using RequestHandler = std::function<void(const String& raw)>;

  BleControl() = default;
  ~BleControl() { delete m_response_buffer; delete m_ring_buffer; }
  BleControl(const BleControl&) = delete;
  BleControl& operator=(const BleControl&) = delete;

  bool begin(const Config& cfg) {
    if (m_characteristic) return true;  // idempotent: already started

    m_cfg = cfg;
    m_response_buffer = new BleResponseBuffer(m_cfg.response_buffer_size);
    m_ring_buffer     = new BleCommandRingBuffer(m_cfg.ring_buffer_size);

    if (!m_response_buffer || m_response_buffer->capacity == 0) return false;

    NimBLEDevice::init(m_cfg.device_name);
    NimBLEDevice::setDeviceName(m_cfg.device_name);

    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    NimBLEService* service = server->createService(m_cfg.service_uuid);
    m_characteristic = service->createCharacteristic(
        m_cfg.char_uuid, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
                             NIMBLE_PROPERTY::NOTIFY);
    m_characteristic->setCallbacks(new CharCallbacks(this));
    service->start();

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(m_cfg.service_uuid);
    adv->setScanResponse(true);
    adv->setMinPreferred(0x06);
    adv->setName(m_cfg.device_name);
    NimBLEDevice::startAdvertising();
    return true;
  }

  void loop() {
    if (!m_ring_buffer || !m_on_request) return;
    int processed = 0;
    unsigned long start = millis();
    while (processed < (int)m_cfg.max_tasks_per_loop &&
           (millis() - start) < m_cfg.loop_time_budget_ms) {
      if (m_ring_buffer->pop(m_current_task)) {
        m_on_request(m_current_task);
        processed++;
      } else {
        break;
      }
    }
  }

  bool isReady() const { return m_characteristic != nullptr; }

  void onRequest(RequestHandler h) { m_on_request = std::move(h); }

  BleResponseBuffer& responseBuffer() { return *m_response_buffer; }

  void notifyJson(const String& json) {
    if (!m_characteristic) return;
    m_characteristic->setValue(json);
    m_characteristic->notify();
  }

  void notifyDataSize(size_t bytes) {
    notifyJson("{\"data_size\":" + String((uint32_t)bytes) + "}");
  }

  void notifyError(const String& msg) {
    notifyJson("{\"error\":\"" + msg + "\"}");
  }

  void notifyError(int code) {
    notifyJson("{\"error\":" + String(code) + "}");
  }

 private:
  Config m_cfg;
  BLECharacteristic* m_characteristic = nullptr;
  BleResponseBuffer* m_response_buffer = nullptr;
  BleCommandRingBuffer* m_ring_buffer = nullptr;
  RequestHandler m_on_request;
  String m_current_task;

  class CharCallbacks : public BLECharacteristicCallbacks {
    BleControl* ctrl;

    template <size_t N>
    static bool startsWith(const char* str, const char (&prefix)[N]) {
      return strncmp(str, prefix, N - 1) == 0;
    }

    struct ChunkRequest {
      bool valid = false;
      size_t start = 0;
      size_t end = 0;
    };

    static ChunkRequest parseChunkBounds(const char* ptr) {
      ChunkRequest req;
      char* pEnd;
      while (*ptr == ' ') ptr++;
      if (!isdigit((unsigned char)*ptr)) return req;
      req.start = strtoul(ptr, &pEnd, 10);
      if (*pEnd != ' ') return req;
      req.end = strtoul(pEnd + 1, nullptr, 10);
      req.valid = true;
      return req;
    }

   public:
    CharCallbacks(BleControl* c) : ctrl(c) {}

    void onWrite(NimBLECharacteristic* pChar) override {
      static constexpr char CMD_CHUNK[] = "/get_chunk_data";
      const std::string value = pChar->getValue();
      const char* raw = value.c_str();

      if (startsWith(raw, CMD_CHUNK)) {
        ChunkRequest chunk = parseChunkBounds(raw + sizeof(CMD_CHUNK) - 1);
        if (!chunk.valid) {
          pChar->setValue(String("{\"error\":\"invalid_syntax\"}"));
          pChar->notify();
          return;
        }
        size_t maxLen = ctrl->m_response_buffer->cursor;
        if (chunk.start >= maxLen) {
          pChar->setValue(String("{\"error\":\"bounds\"}"));
          pChar->notify();
          return;
        }
        if (chunk.end > maxLen) chunk.end = maxLen;
        size_t len = chunk.end - chunk.start;
        if (len > ctrl->m_cfg.mtu_size) len = ctrl->m_cfg.mtu_size;
        pChar->setValue(&ctrl->m_response_buffer->buffer[chunk.start], len);
        pChar->notify();
        return;
      }

      if (!ctrl->m_ring_buffer->push(value)) {
        pChar->setValue(String("{\"error\":\"queue_full\"}"));
        pChar->notify();
      }
    }
  };

  class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
      uint16_t newHandle = desc->conn_handle;
      for (auto handle : pServer->getPeerDevices()) {
        if (handle != newHandle) pServer->disconnect(handle);
      }
    }

    void onDisconnect(NimBLEServer* /*pServer*/) override {
      NimBLEDevice::startAdvertising();
    }
  };
};
