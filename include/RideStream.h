#pragma once
#include <Arduino.h>
#include <NimBLEDevice.h>
#include "Motion.h"

namespace ride {
// v1, little endian. One complete record fits even the minimum ATT MTU.
struct Record {
  uint32_t us;
  uint16_t seq;
  int16_t ax, ay, az, gx, gy, gz;
  uint8_t flags;
  int8_t forward;
};
static_assert(sizeof(Record) == 20);

constexpr uint32_t capacity = 2048; // ~10 seconds at 200 Hz
Record history[capacity];
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t head, cursor, generation, retained;
uint16_t subscriber = BLE_HS_CONN_HANDLE_NONE;
uint64_t ticket;
unsigned batch;
NimBLECharacteristic *data;

int16_t quantize(float f) {
  return int16_t(lroundf(fminf(32767, fmaxf(-32768, f))));
}

void capture(uint32_t us, const glove::Reading &r, unsigned sensor,
             glove::Mode mode, bool known, bool demo, float forward) {
  auto a = r.accelG * (sensor ? 8192.f : 4096.f);
  auto g = r.gyroDps * (sensor == 1 ? 1.f/0.035f : sensor == 2 ? 32.8f : 16.384f);
  Record rec{us, uint16_t(head), quantize(a.x), quantize(a.y), quantize(a.z),
             quantize(g.x), quantize(g.y), quantize(g.z),
             uint8_t(unsigned(mode) | sensor<<3 | unsigned(known)<<5 | unsigned(demo)<<6),
             int8_t(lroundf(fminf(127, fmaxf(-128, forward*100))))};
  portENTER_CRITICAL(&mux);
  history[head++ % capacity] = rec;
  if (retained < capacity) ++retained;
  portEXIT_CRITICAL(&mux);
}

class Link : public NimBLECharacteristicCallbacks, public NimBLEServerCallbacks {
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    portENTER_CRITICAL(&mux);
    batch = 0;
    subscriber = BLE_HS_CONN_HANDLE_NONE;
    ++generation;
    portEXIT_CRITICAL(&mux);
  }
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo &info, uint16_t state) override {
    portENTER_CRITICAL(&mux);
    subscriber = state & 1 ? info.getConnHandle() : BLE_HS_CONN_HANDLE_NONE;
    batch = 0;
    ++generation;
    portEXIT_CRITICAL(&mux);
  }
  void onWrite(NimBLECharacteristic *control, NimBLEConnInfo &info) override {
    auto request = control->getValue();
    if (request.size() != 8 && request.size() != 14) return;
    uint64_t key;
    memcpy(&key, request.data(), 8);
    if (!key) return;
    unsigned limit = (info.getMTU()-3) / sizeof(Record);
    portENTER_CRITICAL(&mux);
    if (subscriber == info.getConnHandle()) {
      cursor = head;
      if (key == ticket && request.size() == 14) {
        // Last received timestamp and sequence. If overwritten, drain the
        // oldest remaining data and let the receiver report the gap.
        cursor = head-retained;
        for (uint32_t i=1; i<=retained; ++i) {
          if (!memcmp(&history[(head-i)%capacity], request.data()+8, 6)) {
            cursor = head-i+1;
            break;
          }
        }
      } else {
        retained = 0;
      }
      ticket = key;
      batch = limit > 12 ? 12 : limit;
      ++generation;
    }
    portEXIT_CRITICAL(&mux);
  }
} link;

void run(void*) {
  if (!NimBLEDevice::init("Glove IMU")) {
    Serial.println("BLE init failed");
    vTaskDelete(nullptr);
    return;
  }
  NimBLEDevice::setMTU(247);
  auto server = NimBLEDevice::createServer();
  server->advertiseOnDisconnect(true);
  server->setCallbacks(&link, false);
  const char *uuid = "9a21f100-fb67-48e1-a035-cc7907acb031";
  auto service = server->createService(uuid);
  data = service->createCharacteristic("9a21f101-fb67-48e1-a035-cc7907acb031", NIMBLE_PROPERTY::NOTIFY);
  auto control = service->createCharacteristic("9a21f102-fb67-48e1-a035-cc7907acb031", NIMBLE_PROPERTY::WRITE);
  data->setCallbacks(&link);
  control->setCallbacks(&link);
  service->start();
  auto adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(uuid);
  adv->enableScanResponse(true); // UUID and full local name exceed 31 bytes together.
  adv->setName("Glove IMU");
  Serial.printf("BLE advertising=%d\n", adv->start());

  Record packet[12];
  uint32_t sentAt = 0;
  for (;;) {
    delay(3);
    uint32_t now = millis();
    portENTER_CRITICAL(&mux);
    auto id = subscriber;
    auto epoch = generation;
    if (head-cursor > retained) cursor = head-retained;
    unsigned count = head-cursor;
    if (count < batch && now-sentAt < 50) count = 0;
    if (count > batch) count = batch;
    for (unsigned i=0; i<count; ++i) packet[i] = history[(cursor+i)%capacity];
    portEXIT_CRITICAL(&mux);
    if (!count) { if (id == BLE_HS_CONN_HANDLE_NONE) delay(40); continue; }
    if (data->notify(reinterpret_cast<const uint8_t*>(packet), count*sizeof(Record), id)) {
      portENTER_CRITICAL(&mux);
      if (generation == epoch) cursor += count;
      portEXIT_CRITICAL(&mux);
      sentAt = now;
    } else delay(10);
  }
}
} // namespace ride
