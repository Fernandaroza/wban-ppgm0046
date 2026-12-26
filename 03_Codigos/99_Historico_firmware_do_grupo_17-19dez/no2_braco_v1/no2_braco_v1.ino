/* WBAN-PC arm node v1: raw sEMG + MPU-6050, ESP32 DevKit V1. */
#include <Arduino.h>
#include <BLE2902.h>
#include <BLEAdvertising.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Wire.h>
#include <string.h>

#include <string>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

constexpr char RUN_MODE[] = "OPERATION";  // READ or OPERATION
constexpr uint8_t NODE_ID = 2, TYPE_EMG = 2, TYPE_IMU = 1, TYPE_MASK = 0x06;
constexpr uint8_t PROTOCOL_VERSION = 2, FW_MAJOR = 1, FW_MINOR = 0, FW_PATCH = 0;
constexpr char DEVICE_NAME[] = "WBAN-N2";
constexpr int EMG_PIN = 34, SDA_PIN = 21, SCL_PIN = 22, LED_PIN = 2;
constexpr uint8_t MPU_ADDRESS = 0x68;
constexpr char NODE_SERVICE_UUID[] = "5742414e-0100-4661-7469-677565000000";
constexpr char IMU_UUID[] = "5742414e-0102-4661-7469-677565000000";
constexpr char EMG_UUID[] = "5742414e-0103-4661-7469-677565000000";
constexpr char CONTROL_UUID[] = "5742414e-0110-4661-7469-677565000000";
constexpr char INFO_UUID[] = "5742414e-0111-4661-7469-677565000000";
constexpr size_t HEADER = 9, MAX_PACKET = 244, QUEUE_DEPTH = 24;
constexpr uint8_t EMG_PER_PACKET = 100, IMU_PER_PACKET = 10;

enum class RunMode : uint8_t { READ, OPERATION, INVALID };
enum class State : uint8_t { IDLE, STREAMING };
enum Command : uint8_t { START = 0x01, STOP = 0x02 };
struct Packet {
  uint8_t data[MAX_PACKET];
  uint16_t len;
  uint8_t type;
};
struct Encoder {
  uint8_t type, width, per, count;
  uint16_t seq;
  uint32_t t0;
  uint8_t payload[MAX_PACKET - HEADER];
};

RunMode runMode;
volatile State state = State::IDLE;
volatile bool connected = false, restartAdv = false;
volatile uint32_t disconnectedAt = 0, generation = 0;
volatile bool faultImu = false;
QueueHandle_t txQueue, commandQueue;
SemaphoreHandle_t i2cMutex;
EventGroupHandle_t events;
constexpr EventBits_t STREAMING = BIT0;
BLECharacteristic *emgCharacteristic = nullptr, *imuCharacteristic = nullptr, *infoCharacteristic = nullptr;

RunMode parseMode() {
  return !strcmp(RUN_MODE, "READ")        ? RunMode::READ
         : !strcmp(RUN_MODE, "OPERATION") ? RunMode::OPERATION
                                          : RunMode::INVALID;
}
void put16(uint8_t *d, uint16_t v) {
  d[0] = v;
  d[1] = v >> 8;
}
void put32(uint8_t *d, uint32_t v) {
  for (uint8_t i = 0; i < 4; ++i) d[i] = v >> (8 * i);
}
bool i2cWrite(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool i2cRead(uint8_t a, uint8_t r, uint8_t *d, uint8_t n) {
  Wire.beginTransmission(a);
  Wire.write(r);
  if (Wire.endTransmission(false) || Wire.requestFrom(a, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) d[i] = Wire.read();
  return true;
}
bool mpuInit() {
  uint8_t id = 0;
  return i2cRead(MPU_ADDRESS, 0x75, &id, 1) && i2cWrite(MPU_ADDRESS, 0x6b, 0x01) && i2cWrite(MPU_ADDRESS, 0x1a, 0x03) &&
         i2cWrite(MPU_ADDRESS, 0x19, 0x09) && i2cWrite(MPU_ADDRESS, 0x1b, 0) && i2cWrite(MPU_ADDRESS, 0x1c, 0);
}
void mpuSleep(bool asleep) { i2cWrite(MPU_ADDRESS, 0x6b, asleep ? 0x41 : 0x01); }
bool mpuRead(int16_t out[6]) {
  uint8_t b[14];
  if (!i2cRead(MPU_ADDRESS, 0x3b, b, 14)) return false;
  for (uint8_t i = 0; i < 3; ++i) {
    out[i] = int16_t((b[2 * i] << 8) | b[2 * i + 1]);
    out[i + 3] = int16_t((b[2 * i + 8] << 8) | b[2 * i + 9]);
  }
  return true;
}
void streamInit(Encoder &s, uint8_t t, uint8_t w, uint8_t p) {
  s.type = t;
  s.width = w;
  s.per = p;
  s.seq = 0;
  s.count = 0;
  s.t0 = 0;
}
void streamReset(Encoder &s) {
  s.seq = 0;
  s.count = 0;
}
void flush(Encoder &s) {
  if (!s.count) return;
  Packet p{};
  p.data[0] = NODE_ID;
  p.data[1] = s.type;
  put16(p.data + 2, s.seq++);
  put32(p.data + 4, s.t0);
  p.data[8] = s.count;
  memcpy(p.data + HEADER, s.payload, size_t(s.count) * s.width);
  p.len = HEADER + size_t(s.count) * s.width;
  p.type = s.type;
  xQueueSend(txQueue, &p, 0);
  s.count = 0;
}
void add(Encoder &s, const uint8_t *d, uint32_t t) {
  if (!s.count) s.t0 = t;
  memcpy(s.payload + size_t(s.count) * s.width, d, s.width);
  if (++s.count == s.per) flush(s);
}
void updateInfo() {
  if (!infoCharacteristic) return;
  uint8_t f = state == State::STREAMING ? 0x02 : 0;
  uint8_t d[8] = {PROTOCOL_VERSION, NODE_ID, TYPE_MASK, f, FW_MAJOR, FW_MINOR, FW_PATCH, 0};
  infoCharacteristic->setValue(d, sizeof(d));
}
void sensorsSleep() {
  xSemaphoreTake(i2cMutex, portMAX_DELAY);
  if (!faultImu) mpuSleep(true);
  xSemaphoreGive(i2cMutex);
}
void sensorsWake() {
  xSemaphoreTake(i2cMutex, portMAX_DELAY);
  if (!faultImu) mpuSleep(false);
  xSemaphoreGive(i2cMutex);
  vTaskDelay(pdMS_TO_TICKS(50));
}
void post(Command c) {
  uint8_t b = c;
  xQueueSend(commandQueue, &b, 0);
}

void taskState(void *) {
  uint8_t c;
  for (;;)
    if (xQueueReceive(commandQueue, &c, portMAX_DELAY) == pdTRUE) {
      if (c == START && state != State::STREAMING && (runMode == RunMode::READ || connected)) {
        xEventGroupClearBits(events, STREAMING);
        xQueueReset(txQueue);
        ++generation;
        sensorsWake();
        state = State::STREAMING;
        updateInfo();
        xEventGroupSetBits(events, STREAMING);
      } else if (c == STOP && runMode == RunMode::OPERATION && state == State::STREAMING) {
        xEventGroupClearBits(events, STREAMING);
        vTaskDelay(pdMS_TO_TICKS(30));
        xQueueReset(txQueue);
        sensorsSleep();
        state = State::IDLE;
        updateInfo();
      }
    }
}
void taskAcquisition(void *) {
  Encoder emg, imu;
  streamInit(emg, TYPE_EMG, 2, EMG_PER_PACKET);
  streamInit(imu, TYPE_IMU, 12, IMU_PER_PACKET);
  uint32_t local = UINT32_MAX;
  for (;;) {
    xEventGroupWaitBits(events, STREAMING, pdFALSE, pdTRUE, portMAX_DELAY);
    if (local != generation) {
      streamReset(emg);
      streamReset(imu);
      local = generation;
    }
    uint32_t nextEmg = micros(), nextImu = nextEmg;
    while (xEventGroupGetBits(events) & STREAMING) {
      uint32_t now = micros();
      if (int32_t(now - nextEmg) >= 0) {
        uint16_t v = analogRead(EMG_PIN);
        uint8_t d[2];
        put16(d, v);
        add(emg, d, now);
        nextEmg += 1000;
      }
      if (int32_t(now - nextImu) >= 0) {
        int16_t v[6];
        xSemaphoreTake(i2cMutex, portMAX_DELAY);
        bool ok = !faultImu && mpuRead(v);
        xSemaphoreGive(i2cMutex);
        if (ok) {
          uint8_t d[12];
          for (uint8_t i = 0; i < 6; ++i) put16(d + 2 * i, uint16_t(v[i]));
          add(imu, d, now);
        }
        nextImu += 20000;
      }
      taskYIELD();
    }
  }
}
void taskTx(void *) {
  Packet p;
  for (;;)
    if (xQueueReceive(txQueue, &p, portMAX_DELAY) == pdTRUE && connected && state == State::STREAMING) {
      BLECharacteristic *c = p.type == TYPE_EMG ? emgCharacteristic : imuCharacteristic;
      if (c) {
        c->setValue(p.data, p.len);
        c->notify();
      }
      vTaskDelay(1);
    }
}
void taskLed(void *) {
  for (;;) {
    if (state != State::STREAMING && !faultImu) {
      digitalWrite(LED_PIN, LOW);
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    digitalWrite(LED_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(state == State::STREAMING ? 200 : 80));
    digitalWrite(LED_PIN, LOW);
    vTaskDelay(pdMS_TO_TICKS(state == State::STREAMING ? 800 : 1920));
  }
}
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { connected = true; }
  void onDisconnect(BLEServer *) override {
    connected = false;
    if (runMode == RunMode::OPERATION) post(STOP);
    disconnectedAt = millis();
    restartAdv = true;
  }
};
class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    if (!c->getLength()) return;
    uint8_t op = c->getData()[0];
    if (op == START && c->getLength() >= 5)
      post(START);
    else if (op == STOP)
      post(STOP);
  }
};
void beginBle() {
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(247);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *s = server->createService(NODE_SERVICE_UUID);
  emgCharacteristic = s->createCharacteristic(EMG_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  emgCharacteristic->addDescriptor(new BLE2902());
  imuCharacteristic = s->createCharacteristic(IMU_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  imuCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic *ctrl =
      s->createCharacteristic(CONTROL_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  ctrl->setCallbacks(new ControlCallbacks());
  infoCharacteristic = s->createCharacteristic(INFO_UUID, BLECharacteristic::PROPERTY_READ);
  updateInfo();
  s->start();
  const char m[] = {char(0xff), char(0xff), 'W', char(NODE_ID), char(TYPE_MASK)};
  BLEAdvertisementData ad;
  ad.setFlags(0x06);
  ad.setCompleteServices(BLEUUID(NODE_SERVICE_UUID));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ad.setManufacturerData(String(m));
  BLEAdvertisementData scan;
  scan.setName(String(DEVICE_NAME));
#else
  ad.setManufacturerData(std::string(m, sizeof(m)));
  BLEAdvertisementData scan;
  scan.setName(std::string(DEVICE_NAME));
#endif
  BLEAdvertising *a = BLEDevice::getAdvertising();
  a->setAdvertisementData(ad);
  a->setScanResponseData(scan);
  a->setScanResponse(true);
  a->setMinPreferred(24);
  a->setMaxPreferred(40);
  a->start();
}
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  runMode = parseMode();
  if (runMode == RunMode::INVALID)
    while (true) delay(1000);
  txQueue = xQueueCreate(QUEUE_DEPTH, sizeof(Packet));
  commandQueue = xQueueCreate(4, sizeof(uint8_t));
  i2cMutex = xSemaphoreCreateMutex();
  events = xEventGroupCreate();
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  analogReadResolution(12);
  analogSetPinAttenuation(EMG_PIN, ADC_11db);
  faultImu = !mpuInit();
  sensorsSleep();
  beginBle();
  xTaskCreatePinnedToCore(taskState, "state", 4096, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(taskAcquisition, "acq", 6144, nullptr, 4, nullptr, 1);
  xTaskCreatePinnedToCore(taskTx, "tx", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(taskLed, "led", 2048, nullptr, 1, nullptr, 1);
  Serial.printf("WBAN-N2 v1 mode=%s EMG=GPIO%d IMU=%s\n", RUN_MODE, EMG_PIN, faultImu ? "FAULT" : "ready");
  if (runMode == RunMode::READ) post(START);
}
void loop() {
  if (restartAdv && millis() - disconnectedAt >= 500) {
    restartAdv = false;
    BLEDevice::startAdvertising();
  }
  delay(100);
}
