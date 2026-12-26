/*
 * WBAN-PC wrist node v7 — ESP32 + MAX30102 + MPU-6050.
 *
 * READ starts sampling at boot (for the WBAN-PC dashboard diagnostic path).
 * OPERATION is session-controlled by wban-controller: START wakes sensors and
 * STOP/disconnect returns them to low energy while BLE stays discoverable.
 */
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
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3 && __has_include(<esp_pm.h>)
#include <esp_pm.h>
#define WBAN_HAS_PM 1
#else
#define WBAN_HAS_PM 0
#endif

constexpr char RUN_MODE[] = "OPERATION";  // "READ" or "OPERATION"
constexpr uint8_t NODE_ID = 1;
constexpr uint8_t TYPE_PPG = 0, TYPE_IMU = 1, TYPE_MASK = 0x03;
constexpr char DEVICE_NAME[] = "WBAN-N1-Pulso";
constexpr uint8_t PROTOCOL_VERSION = 2, FW_MAJOR = 0, FW_MINOR = 7, FW_PATCH = 0;
constexpr int SDA_PIN = 21, SCL_PIN = 22, LED_PIN = 2;
constexpr uint8_t MAX_ADDRESS = 0x57, MPU_ADDRESS = 0x68;
constexpr size_t HEADER_SIZE = 9, MAX_PACKET_SIZE = 244, TX_QUEUE_DEPTH = 24;
constexpr uint8_t PPG_BYTES = 8, PPG_PER_PACKET = 25;
constexpr uint8_t IMU_BYTES = 12, IMU_PER_PACKET = 10;
constexpr uint32_t PPG_PERIOD_US = 10000, IMU_PERIOD_US = 20000;
constexpr EventBits_t STREAMING_BIT = BIT0;

constexpr char NODE_SERVICE_UUID[] = "5742414e-0100-4661-7469-677565000000";
constexpr char PPG_UUID[] = "5742414e-0101-4661-7469-677565000000";
constexpr char IMU_UUID[] = "5742414e-0102-4661-7469-677565000000";
constexpr char CONTROL_UUID[] = "5742414e-0110-4661-7469-677565000000";
constexpr char INFO_UUID[] = "5742414e-0111-4661-7469-677565000000";
constexpr char DEVICE_INFO_UUID[] = "0000180a-0000-1000-8000-00805f9b34fb";

static_assert(HEADER_SIZE + PPG_BYTES * PPG_PER_PACKET <= MAX_PACKET_SIZE, "PPG frame too large");
static_assert(HEADER_SIZE + IMU_BYTES * IMU_PER_PACKET <= MAX_PACKET_SIZE, "IMU frame too large");

enum class RunMode : uint8_t { READ, OPERATION, INVALID };
enum class NodeState : uint8_t { INIT, IDLE, STARTING, STREAMING, STOPPING };
enum Command : uint8_t { START = 0x01, STOP = 0x02 };

struct WbanPacket {
  uint8_t data[MAX_PACKET_SIZE];
  uint16_t length;
  uint8_t type;
};
struct StreamEncoder {
  uint8_t type, bytesPerSample, samplesPerPacket, sampleCount;
  uint16_t sequence;
  uint32_t timestampUs;
  uint8_t payload[MAX_PACKET_SIZE - HEADER_SIZE];
};

RunMode runMode = RunMode::INVALID;
volatile NodeState nodeState = NodeState::INIT;
volatile bool bleConnected = false, restartAdvertising = false;
volatile uint32_t disconnectedAtMs = 0, sessionGeneration = 0, syncIdMs = 0;
volatile bool faultPpg = false, faultImu = false;
QueueHandle_t txQueue = nullptr, commandQueue = nullptr;
SemaphoreHandle_t i2cMutex = nullptr;
EventGroupHandle_t acquisitionEvents = nullptr;
BLECharacteristic *ppgCharacteristic = nullptr, *imuCharacteristic = nullptr;
BLECharacteristic *infoCharacteristic = nullptr;
BLEServer *bleServer = nullptr;
#if defined(CONFIG_BLUEDROID_ENABLED)
esp_bd_addr_t peerAddress{};
volatile bool peerAddressKnown = false;
#endif

RunMode parseRunMode() {
  if (!strcmp(RUN_MODE, "READ")) return RunMode::READ;
  if (!strcmp(RUN_MODE, "OPERATION")) return RunMode::OPERATION;
  return RunMode::INVALID;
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
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(a, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) d[i] = Wire.read();
  return true;
}

bool maxClearFifo() {
  return i2cWrite(MAX_ADDRESS, 0x04, 0) && i2cWrite(MAX_ADDRESS, 0x05, 0) &&
         i2cWrite(MAX_ADDRESS, 0x06, 0);
}
bool maxInit() {
  uint8_t id = 0, mode = 0;
  if (!i2cRead(MAX_ADDRESS, 0xff, &id, 1) || id != 0x15 || !i2cWrite(MAX_ADDRESS, 0x09, 0x40))
    return false;
  const uint32_t started = millis();
  do {
    delay(5);
    if (!i2cRead(MAX_ADDRESS, 0x09, &mode, 1)) return false;
  } while ((mode & 0x40) && millis() - started < 250);
  return !(mode & 0x40) && i2cWrite(MAX_ADDRESS, 0x08, 0x10) && i2cWrite(MAX_ADDRESS, 0x0a, 0x27) &&
         i2cWrite(MAX_ADDRESS, 0x0c, 0x24) && i2cWrite(MAX_ADDRESS, 0x0d, 0x24) && maxClearFifo() &&
         i2cWrite(MAX_ADDRESS, 0x09, 0x03);
}
bool maxSleeping(bool sleeping) {
  return i2cWrite(MAX_ADDRESS, 0x09, sleeping ? 0x83 : 0x03);
}
bool maxRestart() {
  for (uint8_t attempt = 0; attempt < 2; ++attempt) {
    if (!maxInit()) continue;
    delay(50);
    uint8_t p[3];
    if (i2cRead(MAX_ADDRESS, 0x04, p, 3) && ((p[0] - p[2]) & 0x1f)) return true;
  }
  return false;
}
int maxAvailable() {
  uint8_t p[3];
  if (!i2cRead(MAX_ADDRESS, 0x04, p, 3) || (p[1] & 0x1f)) {
    maxClearFifo();
    return -1;
  }
  return (p[0] - p[2]) & 0x1f;
}
bool maxRead(uint32_t &red, uint32_t &ir) {
  uint8_t b[6];
  if (!i2cRead(MAX_ADDRESS, 0x07, b, 6)) return false;
  red = ((uint32_t(b[0]) << 16) | (uint32_t(b[1]) << 8) | b[2]) & 0x3ffff;
  ir = ((uint32_t(b[3]) << 16) | (uint32_t(b[4]) << 8) | b[5]) & 0x3ffff;
  return true;
}

bool mpuInit() {
  uint8_t id = 0;
  if (!i2cRead(MPU_ADDRESS, 0x75, &id, 1) || !i2cWrite(MPU_ADDRESS, 0x6b, 0x01)) return false;
  delay(50);
  // WBAN-PC protocol: +/-2 g and +/-250 degrees/s.
  return i2cWrite(MPU_ADDRESS, 0x6c, 0) && i2cWrite(MPU_ADDRESS, 0x1a, 0x03) &&
         i2cWrite(MPU_ADDRESS, 0x19, 0x09) && i2cWrite(MPU_ADDRESS, 0x1b, 0) &&
         i2cWrite(MPU_ADDRESS, 0x1c, 0) && i2cWrite(MPU_ADDRESS, 0x38, 0x01);
}
bool mpuSleeping(bool sleeping) {
  return i2cWrite(MPU_ADDRESS, 0x6b, sleeping ? 0x41 : 0x01);
}
bool mpuRead(int16_t out[6]) {
  uint8_t status = 0, b[14];
  if (!i2cRead(MPU_ADDRESS, 0x3a, &status, 1) || !(status & 1) ||
      !i2cRead(MPU_ADDRESS, 0x3b, b, 14))
    return false;
  for (uint8_t i = 0; i < 3; ++i) {
    out[i] = int16_t((b[2 * i] << 8) | b[2 * i + 1]);
    out[i + 3] = int16_t((b[2 * i + 8] << 8) | b[2 * i + 9]);
  }
  return true;
}

void streamInit(StreamEncoder &s, uint8_t type, uint8_t width, uint8_t count) {
  s.type = type;
  s.bytesPerSample = width;
  s.samplesPerPacket = count;
  s.sequence = 0;
  s.sampleCount = 0;
  s.timestampUs = 0;
}
void streamReset(StreamEncoder &s) {
  s.sequence = 0;
  s.sampleCount = 0;
  s.timestampUs = 0;
}
void streamFlush(StreamEncoder &s) {
  if (!s.sampleCount) return;
  WbanPacket p{};
  p.data[0] = NODE_ID;
  p.data[1] = s.type;
  put16(p.data + 2, s.sequence++);
  put32(p.data + 4, s.timestampUs);
  p.data[8] = s.sampleCount;
  const size_t n = size_t(s.sampleCount) * s.bytesPerSample;
  memcpy(p.data + HEADER_SIZE, s.payload, n);
  p.length = HEADER_SIZE + n;
  p.type = s.type;
  xQueueSend(txQueue, &p, 0);
  s.sampleCount = 0;
}
void streamAdd(StreamEncoder &s, const uint8_t *sample, uint32_t ts) {
  if (!s.sampleCount) s.timestampUs = ts;
  memcpy(s.payload + size_t(s.sampleCount) * s.bytesPerSample, sample, s.bytesPerSample);
  if (++s.sampleCount == s.samplesPerPacket) streamFlush(s);
}

void sleepSensors() {
  xSemaphoreTake(i2cMutex, portMAX_DELAY);
  if (!faultPpg) maxSleeping(true);
  if (!faultImu) mpuSleeping(true);
  xSemaphoreGive(i2cMutex);
}
void updateNodeInfo() {
  if (!infoCharacteristic) return;
  const uint8_t flags = nodeState == NodeState::STREAMING ? 0x02 : 0x00;
  uint8_t info[8] = {PROTOCOL_VERSION, NODE_ID, TYPE_MASK, flags, FW_MAJOR, FW_MINOR, FW_PATCH, 0};
  infoCharacteristic->setValue(info, sizeof(info));
}
void requestConnectionProfile(bool streaming) {
#if defined(CONFIG_BLUEDROID_ENABLED)
  if (!bleServer || !peerAddressKnown) return;
  // Units are 1.25 ms. Idle permits up to one second between radio wakeups;
  // streaming restores a 30--50 ms, zero-latency collection profile.
  const uint16_t minInterval = streaming ? 24 : 80;
  const uint16_t maxInterval = streaming ? 40 : 160;
  const uint16_t latency = streaming ? 0 : 4;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  bleServer->requestConnParams(peerAddress, minInterval, maxInterval, latency, 400);
#else
  bleServer->updateConnParams(peerAddress, minInterval, maxInterval, latency, 400);
#endif
#endif
}
void wakeSensors() {
  xSemaphoreTake(i2cMutex, portMAX_DELAY);
  if (!faultImu && !mpuSleeping(false)) faultImu = true;
  if (!faultPpg) faultPpg = !maxRestart();
  xSemaphoreGive(i2cMutex);
  vTaskDelay(pdMS_TO_TICKS(50));
}

void taskAcquisition(void *) {
  StreamEncoder ppg, imu;
  streamInit(ppg, TYPE_PPG, PPG_BYTES, PPG_PER_PACKET);
  streamInit(imu, TYPE_IMU, IMU_BYTES, IMU_PER_PACKET);
  uint32_t localSession = UINT32_MAX;
  for (;;) {
    xEventGroupWaitBits(acquisitionEvents, STREAMING_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    if (localSession != sessionGeneration) {
      streamReset(ppg);
      streamReset(imu);
      localSession = sessionGeneration;
    }
    TickType_t wake = xTaskGetTickCount();
    uint8_t cycle = 0;
    while (xEventGroupGetBits(acquisitionEvents) & STREAMING_BIT) {
      vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
      if (!(xEventGroupGetBits(acquisitionEvents) & STREAMING_BIT)) break;
      ++cycle;
      xSemaphoreTake(i2cMutex, portMAX_DELAY);
      if (!faultPpg && cycle % 4 == 0) {
        const int available = maxAvailable();
        const uint32_t now = micros();
        for (int i = 0; i < available; ++i) {
          uint32_t red, ir;
          if (!maxRead(red, ir)) break;
          uint8_t s[8];
          put32(s, red);
          put32(s + 4, ir);
          streamAdd(ppg, s, now - uint32_t(available - 1 - i) * PPG_PERIOD_US);
        }
      }
      int16_t values[6];
      const bool ready = !faultImu && cycle % 4 == 0 && mpuRead(values);
      xSemaphoreGive(i2cMutex);
      if (ready) {
        uint8_t s[12];
        for (uint8_t i = 0; i < 6; ++i) put16(s + 2 * i, uint16_t(values[i]));
        streamAdd(imu, s, micros());
      }
    }
  }
}
void taskTx(void *) {
  WbanPacket p;
  for (;;)
    if (xQueueReceive(txQueue, &p, portMAX_DELAY) == pdTRUE && bleConnected &&
        nodeState == NodeState::STREAMING) {
      BLECharacteristic *c = p.type == TYPE_PPG ? ppgCharacteristic : imuCharacteristic;
      if (c) {
        c->setValue(p.data, p.length);
        c->notify();
      }
      vTaskDelay(1);
    }
}
void taskState(void *) {
  uint8_t command;
  for (;;)
    if (xQueueReceive(commandQueue, &command, portMAX_DELAY) == pdTRUE) {
      if (command == START) {
        if (nodeState == NodeState::STREAMING || (runMode == RunMode::OPERATION && !bleConnected))
          continue;
        nodeState = NodeState::STARTING;
        xEventGroupClearBits(acquisitionEvents, STREAMING_BIT);
        xQueueReset(txQueue);
        ++sessionGeneration;
        wakeSensors();
        nodeState = (!faultPpg || !faultImu) ? NodeState::STREAMING : NodeState::IDLE;
        if (nodeState == NodeState::STREAMING) xEventGroupSetBits(acquisitionEvents, STREAMING_BIT);
        updateNodeInfo();
        requestConnectionProfile(nodeState == NodeState::STREAMING);
      } else if (command == STOP && runMode == RunMode::OPERATION && nodeState != NodeState::IDLE) {
        nodeState = NodeState::STOPPING;
        xEventGroupClearBits(acquisitionEvents, STREAMING_BIT);
        vTaskDelay(pdMS_TO_TICKS(30));
        xQueueReset(txQueue);
        sleepSensors();
        nodeState = NodeState::IDLE;
        updateNodeInfo();
        requestConnectionProfile(false);
      }
    }
}
void taskLed(void *) {
  for (;;) {
    if (nodeState != NodeState::STREAMING && !faultPpg && !faultImu) {
      digitalWrite(LED_PIN, LOW);  // no idle LED drain
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    digitalWrite(LED_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(nodeState == NodeState::STREAMING ? 200 : 80));
    digitalWrite(LED_PIN, LOW);
    vTaskDelay(pdMS_TO_TICKS(nodeState == NodeState::STREAMING ? 800 : 1920));
  }
}
void postCommand(Command c) {
  if (commandQueue) {
    uint8_t b = c;
    xQueueSend(commandQueue, &b, 0);
  }
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    bleConnected = true;
    requestConnectionProfile(false);
  }
#if defined(CONFIG_BLUEDROID_ENABLED)
  void onConnect(BLEServer *, esp_ble_gatts_cb_param_t *param) override {
    memcpy(peerAddress, param->connect.remote_bda, sizeof(peerAddress));
    peerAddressKnown = true;
    bleConnected = true;
    requestConnectionProfile(false);
  }
#endif
  void onDisconnect(BLEServer *) override {
    bleConnected = false;
#if defined(CONFIG_BLUEDROID_ENABLED)
    peerAddressKnown = false;
#endif
    if (runMode == RunMode::OPERATION) postCommand(STOP);
    disconnectedAtMs = millis();
    restartAdvertising = true;
  }
};
class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    const uint8_t *d = c->getData();
    const size_t n = c->getLength();
    if (!n) return;
    if (d[0] == START && n >= 5) {
      syncIdMs =
          uint32_t(d[1]) | (uint32_t(d[2]) << 8) | (uint32_t(d[3]) << 16) | (uint32_t(d[4]) << 24);
      postCommand(START);
    } else if (d[0] == STOP)
      postCommand(STOP);
  }
};
void addDeviceInfo(BLEServer *server) {
  BLEService *s = server->createService(DEVICE_INFO_UUID);
  s->createCharacteristic("00002a29-0000-1000-8000-00805f9b34fb", BLECharacteristic::PROPERTY_READ)
      ->setValue("WBAN");
  s->createCharacteristic("00002a24-0000-1000-8000-00805f9b34fb", BLECharacteristic::PROPERTY_READ)
      ->setValue("N1-Pulso");
  s->createCharacteristic("00002a26-0000-1000-8000-00805f9b34fb", BLECharacteristic::PROPERTY_READ)
      ->setValue("0.7.0");
  s->start();
}
void beginBle() {
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(247);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());
  BLEService *service = bleServer->createService(NODE_SERVICE_UUID);
  ppgCharacteristic = service->createCharacteristic(PPG_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  ppgCharacteristic->addDescriptor(new BLE2902());
  imuCharacteristic = service->createCharacteristic(IMU_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  imuCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic *control = service->createCharacteristic(
      CONTROL_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  control->setCallbacks(new ControlCallbacks());
  infoCharacteristic = service->createCharacteristic(INFO_UUID, BLECharacteristic::PROPERTY_READ);
  updateNodeInfo();
  service->start();
  addDeviceInfo(bleServer);
  // Arduino-ESP32 2.x stores manufacturer data on BLEAdvertisementData, not
  // BLEAdvertising.  Keep the service UUID in the same raw advertisement so
  // Bleak's service filter and the WBAN-PC manufacturer-data matcher agree.
  const char manufacturerData[] = {char(0xff), char(0xff), 'W', char(NODE_ID), char(TYPE_MASK)};
  BLEAdvertisementData advertisementData;
  advertisementData.setFlags(0x06);
  advertisementData.setCompleteServices(BLEUUID(NODE_SERVICE_UUID));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  advertisementData.setManufacturerData(String(manufacturerData));
#else
  advertisementData.setManufacturerData(std::string(manufacturerData, sizeof(manufacturerData)));
#endif

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  // Preferred active collection interval: 30--50 ms.  The central remains
  // connected in idle; sensors, not the link, enter low power there.
  advertising->setMinPreferred(24);
  advertising->setMaxPreferred(40);
  advertising->setAdvertisementData(advertisementData);
  // Keep an explicit local-name fallback in the scan response for macOS,
  // where CoreBluetooth may hide manufacturer-specific advertisement data.
  BLEAdvertisementData scanResponseData;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  scanResponseData.setName(String(DEVICE_NAME));
#else
  scanResponseData.setName(std::string(DEVICE_NAME));
#endif
  advertising->setScanResponseData(scanResponseData);
  advertising->setScanResponse(true);
  advertising->start();
}
void enableIdlePowerManagement() {
#if WBAN_HAS_PM
  esp_pm_config_t cfg{};
  cfg.max_freq_mhz = 80;
  cfg.min_freq_mhz = 40;
  cfg.light_sleep_enable = true;
  if (esp_pm_configure(&cfg) != ESP_OK)
    Serial.println("WBAN-PC: automatic light sleep unavailable; sensor sleep remains enabled");
#else
  Serial.println("WBAN-PC: esp_pm unavailable; sensor sleep remains enabled");
#endif
}
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  runMode = parseRunMode();
  if (runMode == RunMode::INVALID)
    while (true) delay(1000);
  txQueue = xQueueCreate(TX_QUEUE_DEPTH, sizeof(WbanPacket));
  commandQueue = xQueueCreate(4, sizeof(uint8_t));
  i2cMutex = xSemaphoreCreateMutex();
  acquisitionEvents = xEventGroupCreate();
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  faultPpg = !maxInit();
  faultImu = !mpuInit();
  nodeState = NodeState::IDLE;
  sleepSensors();
  if (runMode == RunMode::OPERATION) enableIdlePowerManagement();
  beginBle();
  xTaskCreatePinnedToCore(taskState, "state", 4096, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(taskAcquisition, "acquisition", 6144, nullptr, 4, nullptr, 1);
  xTaskCreatePinnedToCore(taskTx, "tx", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(taskLed, "led", 2048, nullptr, 1, nullptr, 1);
  Serial.printf("WBAN-N1 v7 mode=%s PPG=%s IMU=%s\n", RUN_MODE, faultPpg ? "FAULT" : "ready",
                faultImu ? "FAULT" : "ready");
  if (runMode == RunMode::READ) postCommand(START);
}
void loop() {
  if (restartAdvertising && millis() - disconnectedAtMs >= 500) {
    restartAdvertising = false;
    BLEDevice::startAdvertising();
  }
  delay(100);
}

