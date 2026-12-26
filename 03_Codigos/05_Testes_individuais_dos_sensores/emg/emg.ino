#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <math.h>
#include <string.h>

// READ: depuracao pelo Monitor Serial. OPERATION: aquisicao por BLE/GATT.
constexpr char RUN_MODE[] = "READ";
constexpr bool USE_SYNTHETIC_DATA = false;

// O modulo usa alimentacao simetrica (+VS/GND/-VS). SIG deve ser condicionado
// para permanecer entre 0 V e 3,3 V antes de chegar ao ESP32.
constexpr int EMG_SIG_PIN = 34;  // ADC1; evita conflito entre ADC2 e radio
constexpr int STATUS_LED_PIN = 2;
constexpr unsigned long SERIAL_BAUD = 115200;
constexpr size_t SERIAL_TX_BUFFER_SIZE = 2048;
constexpr uint32_t SAMPLE_INTERVAL_US = 1000;  // 1000 Hz

constexpr uint8_t NODE_ID = 2;     // no do braco
constexpr uint8_t SENSOR_TYPE = 2;  // sinal EMG processado (SIG)
constexpr size_t PACKET_HEADER_SIZE = 9;
constexpr size_t MAX_PACKET_SIZE = 244;
constexpr size_t BLOCK_SAMPLES = 100;
constexpr size_t BYTES_PER_SAMPLE = 2;
static_assert(PACKET_HEADER_SIZE + BLOCK_SAMPLES * BYTES_PER_SAMPLE <=
                  MAX_PACKET_SIZE,
              "BLE packet exceeds an ATT payload with MTU 247");
constexpr char BLE_DEVICE_NAME[] = "WBAN-EMG-ARM";
constexpr char SERVICE_UUID[] = "5f2a0001-8c3e-4b1a-9d27-3c1e5a7b9f10";
constexpr char DATA_UUID[] = "5f2a0002-8c3e-4b1a-9d27-3c1e5a7b9f10";
constexpr char CONTROL_UUID[] = "5f2a0003-8c3e-4b1a-9d27-3c1e5a7b9f10";

enum class RunMode : uint8_t { READ, OPERATION, INVALID };

struct WbanPacket {
  uint8_t data[MAX_PACKET_SIZE];
  uint16_t length;
};

using OutputAdapter = void (*)(const WbanPacket &);

RunMode runMode = RunMode::INVALID;
volatile bool acquisitionEnabled = false;
volatile bool bleConnected = false;
volatile bool restartAdvertising = false;
volatile uint32_t disconnectedAtMs = 0;
volatile uint8_t pendingControl = 0xFF;
uint32_t nextSampleUs = 0;
uint32_t randomState = 0xE06u;
uint16_t packetSequence = 0;
uint16_t baselineAdc = 0;
BLECharacteristic *dataCharacteristic = nullptr;
WbanPacket currentPacket;
OutputAdapter outputAdapter = nullptr;
size_t packetSampleCount = 0;
uint32_t packetTimestampUs = 0;

RunMode parseRunMode() {
  if (strcmp(RUN_MODE, "READ") == 0) return RunMode::READ;
  if (strcmp(RUN_MODE, "OPERATION") == 0) return RunMode::OPERATION;
  return RunMode::INVALID;
}

void haltWithError(const char *message) {
  if (runMode == RunMode::READ || runMode == RunMode::INVALID) {
    if (!Serial) Serial.begin(SERIAL_BAUD);
    Serial.printf("Error: %s\n", message);
  }
  while (true) {
    digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
    delay(250);
  }
}

float noise(float amplitude) {
  randomState = 1664525u * randomState + 1013904223u;
  const float unit = static_cast<float>((randomState >> 8) & 0xFFFFFFu) /
                     static_cast<float>(0xFFFFFFu);
  return (2.0f * unit - 1.0f) * amplitude;
}

uint16_t syntheticSignalAdc(float seconds) {
  const float phase = fmodf(seconds * 0.35f, 1.0f);
  const float activation = (phase > 0.12f && phase < 0.58f)
                               ? sinf(PI * (phase - 0.12f) / 0.46f)
                               : 0.0f;
  // Simula a envoltoria retificada/suavizada fornecida em SIG.
  const float volts = constrain(0.12f + 2.4f * activation + noise(0.025f),
                                0.0f, 3.3f);
  return constrain(static_cast<int>(volts * 4095.0f / 3.3f + 0.5f), 0, 4095);
}

uint16_t readSample(uint32_t timestampUs) {
  return USE_SYNTHETIC_DATA ? syntheticSignalAdc(timestampUs * 1.0e-6f)
                            : analogRead(EMG_SIG_PIN);
}

bool calibrateBaseline() {
  if (runMode == RunMode::READ) {
    Serial.println("Relax the muscle during the 2-second baseline calibration...");
  }
  uint32_t sum = 0;
  constexpr int SAMPLE_COUNT = 2000;
  for (int i = 0; i < SAMPLE_COUNT; ++i) {
    sum += readSample(micros());
    delayMicroseconds(1000);
  }
  baselineAdc = static_cast<uint16_t>(sum / SAMPLE_COUNT);
  return baselineAdc < 4045;
}

void putUint16LE(uint8_t *destination, uint16_t value) {
  destination[0] = value & 0xFF;
  destination[1] = value >> 8;
}

void putUint32LE(uint8_t *destination, uint32_t value) {
  destination[0] = value & 0xFF;
  destination[1] = (value >> 8) & 0xFF;
  destination[2] = (value >> 16) & 0xFF;
  destination[3] = value >> 24;
}

uint16_t readUint16LE(const uint8_t *source) {
  return static_cast<uint16_t>(source[0]) |
         (static_cast<uint16_t>(source[1]) << 8);
}

uint32_t readUint32LE(const uint8_t *source) {
  return static_cast<uint32_t>(source[0]) |
         (static_cast<uint32_t>(source[1]) << 8) |
         (static_cast<uint32_t>(source[2]) << 16) |
         (static_cast<uint32_t>(source[3]) << 24);
}

void serialAdapter(const WbanPacket &packet) {
  Serial.printf("PKT node=%u type=%u seq=%u t0_us=%lu n=%u bytes=%u\n",
                packet.data[0], packet.data[1], readUint16LE(packet.data + 2),
                static_cast<unsigned long>(readUint32LE(packet.data + 4)),
                packet.data[8], packet.length);
  Serial.print("SAMPLES ");
  for (uint8_t i = 0; i < packet.data[8]; ++i) {
    if (i > 0) Serial.print(',');
    Serial.print(readUint16LE(packet.data + PACKET_HEADER_SIZE + 2 * i));
  }
  Serial.println();
}

void bleAdapter(const WbanPacket &packet) {
  if (!bleConnected || dataCharacteristic == nullptr) return;
  dataCharacteristic->setValue(packet.data, packet.length);
  dataCharacteristic->notify();
}

void publishPacket() {
  currentPacket.data[0] = NODE_ID;
  currentPacket.data[1] = SENSOR_TYPE;
  putUint16LE(currentPacket.data + 2, packetSequence++);
  putUint32LE(currentPacket.data + 4, packetTimestampUs);
  currentPacket.data[8] = static_cast<uint8_t>(packetSampleCount);
  currentPacket.length = PACKET_HEADER_SIZE + packetSampleCount * BYTES_PER_SAMPLE;
  outputAdapter(currentPacket);
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { bleConnected = true; }
  void onDisconnect(BLEServer *) override {
    bleConnected = false;
    acquisitionEnabled = false;
    disconnectedAtMs = millis();
    restartAdvertising = true;
  }
};

class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    if (characteristic->getLength() > 0) {
      const uint8_t command = characteristic->getData()[0];
      if (command == 0x00 || command == 0x01) pendingControl = command;
    }
  }
};

void beginBle() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(247);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *service = server->createService(SERVICE_UUID);
  dataCharacteristic = service->createCharacteristic(
      DATA_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  dataCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic *controlCharacteristic = service->createCharacteristic(
      CONTROL_UUID, BLECharacteristic::PROPERTY_WRITE);
  controlCharacteristic->setCallbacks(new ControlCallbacks());
  service->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
}

void applyPendingControl() {
  const uint8_t command = pendingControl;
  if (command == 0xFF) return;
  pendingControl = 0xFF;
  acquisitionEnabled = command == 0x01;
  packetSampleCount = 0;
  nextSampleUs = micros();
}

void appendSample(uint16_t adcValue, uint32_t timestampUs) {
  if (packetSampleCount == 0) packetTimestampUs = timestampUs;
  putUint16LE(currentPacket.data + PACKET_HEADER_SIZE +
                  packetSampleCount * BYTES_PER_SAMPLE,
              adcValue);
  if (++packetSampleCount == BLOCK_SAMPLES) {
    publishPacket();
    if (runMode == RunMode::READ) {
      const int millivolts =
          static_cast<int>(adcValue * 3300.0f / 4095.0f + 0.5f);
      Serial.printf("DIAG baseline=%u last=%u gpio_mv=%d above_baseline=%d\n",
                    baselineAdc, adcValue, millivolts,
                    static_cast<int>(adcValue) - baselineAdc);
    }
    packetSampleCount = 0;
  }
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  runMode = parseRunMode();
  if (runMode == RunMode::INVALID) {
    haltWithError("RUN_MODE must be READ or OPERATION");
  }
  if (runMode == RunMode::READ) {
    outputAdapter = serialAdapter;
    Serial.setTxBufferSize(SERIAL_TX_BUFFER_SIZE);
    Serial.begin(SERIAL_BAUD);
    delay(500);
    Serial.println("Initializing generic EMG SIG input...");
  }

  pinMode(EMG_SIG_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(EMG_SIG_PIN, ADC_11db);
  if (runMode == RunMode::READ) {
    Serial.println("EMG SIG input initialized on GPIO34.");
    Serial.println("Verify that conditioned SIG never exceeds 3.3 V.");
    Serial.println("Calibrating...");
  }
  if (!calibrateBaseline()) haltWithError("EMG SIG is saturated during baseline");

  if (runMode == RunMode::READ) {
    Serial.printf("Calibration complete. Baseline: %u ADC counts.\n", baselineAdc);
    Serial.println("Reading...");
    acquisitionEnabled = true;
  } else {
    outputAdapter = bleAdapter;
    beginBle();
  }
  nextSampleUs = micros();
}

void loop() {
  if (runMode == RunMode::OPERATION) {
    if (restartAdvertising && millis() - disconnectedAtMs >= 500) {
      restartAdvertising = false;
      BLEDevice::startAdvertising();
    }
    applyPendingControl();
  }
  if (!acquisitionEnabled) {
    delay(1);
    return;
  }

  const uint32_t now = micros();
  if (static_cast<int32_t>(now - nextSampleUs) < 0) return;
  nextSampleUs += SAMPLE_INTERVAL_US;
  if (static_cast<int32_t>(now - nextSampleUs) >= 0) {
    nextSampleUs = now + SAMPLE_INTERVAL_US;
  }

  appendSample(readSample(now), now);
}
