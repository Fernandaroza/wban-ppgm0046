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

// Durante medidas no corpo, alimente o no por bateria e use isolamento adequado.
constexpr int ECG_PIN = 35;
constexpr int LO_PLUS_PIN = 32;
constexpr int LO_MINUS_PIN = 33;
constexpr int STATUS_LED_PIN = 2;
constexpr unsigned long SERIAL_BAUD = 115200;
constexpr size_t SERIAL_TX_BUFFER_SIZE = 2048;
constexpr uint32_t SAMPLE_INTERVAL_US = 4000;  // 250 Hz

constexpr uint8_t NODE_ID = 3;     // no opcional do torax
constexpr uint8_t SENSOR_TYPE = 3;  // ECG
constexpr size_t PACKET_HEADER_SIZE = 9;
constexpr size_t MAX_PACKET_SIZE = 244;
constexpr size_t BLOCK_SAMPLES = 100;
constexpr size_t BYTES_PER_SAMPLE = 2;
static_assert(PACKET_HEADER_SIZE + BLOCK_SAMPLES * BYTES_PER_SAMPLE <=
                  MAX_PACKET_SIZE,
              "BLE packet exceeds an ATT payload with MTU 247");
constexpr char BLE_DEVICE_NAME[] = "WBAN-ECG-CHEST";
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
uint32_t randomState = 0xAD8232u;
uint16_t packetSequence = 0;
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

float gaussian(float x, float center, float width) {
  const float z = (x - center) / width;
  return expf(-0.5f * z * z);
}

uint16_t syntheticRaw(float seconds) {
  const float phase = fmodf(seconds * 1.2f, 1.0f);
  const float waveform = 0.12f * gaussian(phase, 0.16f, 0.025f) -
                         0.15f * gaussian(phase, 0.285f, 0.010f) +
                         1.00f * gaussian(phase, 0.300f, 0.008f) -
                         0.25f * gaussian(phase, 0.320f, 0.012f) +
                         0.28f * gaussian(phase, 0.55f, 0.055f);
  const float volts = 1.65f + 0.65f * waveform + noise(0.008f);
  return constrain(static_cast<int>(volts * 4095.0f / 3.3f + 0.5f), 0, 4095);
}

bool electrodesDisconnected() {
  return !USE_SYNTHETIC_DATA &&
         (digitalRead(LO_PLUS_PIN) == HIGH || digitalRead(LO_MINUS_PIN) == HIGH);
}

uint16_t readSample(uint32_t timestampUs) {
  return USE_SYNTHETIC_DATA ? syntheticRaw(timestampUs * 1.0e-6f)
                            : analogRead(ECG_PIN);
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
    const uint16_t encoded =
        readUint16LE(packet.data + PACKET_HEADER_SIZE + 2 * i);
    Serial.printf("%u:%u", encoded & 0x0FFFu, (encoded & 0x8000u) ? 1 : 0);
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

void appendSample(uint16_t raw, bool leadOff, uint32_t timestampUs) {
  if (packetSampleCount == 0) packetTimestampUs = timestampUs;
  // Bits 0..11: ADC. Bit 15: eletrodo desconectado.
  const uint16_t encoded = (raw & 0x0FFFu) | (leadOff ? 0x8000u : 0x0000u);
  putUint16LE(currentPacket.data + PACKET_HEADER_SIZE +
                  packetSampleCount * BYTES_PER_SAMPLE,
              encoded);
  if (++packetSampleCount == BLOCK_SAMPLES) {
    publishPacket();
    if (runMode == RunMode::READ) {
      const int millivolts = static_cast<int>(raw * 3300.0f / 4095.0f + 0.5f);
      Serial.printf("DIAG last=%u gpio_mv=%d lead_off=%u\n", raw, millivolts,
                    leadOff ? 1 : 0);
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
    Serial.println("Initializing AD8232 input...");
  }

  pinMode(ECG_PIN, INPUT);
  pinMode(LO_PLUS_PIN, INPUT);
  pinMode(LO_MINUS_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(ECG_PIN, ADC_11db);
  if (runMode == RunMode::READ) {
    Serial.println("AD8232 initialized: OUTPUT=35, LO+=32, LO-=33.");
    Serial.println("Stabilizing for 2 seconds...");
  }
  delay(2000);

  if (runMode == RunMode::READ) {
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

  const bool leadOff = electrodesDisconnected();
  const uint16_t raw = readSample(now);
  appendSample(raw, leadOff, now);
}
