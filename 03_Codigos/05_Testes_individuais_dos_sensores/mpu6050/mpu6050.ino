#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// READ: depuracao pelo Monitor Serial. OPERATION: aquisicao por BLE/GATT.
constexpr char RUN_MODE[] = "READ";
constexpr bool USE_SYNTHETIC_DATA = false;

constexpr uint8_t SENSOR_ADDRESS = 0x68;
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int STATUS_LED_PIN = 2;
constexpr unsigned long SERIAL_BAUD = 115200;
constexpr size_t SERIAL_TX_BUFFER_SIZE = 2048;
constexpr uint32_t SAMPLE_INTERVAL_US = 10000;  // 100 Hz

// Use NODE_ID = 2 e ajuste BLE_DEVICE_NAME quando esta IMU estiver no braco.
constexpr uint8_t NODE_ID = 1;
constexpr uint8_t SENSOR_TYPE = 1;  // IMU
constexpr size_t PACKET_HEADER_SIZE = 9;
constexpr size_t MAX_PACKET_SIZE = 244;
constexpr size_t BLOCK_SAMPLES = 16;
constexpr size_t BYTES_PER_SAMPLE = 12;  // ax..gz, int16 little-endian
static_assert(PACKET_HEADER_SIZE + BLOCK_SAMPLES * BYTES_PER_SAMPLE <=
                  MAX_PACKET_SIZE,
              "BLE packet exceeds an ATT payload with MTU 247");
constexpr char BLE_DEVICE_NAME[] = "WBAN-IMU-PULSE";
constexpr char SERVICE_UUID[] = "5f2a0001-8c3e-4b1a-9d27-3c1e5a7b9f10";
constexpr char DATA_UUID[] = "5f2a0002-8c3e-4b1a-9d27-3c1e5a7b9f10";
constexpr char CONTROL_UUID[] = "5f2a0003-8c3e-4b1a-9d27-3c1e5a7b9f10";

enum class RunMode : uint8_t { READ, OPERATION, INVALID };

struct ImuSample {
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t temperature;
  int16_t gx;
  int16_t gy;
  int16_t gz;
};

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
uint32_t randomState = 0x6050u;
uint16_t packetSequence = 0;
float accelBiasX = 0.0f, accelBiasY = 0.0f, accelBiasZ = 0.0f;
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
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

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(SENSOR_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(SENSOR_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(SENSOR_ADDRESS, static_cast<uint8_t>(1)) != 1) return false;
  value = Wire.read();
  return true;
}

bool beginSensor() {
  Wire.beginTransmission(SENSOR_ADDRESS);
  if (Wire.endTransmission() != 0) return false;

  uint8_t deviceId = 0;
  if (!readRegister(0x75, deviceId) || deviceId != 0x68) return false;
  if (!writeRegister(0x6B, 0x80)) return false;
  delay(100);
  if (!writeRegister(0x6B, 0x01)) return false;  // acorda; PLL no gyro X
  delay(100);
  if (!writeRegister(0x6C, 0x00)) return false;
  return writeRegister(0x1A, 0x03) &&  // DLPF 44 Hz
         writeRegister(0x19, 0x09) &&  // 100 Hz
         writeRegister(0x1B, 0x08) &&  // giroscopio +/-500 graus/s
         writeRegister(0x1C, 0x08);    // acelerometro +/-4 g
}

bool readSensor(ImuSample &sample) {
  Wire.beginTransmission(SENSOR_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(SENSOR_ADDRESS, static_cast<uint8_t>(14)) != 14) return false;
  int16_t *fields[] = {&sample.ax, &sample.ay, &sample.az, &sample.temperature,
                       &sample.gx, &sample.gy, &sample.gz};
  for (int i = 0; i < 7; ++i) {
    *fields[i] = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  }
  return true;
}

void syntheticSample(float seconds, ImuSample &sample) {
  const float movement = 2.0f * PI * 1.6f * seconds;
  const float ax = 0.10f * sinf(movement) + noise(0.008f);
  const float ay = 0.05f * sinf(movement + 1.1f) + noise(0.008f);
  const float az = 1.0f + 0.18f * fabsf(sinf(movement)) + noise(0.010f);
  const float gx = 18.0f * sinf(movement) + noise(0.5f);
  const float gy = 8.0f * sinf(movement + 0.8f) + noise(0.5f);
  const float gz = 4.0f * sinf(0.5f * movement) + noise(0.3f);
  const float temperature = 30.0f + 0.2f * sinf(2.0f * PI * seconds / 60.0f);
  sample.ax = static_cast<int16_t>(ax * 8192.0f);
  sample.ay = static_cast<int16_t>(ay * 8192.0f);
  sample.az = static_cast<int16_t>(az * 8192.0f);
  sample.temperature = static_cast<int16_t>((temperature - 36.53f) * 340.0f);
  sample.gx = static_cast<int16_t>(gx * 65.5f);
  sample.gy = static_cast<int16_t>(gy * 65.5f);
  sample.gz = static_cast<int16_t>(gz * 65.5f);
}

bool calibrateSensor() {
  if (USE_SYNTHETIC_DATA) return true;
  if (runMode == RunMode::READ) {
    Serial.println("Keep the IMU still, level, and with Z pointing up for 3 seconds.");
  }

  int64_t sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  int valid = 0;
  for (int i = 0; i < 300; ++i) {
    ImuSample sample;
    if (readSensor(sample)) {
      sax += sample.ax;
      say += sample.ay;
      saz += sample.az;
      sgx += sample.gx;
      sgy += sample.gy;
      sgz += sample.gz;
      ++valid;
    }
    delay(10);
  }
  if (valid < 270) return false;
  accelBiasX = static_cast<float>(sax) / valid;
  accelBiasY = static_cast<float>(say) / valid;
  accelBiasZ = static_cast<float>(saz) / valid - 8192.0f;
  gyroBiasX = static_cast<float>(sgx) / valid;
  gyroBiasY = static_cast<float>(sgy) / valid;
  gyroBiasZ = static_cast<float>(sgz) / valid;
  return true;
}

int16_t corrected(int16_t value, float bias) {
  return static_cast<int16_t>(constrain(lroundf(value - bias), -32768L, 32767L));
}

void correctSample(ImuSample &sample) {
  sample.ax = corrected(sample.ax, accelBiasX);
  sample.ay = corrected(sample.ay, accelBiasY);
  sample.az = corrected(sample.az, accelBiasZ);
  sample.gx = corrected(sample.gx, gyroBiasX);
  sample.gy = corrected(sample.gy, gyroBiasY);
  sample.gz = corrected(sample.gz, gyroBiasZ);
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
  for (uint8_t sampleIndex = 0; sampleIndex < packet.data[8]; ++sampleIndex) {
    if (sampleIndex > 0) Serial.print(';');
    const size_t offset =
        PACKET_HEADER_SIZE + sampleIndex * BYTES_PER_SAMPLE;
    for (size_t valueIndex = 0; valueIndex < 6; ++valueIndex) {
      if (valueIndex > 0) Serial.print('/');
      const int16_t value = static_cast<int16_t>(
          readUint16LE(packet.data + offset + 2 * valueIndex));
      Serial.print(value);
    }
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

void appendSample(const ImuSample &sample, uint32_t timestampUs) {
  if (packetSampleCount == 0) packetTimestampUs = timestampUs;
  const size_t offset =
      PACKET_HEADER_SIZE + packetSampleCount * BYTES_PER_SAMPLE;
  const int16_t values[] = {sample.ax, sample.ay, sample.az,
                            sample.gx, sample.gy, sample.gz};
  for (size_t i = 0; i < 6; ++i) {
    putUint16LE(currentPacket.data + offset + 2 * i,
                static_cast<uint16_t>(values[i]));
  }
  if (++packetSampleCount == BLOCK_SAMPLES) {
    publishPacket();
    if (runMode == RunMode::READ) {
      Serial.printf(
          "DIAG ax_g=%.3f ay_g=%.3f az_g=%.3f gx_dps=%.2f gy_dps=%.2f "
          "gz_dps=%.2f temp_c=%.2f\n",
          sample.ax / 8192.0f, sample.ay / 8192.0f, sample.az / 8192.0f,
          sample.gx / 65.5f, sample.gy / 65.5f, sample.gz / 65.5f,
          sample.temperature / 340.0f + 36.53f);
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
    Serial.println("Initializing MPU6050...");
  }

  if (!USE_SYNTHETIC_DATA) {
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);
    if (!beginSensor()) haltWithError("MPU6050 not found or invalid device ID");
  }
  if (runMode == RunMode::READ) {
    Serial.println("MPU6050 initialized.");
    Serial.println("Calibrating...");
  }
  if (!calibrateSensor()) haltWithError("MPU6050 calibration failed");

  if (runMode == RunMode::READ) {
    Serial.println("Calibration complete.");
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

  ImuSample sample;
  const bool valid = USE_SYNTHETIC_DATA
                         ? (syntheticSample(now * 1.0e-6f, sample), true)
                         : readSensor(sample);
  if (!valid) return;
  correctSample(sample);
  appendSample(sample, now);
}
