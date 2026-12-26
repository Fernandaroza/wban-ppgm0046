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

constexpr uint8_t SENSOR_ADDRESS = 0x57;
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int STATUS_LED_PIN = 2;
constexpr unsigned long SERIAL_BAUD = 115200;
constexpr size_t SERIAL_TX_BUFFER_SIZE = 2048;
constexpr uint32_t SAMPLE_INTERVAL_US = 10000;  // 100 Hz
constexpr size_t METRIC_WINDOW_SAMPLES = 400;   // 4 s, somente READ

constexpr uint8_t NODE_ID = 1;     // no do pulso
constexpr uint8_t SENSOR_TYPE = 0;  // PPG
constexpr size_t PACKET_HEADER_SIZE = 9;
constexpr size_t MAX_PACKET_SIZE = 244;
constexpr size_t BLOCK_SAMPLES = 20;
constexpr size_t BYTES_PER_SAMPLE = 6;  // RED e IR, 18 bits cada
static_assert(PACKET_HEADER_SIZE + BLOCK_SAMPLES * BYTES_PER_SAMPLE <=
                  MAX_PACKET_SIZE,
              "BLE packet exceeds an ATT payload with MTU 247");
constexpr char BLE_DEVICE_NAME[] = "WBAN-PPG";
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
bool sensorReady = false;
volatile bool acquisitionEnabled = false;
volatile bool bleConnected = false;
volatile bool restartAdvertising = false;
volatile uint32_t disconnectedAtMs = 0;
volatile uint8_t pendingControl = 0xFF;
uint32_t nextSampleUs = 0;
uint32_t randomState = 0x30102u;
uint16_t packetSequence = 0;
BLECharacteristic *dataCharacteristic = nullptr;
WbanPacket currentPacket;
OutputAdapter outputAdapter = nullptr;

uint32_t redWindow[METRIC_WINDOW_SAMPLES];
uint32_t irWindow[METRIC_WINDOW_SAMPLES];
float redAc[METRIC_WINDOW_SAMPLES];
float irAc[METRIC_WINDOW_SAMPLES];
float irFiltered[METRIC_WINDOW_SAMPLES];
size_t windowSampleCount = 0;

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
  const float unit = static_cast<float>((randomState >> 8) & 0x00FFFFFFu) /
                     static_cast<float>(0x00FFFFFFu);
  return (2.0f * unit - 1.0f) * amplitude;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(SENSOR_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t *data, size_t length) {
  Wire.beginTransmission(SENSOR_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(SENSOR_ADDRESS, static_cast<uint8_t>(length)) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) data[i] = Wire.read();
  return true;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  return readRegisters(reg, &value, 1);
}

bool clearFifo() {
  return writeRegister(0x04, 0x00) && writeRegister(0x05, 0x00) &&
         writeRegister(0x06, 0x00);
}

bool beginSensor() {
  Wire.beginTransmission(SENSOR_ADDRESS);
  if (Wire.endTransmission() != 0) return false;

  uint8_t partId = 0;
  if (!readRegister(0xFF, partId) || partId != 0x15) return false;

  if (!writeRegister(0x09, 0x40)) return false;
  for (int attempt = 0; attempt < 20; ++attempt) {
    uint8_t mode = 0;
    delay(10);
    if (!readRegister(0x09, mode)) return false;
    if ((mode & 0x40) == 0) break;
    if (attempt == 19) return false;
  }

  // ADC a 400 Hz e media de 4 amostras produzem 100 Hz na FIFO.
  if (!writeRegister(0x08, 0x5F)) return false;
  if (!clearFifo()) return false;
  if (!writeRegister(0x0A, 0x2F)) return false;  // 400 Hz, 18 bits
  if (!writeRegister(0x0C, 0x24)) return false;  // LED vermelho
  if (!writeRegister(0x0D, 0x24)) return false;  // LED infravermelho
  return writeRegister(0x09, 0x03);              // modo SpO2
}

bool readSensor(uint32_t &red, uint32_t &infrared) {
  uint8_t pointers[3];
  if (!readRegisters(0x04, pointers, sizeof(pointers))) return false;
  if ((pointers[0] & 0x1F) == (pointers[2] & 0x1F)) return false;

  uint8_t fifo[6];
  if (!readRegisters(0x07, fifo, sizeof(fifo))) return false;
  red = ((static_cast<uint32_t>(fifo[0]) << 16) |
         (static_cast<uint32_t>(fifo[1]) << 8) | fifo[2]) &
        0x03FFFFu;
  infrared = ((static_cast<uint32_t>(fifo[3]) << 16) |
              (static_cast<uint32_t>(fifo[4]) << 8) | fifo[5]) &
             0x03FFFFu;
  return true;
}

void syntheticSample(float seconds, uint32_t &red, uint32_t &infrared) {
  const float phase = fmodf(seconds * 1.2f, 1.0f);
  const float z1 = (phase - 0.12f) / 0.035f;
  const float z2 = (phase - 0.28f) / 0.065f;
  const float pulse = expf(-0.5f * z1 * z1) + 0.35f * expf(-0.5f * z2 * z2);
  const float respiration = sinf(2.0f * PI * 0.25f * seconds);
  red = static_cast<uint32_t>(50000.0f + 3500.0f * pulse +
                              500.0f * respiration + noise(140.0f));
  infrared = static_cast<uint32_t>(65000.0f + 9000.0f * pulse +
                                   1100.0f * respiration + noise(220.0f));
}

void removeLinearTrend(const uint32_t *input, float *output, double &dc,
                       double &acRms) {
  const double count = static_cast<double>(METRIC_WINDOW_SAMPLES);
  const double sumIndex = (count - 1.0) * count / 2.0;
  const double sumIndexSquared =
      (count - 1.0) * count * (2.0 * count - 1.0) / 6.0;
  double sum = 0.0;
  double sumIndexValue = 0.0;
  for (size_t i = 0; i < METRIC_WINDOW_SAMPLES; ++i) {
    sum += input[i];
    sumIndexValue += static_cast<double>(i) * input[i];
  }

  dc = sum / count;
  const double denominator = count * sumIndexSquared - sumIndex * sumIndex;
  const double slope = (count * sumIndexValue - sumIndex * sum) / denominator;
  const double intercept = (sum - slope * sumIndex) / count;
  double squaredResidualSum = 0.0;
  for (size_t i = 0; i < METRIC_WINDOW_SAMPLES; ++i) {
    output[i] = input[i] - (intercept + slope * i);
    squaredResidualSum += static_cast<double>(output[i]) * output[i];
  }
  acRms = sqrt(squaredResidualSum / count);
}

int detectPeakIntervals(const float *signal, float threshold, int polarity,
                        int *intervals, int maxIntervals) {
  int peakIndices[20];
  int peakCount = 0;
  for (size_t i = 2; i + 2 < METRIC_WINDOW_SAMPLES; ++i) {
    const float current = polarity * signal[i];
    if (current < threshold || current <= polarity * signal[i - 1] ||
        current < polarity * signal[i + 1]) {
      continue;
    }

    if (peakCount > 0 && static_cast<int>(i) - peakIndices[peakCount - 1] < 30) {
      const int previous = peakIndices[peakCount - 1];
      if (current > polarity * signal[previous]) peakIndices[peakCount - 1] = i;
      continue;
    }
    if (peakCount < 20) peakIndices[peakCount++] = i;
  }

  int intervalCount = 0;
  for (int i = 1; i < peakCount && intervalCount < maxIntervals; ++i) {
    const int interval = peakIndices[i] - peakIndices[i - 1];
    if (interval >= 30 && interval <= 150) intervals[intervalCount++] = interval;
  }
  return intervalCount;
}

bool intervalsToHeartRate(const int *intervals, int intervalCount,
                          float &heartRateBpm, float &variation) {
  if (intervalCount < 2) return false;
  float meanInterval = 0.0f;
  for (int i = 0; i < intervalCount; ++i) meanInterval += intervals[i];
  meanInterval /= intervalCount;

  float squaredDifferenceSum = 0.0f;
  for (int i = 0; i < intervalCount; ++i) {
    const float difference = intervals[i] - meanInterval;
    squaredDifferenceSum += difference * difference;
  }
  variation = sqrtf(squaredDifferenceSum / intervalCount) / meanInterval;
  heartRateBpm = 60.0f * 100.0f / meanInterval;
  return heartRateBpm >= 40.0f && heartRateBpm <= 200.0f && variation < 0.25f;
}

bool estimateHeartRate(double irAcRms, float &heartRateBpm) {
  irFiltered[0] = irAc[0];
  irFiltered[1] = irAc[1];
  for (size_t i = 2; i + 2 < METRIC_WINDOW_SAMPLES; ++i) {
    irFiltered[i] =
        (irAc[i - 2] + irAc[i - 1] + irAc[i] + irAc[i + 1] + irAc[i + 2]) /
        5.0f;
  }
  irFiltered[METRIC_WINDOW_SAMPLES - 2] = irAc[METRIC_WINDOW_SAMPLES - 2];
  irFiltered[METRIC_WINDOW_SAMPLES - 1] = irAc[METRIC_WINDOW_SAMPLES - 1];

  int positiveIntervals[20];
  int negativeIntervals[20];
  const float threshold = static_cast<float>(0.25 * irAcRms);
  const int positiveCount =
      detectPeakIntervals(irFiltered, threshold, 1, positiveIntervals, 20);
  const int negativeCount =
      detectPeakIntervals(irFiltered, threshold, -1, negativeIntervals, 20);

  float positiveRate = 0.0f, negativeRate = 0.0f;
  float positiveVariation = 1.0f, negativeVariation = 1.0f;
  const bool positiveValid = intervalsToHeartRate(
      positiveIntervals, positiveCount, positiveRate, positiveVariation);
  const bool negativeValid = intervalsToHeartRate(
      negativeIntervals, negativeCount, negativeRate, negativeVariation);
  if (!positiveValid && !negativeValid) return false;
  heartRateBpm = positiveValid &&
                         (!negativeValid || positiveVariation <= negativeVariation)
                     ? positiveRate
                     : negativeRate;
  return true;
}

void calculateAndPrintMetrics() {
  double redDc = 0.0, irDc = 0.0, redAcRms = 0.0, irAcRms = 0.0;
  removeLinearTrend(redWindow, redAc, redDc, redAcRms);
  removeLinearTrend(irWindow, irAc, irDc, irAcRms);

  const float perfusionIndex =
      irDc > 0.0 ? static_cast<float>(100.0 * irAcRms / irDc) : 0.0f;
  const bool fingerPresent = irDc > 10000.0 && perfusionIndex > 0.05f;
  float heartRateBpm = 0.0f;
  const bool heartRateValid =
      fingerPresent && estimateHeartRate(irAcRms, heartRateBpm);

  float ratio = 0.0f;
  float spo2Estimate = 0.0f;
  bool spo2Valid = false;
  if (fingerPresent && redDc > 0.0 && irDc > 0.0 && redAcRms > 0.0 &&
      irAcRms > 0.0) {
    ratio = static_cast<float>((redAcRms / redDc) / (irAcRms / irDc));
    // Estimativa de prototipo: a curva exige calibracao experimental.
    spo2Estimate = 110.0f - 25.0f * ratio;
    spo2Valid = ratio >= 0.2f && ratio <= 1.6f && spo2Estimate >= 70.0f &&
                spo2Estimate <= 100.0f;
  }

  if (!fingerPresent) {
    Serial.printf("DIAG signal=weak pi_pct=%.2f\n", perfusionIndex);
    return;
  }
  if (heartRateValid) {
    Serial.printf("DIAG heart_rate_bpm=%.1f frequency_hz=%.2f", heartRateBpm,
                  heartRateBpm / 60.0f);
  } else {
    Serial.print("DIAG heart_rate_bpm=invalid frequency_hz=invalid");
  }
  if (spo2Valid) Serial.printf(" spo2_pct=%.1f", spo2Estimate);
  else Serial.print(" spo2_pct=invalid");
  Serial.printf(" pi_pct=%.2f ratio=%.3f\n", perfusionIndex, ratio);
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

uint32_t readUint18LE(const uint8_t *source) {
  return static_cast<uint32_t>(source[0]) |
         (static_cast<uint32_t>(source[1]) << 8) |
         (static_cast<uint32_t>(source[2] & 0x03u) << 16);
}

void serialAdapter(const WbanPacket &packet) {
  Serial.printf("PKT node=%u type=%u seq=%u t0_us=%lu n=%u bytes=%u\n",
                packet.data[0], packet.data[1], readUint16LE(packet.data + 2),
                static_cast<unsigned long>(readUint32LE(packet.data + 4)),
                packet.data[8], packet.length);
  Serial.print("SAMPLES ");
  for (uint8_t i = 0; i < packet.data[8]; ++i) {
    if (i > 0) Serial.print(';');
    const size_t offset = PACKET_HEADER_SIZE + i * BYTES_PER_SAMPLE;
    Serial.printf("%lu/%lu",
                  static_cast<unsigned long>(readUint18LE(packet.data + offset)),
                  static_cast<unsigned long>(
                      readUint18LE(packet.data + offset + 3)));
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
  windowSampleCount = 0;
  nextSampleUs = micros();
  if (acquisitionEnabled && !USE_SYNTHETIC_DATA) clearFifo();
}

void appendSample(uint32_t red, uint32_t infrared, uint32_t timestampUs) {
  if (packetSampleCount == 0) packetTimestampUs = timestampUs;
  const size_t offset =
      PACKET_HEADER_SIZE + packetSampleCount * BYTES_PER_SAMPLE;
  currentPacket.data[offset] = red & 0xFF;
  currentPacket.data[offset + 1] = (red >> 8) & 0xFF;
  currentPacket.data[offset + 2] = (red >> 16) & 0x03;
  currentPacket.data[offset + 3] = infrared & 0xFF;
  currentPacket.data[offset + 4] = (infrared >> 8) & 0xFF;
  currentPacket.data[offset + 5] = (infrared >> 16) & 0x03;
  if (++packetSampleCount == BLOCK_SAMPLES) {
    publishPacket();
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
    Serial.println("Initializing MAX30102...");
  }

  if (!USE_SYNTHETIC_DATA) {
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);
    sensorReady = beginSensor();
    if (!sensorReady) haltWithError("MAX30102 not found or invalid part ID");
  } else {
    sensorReady = true;
  }

  if (runMode == RunMode::READ) {
    Serial.println("MAX30102 initialized.");
    Serial.println("Stabilizing LEDs and photodiodes for 1 second...");
  }
  delay(1000);
  if (!USE_SYNTHETIC_DATA && !clearFifo()) haltWithError("could not clear FIFO");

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

  uint32_t red = 0, infrared = 0;
  const bool valid = USE_SYNTHETIC_DATA
                         ? (syntheticSample(now * 1.0e-6f, red, infrared), true)
                         : readSensor(red, infrared);
  if (!valid) return;

  appendSample(red, infrared, now);

  if (runMode == RunMode::READ) {
    redWindow[windowSampleCount] = red;
    irWindow[windowSampleCount] = infrared;
    if (++windowSampleCount == METRIC_WINDOW_SAMPLES) {
      calculateAndPrintMetrics();
      windowSampleCount = 0;
    }
  }
}
