/*
 * WBAN - firmware do NO 1 - PULSO  (ESP32 DevKit V1, Arduino IDE + pacote "esp32")
 * Sensores: MAX30102 (PPG, I2C 0x57) + MPU-6050 (IMU, I2C 0x68)
 * Aparece no BLE como "WBAN-N1". Gravar SOMENTE na placa do no 1 - pulso.
 *
 * Arduino IDE: Placa = "ESP32 Dev Module"; abra esta pasta/arquivo, escolha a porta COM e clique Carregar
 * (se travar em "Connecting...", segure o botao BOOT da placa). Nao precisa instalar biblioteca extra.
 *
 * Funcionamento: o ESP32 anuncia por BLE e espera o notebook (coordenador.py). Ao receber START,
 * acorda os sensores e transmite; ao receber STOP, os sensores voltam a dormir (stand-by, LOW_POWER).
 * STATUS: NAO foi compilado nem testado em placa por quem escreveu: se o IDE acusar erro, copie a mensagem.
 */
#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ======================= CONFIGURACAO ======================================
#define NODE_ROLE 1
#define LOW_POWER 1                       // 1 = economia de bateria (recomendado)
// ===========================================================================

#define NODE_ID   NODE_ROLE
  #define DEV_NAME "WBAN-N1"
  #define HAS_PPG  1
  #define HAS_IMU  1

// ---- pinos (ver esquema do PDF) --------------------------------------------
const int PIN_SDA  = 21;
const int PIN_SCL  = 22;
const int PIN_LED  = 2;                   // LED azul da placa

// ---- BLE (mesmos UUIDs do coordenador.py) -----------------------------------
#define SERVICE_UUID "5f2a0001-8c3e-4b1a-9d27-3c1e5a7b9f10"
#define DATA_UUID    "5f2a0002-8c3e-4b1a-9d27-3c1e5a7b9f10"   // notify
#define CTRL_UUID    "5f2a0003-8c3e-4b1a-9d27-3c1e5a7b9f10"   // write: 1 inicia, 0 para

// ---- formato de mensagens (igual ao wban_packet.py) -------------------------
enum { T_PPG = 0, T_IMU = 1, T_SEMG = 2 };
const size_t HDR = 9;                     // node_id,type,seq(2),t0_us(4),n
const size_t MAX_PKT = 244;               // MTU 247 - 3

struct Pkt { uint16_t len; uint8_t d[MAX_PKT]; };
struct DataStream {
  uint8_t  type, bps, npm;                // tipo, bytes/amostra, amostras/mensagem
  uint16_t seq;
  uint8_t  n;
  uint32_t t0;
  uint8_t  buf[MAX_PKT];
};

QueueHandle_t     qTx;
SemaphoreHandle_t i2cMutex;
BLECharacteristic* chData = nullptr;
volatile bool connected = false;
volatile bool streaming = false;
volatile uint32_t dropped = 0, sent = 0;
volatile bool faultPPG = false, faultIMU = false;

// ===================== Empacotamento =======================================
void streamInit(DataStream& s, uint8_t type, uint8_t bps, uint8_t npm) {
  s.type = type; s.bps = bps; s.npm = npm; s.seq = 0; s.n = 0; s.t0 = 0;
}
void streamReset(DataStream& s) { s.seq = 0; s.n = 0; }

void streamFlush(DataStream& s) {
  Pkt p;
  p.d[0] = NODE_ID; p.d[1] = s.type;
  memcpy(p.d + 2, &s.seq, 2);
  memcpy(p.d + 4, &s.t0, 4);
  p.d[8] = s.n;
  memcpy(p.d + HDR, s.buf + HDR, (size_t)s.n * s.bps);
  p.len = HDR + (size_t)s.n * s.bps;
  if (xQueueSend(qTx, &p, 0) != pdTRUE) dropped++;
  s.seq++;                                // avanca mesmo se descartou
  s.n = 0;
}
void streamAdd(DataStream& s, const uint8_t* sample, uint32_t tUs) {
  if (s.n == 0) s.t0 = tUs;
  memcpy(s.buf + HDR + (size_t)s.n * s.bps, sample, s.bps);
  if (++s.n == s.npm) streamFlush(s);
}

// ===================== I2C helpers =========================================
bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t len) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) out[i] = Wire.read();
  return true;
}

// ===================== MAX30102 (PPG) ======================================
const uint8_t MAX_ADDR = 0x57;
bool max30102Init() {
  uint8_t id = 0;
  if (!i2cRead(MAX_ADDR, 0xFF, &id, 1) || id != 0x15) return false;   // PART ID
  i2cWrite(MAX_ADDR, 0x09, 0x40);                                      // reset
  uint8_t m = 0x40; uint32_t t = millis();
  while ((m & 0x40) && millis() - t < 200) { delay(5); i2cRead(MAX_ADDR, 0x09, &m, 1); }
  i2cWrite(MAX_ADDR, 0x08, 0x10);   // sem media, rollover da FIFO ligado
  i2cWrite(MAX_ADDR, 0x09, 0x03);   // modo SpO2: LED vermelho + IR
  i2cWrite(MAX_ADDR, 0x0A, 0x27);   // faixa 4096 nA, 100 amostras/s, pulso 411 us (18 bits)
  i2cWrite(MAX_ADDR, 0x0C, 0x24);   // corrente LED vermelho ~7 mA
  i2cWrite(MAX_ADDR, 0x0D, 0x24);   // corrente LED IR ~7 mA
  i2cWrite(MAX_ADDR, 0x04, 0); i2cWrite(MAX_ADDR, 0x05, 0); i2cWrite(MAX_ADDR, 0x06, 0);
  return true;
}
// retorna quantas amostras novas ha na FIFO
int max30102Available() {
  uint8_t wr, rd;
  if (!i2cRead(MAX_ADDR, 0x04, &wr, 1) || !i2cRead(MAX_ADDR, 0x06, &rd, 1)) return 0;
  return (int)((wr - rd) & 0x1F);
}
bool max30102ReadSample(uint32_t& red, uint32_t& ir) {
  uint8_t b[6];
  if (!i2cRead(MAX_ADDR, 0x07, b, 6)) return false;
  red = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFF;
  ir  = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFF;
  return true;
}

void max30102Sleep() { i2cWrite(MAX_ADDR, 0x09, 0x80); }   // SHDN: LEDs e ADC desligados
void max30102Wake()  {
  i2cWrite(MAX_ADDR, 0x09, 0x03);                          // acorda (modo SpO2); registros foram mantidos
  i2cWrite(MAX_ADDR, 0x04, 0); i2cWrite(MAX_ADDR, 0x05, 0); i2cWrite(MAX_ADDR, 0x06, 0);
}

// ===================== MPU-6050 (IMU) ======================================
const uint8_t MPU_ADDR = 0x68;           // AD0 ligado ao GND
bool mpuInit() {
  uint8_t who = 0;
  if (!i2cRead(MPU_ADDR, 0x75, &who, 1)) return false;
  Serial.printf("MPU WHO_AM_I = 0x%02X (0x68 = original; 0x70/0x72 = clone, costuma funcionar)\n", who);
  i2cWrite(MPU_ADDR, 0x6B, 0x00);        // sai do modo sleep
  delay(50);
  i2cWrite(MPU_ADDR, 0x1A, 0x03);        // filtro passa-baixa ~44 Hz
  i2cWrite(MPU_ADDR, 0x1B, 0x08);        // giroscopio +-500 graus/s (65,5 LSB/(graus/s))
  i2cWrite(MPU_ADDR, 0x1C, 0x08);        // acelerometro +-4 g (8192 LSB/g)
  return true;
}
void mpuSleep() { i2cWrite(MPU_ADDR, 0x6B, 0x40); }       // bit SLEEP
void mpuWake()  { i2cWrite(MPU_ADDR, 0x6B, 0x00); delay(30); }
bool mpuRead(int16_t out[6]) {
  uint8_t r[14];
  if (!i2cRead(MPU_ADDR, 0x3B, r, 14)) return false;
  out[0] = (int16_t)((r[0]  << 8) | r[1]);    // ax
  out[1] = (int16_t)((r[2]  << 8) | r[3]);    // ay
  out[2] = (int16_t)((r[4]  << 8) | r[5]);    // az
  out[3] = (int16_t)((r[8]  << 8) | r[9]);    // gx  (r[6..7] = temperatura, ignorada)
  out[4] = (int16_t)((r[10] << 8) | r[11]);   // gy
  out[5] = (int16_t)((r[12] << 8) | r[13]);   // gz
  return true;
}

// ===================== TAREFAS =============================================
void taskPPG(void*) {
  DataStream s; streamInit(s, T_PPG, 6, 20);
  bool awake = true;                                 // apos max30102Init() o sensor esta ativo
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    if (!streaming) {                                // stand-by: dorme e so confere 4x/s
      if (awake) {
        xSemaphoreTake(i2cMutex, portMAX_DELAY); max30102Sleep(); xSemaphoreGive(i2cMutex);
        streamReset(s); awake = false;
      }
      vTaskDelay(pdMS_TO_TICKS(250)); last = xTaskGetTickCount();
      continue;
    }
    if (!awake) {
      xSemaphoreTake(i2cMutex, portMAX_DELAY); max30102Wake(); xSemaphoreGive(i2cMutex);
      awake = true; last = xTaskGetTickCount();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(20));       // 50 Hz de polling
    xSemaphoreTake(i2cMutex, portMAX_DELAY);
    int k = max30102Available();
    uint32_t now = micros();
    for (int i = 0; i < k; i++) {
      uint32_t red, ir;
      if (!max30102ReadSample(red, ir)) break;
      uint8_t smp[6] = { (uint8_t)(red >> 16), (uint8_t)(red >> 8), (uint8_t)red,
                         (uint8_t)(ir  >> 16), (uint8_t)(ir  >> 8), (uint8_t)ir };
      streamAdd(s, smp, now - (uint32_t)(k - 1 - i) * 10000UL);   // 100 Hz = 10 ms
    }
    xSemaphoreGive(i2cMutex);
  }
}

void taskIMU(void*) {
  DataStream s; streamInit(s, T_IMU, 12, 16);
  bool awake = true;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    if (!streaming) {
      if (awake) {
        xSemaphoreTake(i2cMutex, portMAX_DELAY); mpuSleep(); xSemaphoreGive(i2cMutex);
        streamReset(s); awake = false;
      }
      vTaskDelay(pdMS_TO_TICKS(250)); last = xTaskGetTickCount();
      continue;
    }
    if (!awake) {
      xSemaphoreTake(i2cMutex, portMAX_DELAY); mpuWake(); xSemaphoreGive(i2cMutex);
      awake = true; last = xTaskGetTickCount();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));       // 100 Hz
    int16_t v[6];
    uint32_t t = micros();
    xSemaphoreTake(i2cMutex, portMAX_DELAY);
    bool ok = mpuRead(v);
    xSemaphoreGive(i2cMutex);
    if (ok) streamAdd(s, (uint8_t*)v, t);
  }
}


void taskTX(void*) {
  Pkt p;
  for (;;) {
    if (xQueueReceive(qTx, &p, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (connected && streaming) {
        chData->setValue(p.d, p.len);
        chData->notify();
        sent++;
        vTaskDelay(1);                               // alivia a fila interna do BLE
      }
    }
  }
}

void taskLED(void*) {
  for (;;) {
    if (faultPPG || faultIMU) {                      // erro de sensor: pisca rapido
      digitalWrite(PIN_LED, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
      digitalWrite(PIN_LED, LOW);  vTaskDelay(pdMS_TO_TICKS(100));
    } else if (streaming) {                          // transmitindo: aceso fixo
      digitalWrite(PIN_LED, HIGH); vTaskDelay(pdMS_TO_TICKS(200));
    } else if (connected) {                          // conectado, parado: 2 piscadas
      digitalWrite(PIN_LED, HIGH); vTaskDelay(pdMS_TO_TICKS(80));
      digitalWrite(PIN_LED, LOW);  vTaskDelay(pdMS_TO_TICKS(120));
      digitalWrite(PIN_LED, HIGH); vTaskDelay(pdMS_TO_TICKS(80));
      digitalWrite(PIN_LED, LOW);  vTaskDelay(pdMS_TO_TICKS(720));
    } else {                                         // anunciando: 1 piscada lenta
      digitalWrite(PIN_LED, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
      digitalWrite(PIN_LED, LOW);  vTaskDelay(pdMS_TO_TICKS(900));
    }
  }
}

// ===================== BLE =================================================
class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) { connected = true; Serial.println("BLE: conectado"); }
  void onDisconnect(BLEServer*) {
    connected = false; streaming = false;
    Serial.println("BLE: desconectado, voltando a anunciar");
    BLEDevice::startAdvertising();
  }
};
class CtrlCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) {
    auto v = c->getValue();
    if (v.length() == 0) return;
    if ((uint8_t)v[0] == 0x01) {
      xQueueReset(qTx); dropped = 0; sent = 0;
      streaming = true;
      Serial.printf("START (MTU=%u)\n", (unsigned)BLEDevice::getMTU());
    } else {
      streaming = false;
      Serial.println("STOP");
    }
  }
};

void setup() {
  setCpuFrequencyMhz(80);                // minimo que o BLE aceita; economiza corrente
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  Serial.printf("\n=== WBAN %s (NODE_ID %d) ===\n", DEV_NAME, NODE_ID);

  qTx = xQueueCreate(24, sizeof(Pkt));
  i2cMutex = xSemaphoreCreateMutex();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  if (!max30102Init()) { faultPPG = true; Serial.println("ERRO: MAX30102 nao respondeu (confira SDA/SCL/3V3/GND)"); }
  if (!mpuInit())      { faultIMU = true; Serial.println("ERRO: MPU-6050 nao respondeu (confira SDA/SCL/3V3/GND/AD0)"); }

  BLEDevice::init(DEV_NAME);
  BLEDevice::setMTU(247);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService* svc = server->createService(SERVICE_UUID);
  chData = svc->createCharacteristic(DATA_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  chData->addDescriptor(new BLE2902());
  BLECharacteristic* chCtrl = svc->createCharacteristic(CTRL_UUID, BLECharacteristic::PROPERTY_WRITE);
  chCtrl->setCallbacks(new CtrlCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  adv->setMinInterval(800); adv->setMaxInterval(800);   // 800 x 0,625 ms = 500 ms
  BLEDevice::startAdvertising();
  Serial.println("BLE: anunciando como " DEV_NAME);

  xTaskCreatePinnedToCore(taskTX,  "tx",  4096, nullptr, 3, nullptr, 1);
  if (!faultPPG) xTaskCreatePinnedToCore(taskPPG, "ppg", 4096, nullptr, 2, nullptr, 1);
  if (!faultIMU) xTaskCreatePinnedToCore(taskIMU, "imu", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(taskLED, "led", 2048, nullptr, 1, nullptr, 1);
}

void loop() {                                         // so imprime estatisticas
  delay(5000);
  Serial.printf("[%lus] conectado=%d transmitindo=%d enviados=%lu descartados=%lu\n",
                millis() / 1000, (int)connected, (int)streaming,
                (unsigned long)sent, (unsigned long)dropped);
}
