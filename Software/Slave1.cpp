#include <Arduino.h>
#include <SPI.h>
#include <math.h>

// ==================================================
// KONFIGURASI PIN SLAVE 1 
// ==================================================
#define PIN_MQ     A7     // Sensor MQ-135 (pembagi tegangan) di A7
#define SS_PIN     10     // SS SPI Slave (Terhubung ke Pin 48 Mega)

// Kalibrasi Rentang MQ-135 agar sejajar dengan modul MQ-3 (~325 di udara bersih)
#define MQ1_RAW_CLEAN     960   // Nilai ADC mentah saat udara bersih
#define MQ1_RAW_MAX       1023  // Nilai ADC mentah maksimum
#define MQ1_TARGET_CLEAN  325   // Nilai output target saat udara bersih
#define MQ1_TARGET_MAX    950   // Nilai output target saat gas pekat

const byte SYNC_CMD    = 0xAA;
const byte HEADER_BYTE = 0xA5;
const byte PACKET_SIZE = 13;

// --------------------------------------------------
// CLASS SAFE BIT-BANG I2C (ANTI-HANG WITH TIMEOUT)
// --------------------------------------------------
class SafeI2C {
private:
  uint8_t sdaPin, sclPin;

  void sdaHigh() { pinMode(sdaPin, INPUT_PULLUP); }
  void sdaLow()  { pinMode(sdaPin, OUTPUT); digitalWrite(sdaPin, LOW); }
  void sclLow()  { pinMode(sclPin, OUTPUT); digitalWrite(sclPin, LOW); }

  bool sclHigh() {
    pinMode(sclPin, INPUT_PULLUP);
    uint16_t timeout = 200;
    while (digitalRead(sclPin) == LOW && --timeout > 0) delayMicroseconds(1);
    return (timeout > 0);
  }

public:
  SafeI2C(uint8_t sda, uint8_t scl) : sdaPin(sda), sclPin(scl) {}

  void begin() {
    sdaHigh();
    sclHigh();
  }

  bool start() {
    sdaHigh();
    if (!sclHigh()) return false;
    delayMicroseconds(5);
    if (digitalRead(sdaPin) == LOW) return false;
    sdaLow();
    delayMicroseconds(5);
    sclLow();
    return true;
  }

  void stop() {
    sdaLow(); sclLow();
    delayMicroseconds(5);
    sclHigh();
    delayMicroseconds(5);
    sdaHigh();
    delayMicroseconds(5);
  }

  bool write(uint8_t data) {
    for (uint8_t i = 0; i < 8; i++) {
      if (data & 0x80) sdaHigh();
      else sdaLow();
      data <<= 1;
      delayMicroseconds(5);
      if (!sclHigh()) return false;
      delayMicroseconds(5);
      sclLow();
    }
    sdaHigh();
    delayMicroseconds(5);
    if (!sclHigh()) return false;
    bool ack = (digitalRead(sdaPin) == LOW);
    delayMicroseconds(5);
    sclLow();
    return ack;
  }

  uint8_t read(bool ack) {
    sdaHigh();
    uint8_t data = 0;
    for (uint8_t i = 0; i < 8; i++) {
      data <<= 1;
      delayMicroseconds(5);
      if (!sclHigh()) break;
      if (digitalRead(sdaPin) == HIGH) data |= 1;
      delayMicroseconds(5);
      sclLow();
    }
    if (ack) sdaLow();
    else sdaHigh();
    delayMicroseconds(5);
    sclHigh();
    delayMicroseconds(5);
    sclLow();
    sdaHigh();
    return data;
  }
};

// Pinout Fisik AHT Slave 1:
SafeI2C aht1Wire(A1, A0); // AHT 1 (J1): SDA = A1, SCL = A0
SafeI2C aht2Wire(A3, A2); // AHT 2 (J2): SDA = A3, SCL = A2

bool aht1_found = false;
bool aht2_found = false;

// ==================================================
// ROLLING BUFFER FILTER OUTLIER (PER SENSOR AHT)
// ==================================================
const int HIST_SIZE = 5;
struct SensorHistory {
  float buf[HIST_SIZE];
  int count;
  int idx;
};

SensorHistory t1Hist = {{0}, 0, 0};
SensorHistory h1Hist = {{0}, 0, 0};
SensorHistory t2Hist = {{0}, 0, 0};
SensorHistory h2Hist = {{0}, 0, 0};

// ==================================================
// DOUBLE BUFFER SPI ANTI-GESER & ANTI-CORRUPT
// ==================================================
volatile byte txPacket[PACKET_SIZE] = {HEADER_BYTE, 0,0, 0,0, 0,0, 0,0, 0,0, 0, HEADER_BYTE};
byte stagingPacket[PACKET_SIZE]     = {HEADER_BYTE, 0,0, 0,0, 0,0, 0,0, 0,0, 0, HEADER_BYTE};
volatile byte txIndex = 0;
bool pendingUpdate = false;

unsigned long lastRead = 0;
const unsigned long READ_INTERVAL = 1000;

// ==================================================
// FILTER OUTLIER BERBASIS DEVIASI (MEDIAN + MAD)
// ==================================================
void sortFloat(float arr[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = 0; j < n - i - 1; j++) {
      if (arr[j] > arr[j + 1]) {
        float tmp = arr[j];
        arr[j] = arr[j + 1];
        arr[j + 1] = tmp;
      }
    }
  }
}

float filterOutlierDeviation(const float input[], int n, float minTolerance) {
  if (n <= 0) return 0.0;
  if (n == 1) return input[0];

  float sorted[12];
  if (n > 12) n = 12;
  for (int i = 0; i < n; i++) sorted[i] = input[i];
  sortFloat(sorted, n);

  float median = (n % 2 == 1)
                   ? sorted[n / 2]
                   : (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0;

  if (n == 2) return median;

  float dev[12];
  for (int i = 0; i < n; i++) dev[i] = fabs(input[i] - median);
  sortFloat(dev, n);

  float mad = (n % 2 == 1)
                ? dev[n / 2]
                : (dev[n / 2 - 1] + dev[n / 2]) / 2.0;

  float sigmaEst  = 1.4826 * mad;
  float threshold = (2.0 * sigmaEst > minTolerance) ? (2.0 * sigmaEst) : minTolerance;

  float sum = 0.0;
  int validCount = 0;
  for (int i = 0; i < n; i++) {
    if (fabs(input[i] - median) <= threshold) {
      sum += input[i];
      validCount++;
    }
  }
  return (validCount > 0) ? (sum / validCount) : median;
}

void pushHistory(SensorHistory &h, float val) {
  h.buf[h.idx] = val;
  h.idx = (h.idx + 1) % HIST_SIZE;
  if (h.count < HIST_SIZE) h.count++;
}

// ==================================================
// ISR SPI: SINKRONISASI PERINTAH 0xAA
// ==================================================
ISR(SPI_STC_vect) {
  byte rx = SPDR;
  if (rx == SYNC_CMD) {
    txIndex = 0;
    SPDR = txPacket[0];
  } else {
    txIndex++;
    if (txIndex < PACKET_SIZE) {
      SPDR = txPacket[txIndex];
    } else {
      SPDR = 0x00;
    }
  }
}

// ==================================================
// INISIALISASI & BACA AHT10/AHT20
// ==================================================
bool initAHT(SafeI2C &wire) {
  wire.begin();
  if (!wire.start()) return false;
  if (!wire.write(0x70)) { wire.stop(); return false; }
  if (!wire.write(0xE1)) { wire.stop(); return false; }
  if (!wire.write(0x08)) { wire.stop(); return false; }
  if (!wire.write(0x00)) { wire.stop(); return false; }
  wire.stop();
  delay(10);
  return true;
}

bool readAHT(SafeI2C &wire, float &outT, float &outH) {
  if (!wire.start()) return false;
  if (!wire.write(0x70)) { wire.stop(); return false; }
  if (!wire.write(0xAC)) { wire.stop(); return false; }
  if (!wire.write(0x33)) { wire.stop(); return false; }
  if (!wire.write(0x00)) { wire.stop(); return false; }
  wire.stop();

  delay(80);

  if (!wire.start()) return false;
  if (!wire.write(0x71)) { wire.stop(); return false; }

  byte buf[6];
  for (int i = 0; i < 6; i++) {
    buf[i] = wire.read(i < 5);
  }
  wire.stop();

  if ((buf[0] & 0x80) == 0) {
    uint32_t rawHum  = ((uint32_t)buf[1] << 12) | ((uint32_t)buf[2] << 4) | ((buf[3] >> 4) & 0x0F);
    uint32_t rawTemp = (((uint32_t)(buf[3] & 0x0F)) << 16) | ((uint32_t)buf[4] << 8) | buf[5];

    float h = (rawHum * 100.0) / 1048576.0;
    float t = (rawTemp * 200.0) / 1048576.0 - 50.0;

    if (t >= 10.0 && t <= 65.0 && h >= 10.0 && h <= 99.0) {
      outT = t;
      outH = h;
      return true;
    }
  }
  return false;
}

// ==================================================
// BACA & KALIBRASI MQ-135 (A7) AGAR SEJAJAR RENTANG MODUL
// ==================================================
uint16_t readRawFilteredMQ() {
  float samples[9];
  for (int i = 0; i < 9; i++) {
    samples[i] = (float)analogRead(PIN_MQ);
    delay(2);
  }
  float cleanMQ = filterOutlierDeviation(samples, 9, 20.0);
  return (uint16_t)constrain((int)round(cleanMQ), 0, 1023);
}

uint16_t calibrateMQ135(uint16_t raw) {
  if (raw <= MQ1_RAW_CLEAN) {
    return (uint16_t)map((long)raw, 0, MQ1_RAW_CLEAN, 0, MQ1_TARGET_CLEAN);
  }
  long mapped = map((long)raw, MQ1_RAW_CLEAN, MQ1_RAW_MAX, MQ1_TARGET_CLEAN, MQ1_TARGET_MAX);
  return (uint16_t)constrain(mapped, MQ1_TARGET_CLEAN, 1023);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("\n==================================================");
  Serial.println("[SYSTEM] SLAVE 1 FINAL - AHT1(A1/A0) AHT2(A3/A2) MQ135(A7)");
  Serial.println("==================================================");

  pinMode(MISO, OUTPUT);
  pinMode(MOSI, INPUT);
  pinMode(SCK, INPUT);
  pinMode(SS_PIN, INPUT_PULLUP);

  aht1_found = initAHT(aht1Wire);
  Serial.println(aht1_found ? "[OK] AHT 1 Terdeteksi!" : "[WARN] AHT 1 Tidak Terdeteksi.");

  aht2_found = initAHT(aht2Wire);
  Serial.println(aht2_found ? "[OK] AHT 2 Terdeteksi!" : "[WARN] AHT 2 Tidak Terdeteksi.");

  SPCR |= _BV(SPE);
  SPCR |= _BV(SPIE);
}

void loop() {
  if (pendingUpdate && digitalRead(SS_PIN) == HIGH) {
    noInterrupts();
    if (digitalRead(SS_PIN) == HIGH) {
      for (int i = 0; i < PACKET_SIZE; i++) {
        txPacket[i] = stagingPacket[i];
      }
      pendingUpdate = false;
    }
    interrupts();
  }

  if (millis() - lastRead >= READ_INTERVAL) {
    lastRead = millis();

    if (!aht1_found) aht1_found = initAHT(aht1Wire);
    if (!aht2_found) aht2_found = initAHT(aht2Wire);

    float rawT = 0, rawH = 0;
    if (aht1_found && readAHT(aht1Wire, rawT, rawH)) {
      pushHistory(t1Hist, rawT);
      pushHistory(h1Hist, rawH);
    }
    if (aht2_found && readAHT(aht2Wire, rawT, rawH)) {
      pushHistory(t2Hist, rawT);
      pushHistory(h2Hist, rawH);
    }

    float cleanT1 = (t1Hist.count > 0) ? filterOutlierDeviation(t1Hist.buf, t1Hist.count, 1.5) : 0.0;
    float cleanH1 = (h1Hist.count > 0) ? filterOutlierDeviation(h1Hist.buf, h1Hist.count, 4.0) : 0.0;
    float cleanT2 = (t2Hist.count > 0) ? filterOutlierDeviation(t2Hist.buf, t2Hist.count, 1.5) : 0.0;
    float cleanH2 = (h2Hist.count > 0) ? filterOutlierDeviation(h2Hist.buf, h2Hist.count, 4.0) : 0.0;

    uint16_t rawMQ = readRawFilteredMQ();
    uint16_t calMQ = calibrateMQ135(rawMQ);

    uint16_t t1_x10 = (uint16_t)constrain((int)round(cleanT1 * 10.0), 0, 1000);
    uint16_t h1_x10 = (uint16_t)constrain((int)round(cleanH1 * 10.0), 0, 1000);
    uint16_t t2_x10 = (uint16_t)constrain((int)round(cleanT2 * 10.0), 0, 1000);
    uint16_t h2_x10 = (uint16_t)constrain((int)round(cleanH2 * 10.0), 0, 1000);

    byte flags = 0;
    if (t1Hist.count > 0) flags |= 0x01;
    if (t2Hist.count > 0) flags |= 0x02;

    stagingPacket[0]  = HEADER_BYTE;
    stagingPacket[1]  = (byte)(t1_x10 >> 8);
    stagingPacket[2]  = (byte)(t1_x10 & 0xFF);
    stagingPacket[3]  = (byte)(h1_x10 >> 8);
    stagingPacket[4]  = (byte)(h1_x10 & 0xFF);
    stagingPacket[5]  = (byte)(t2_x10 >> 8);
    stagingPacket[6]  = (byte)(t2_x10 & 0xFF);
    stagingPacket[7]  = (byte)(h2_x10 >> 8);
    stagingPacket[8]  = (byte)(h2_x10 & 0xFF);
    stagingPacket[9]  = (byte)(calMQ >> 8);
    stagingPacket[10] = (byte)(calMQ & 0xFF);
    stagingPacket[11] = flags;

    byte checksum = 0;
    for (int i = 0; i < PACKET_SIZE - 1; i++) checksum ^= stagingPacket[i];
    stagingPacket[12] = checksum;
    pendingUpdate = true;

    Serial.print("[SLAVE 1] T1:"); Serial.print(cleanT1, 1);
    Serial.print("C H1:");         Serial.print(cleanH1, 1);
    Serial.print("% | T2:");       Serial.print(cleanT2, 1);
    Serial.print("C H2:");         Serial.print(cleanH2, 1);
    Serial.print("% | MQ135:");    Serial.print(calMQ);
    Serial.print(" (Raw:");        Serial.print(rawMQ); Serial.println(")");
  }
}
