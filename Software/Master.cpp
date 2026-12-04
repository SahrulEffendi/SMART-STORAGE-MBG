#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <MFRC522.h>
#include <math.h>

// ==================================================
// KONFIGURASI PIN ARDUINO MEGA 2560 (FINAL)
// ==================================================
#define SS1_PIN 48         
#define SS2_PIN 49        

#define SS_NFC_PIN 53     
#define RST_NFC_PIN 5     

#define RS485_DE_RE 11     

#define RELAY1 38         
#define RELAY2 36          
#define BUZZER_PIN 7       
#define LED_PIN 22        

// Pengaturan Tipe Buzzer
#define BUZZER_ACTIVE_LOW false
#define BUZZER_IS_PASSIVE false

// Ambang batas bunyi alarm gas
#define MQ1_ALARM_LIMIT   750
#define MQ2_ALARM_LIMIT   750
#define USE_MQ3_D2_ALARM  false

// Protokol SPI Sinkronisasi & Checksum
const byte SYNC_CMD    = 0xAA;
const byte HEADER_BYTE = 0xA5;
const byte PACKET_SIZE = 13;

LiquidCrystal_I2C lcd(0x27, 16, 2);
MFRC522 mfrc522(SS_NFC_PIN, RST_NFC_PIN);

bool slave1Online = false;
bool slave2Online = false;
bool nfcAllowed   = true;

// Status Koneksi ESP32 Bridge
bool esp32Online           = false;
String esp32StatusDetail   = "WAITING...";
unsigned long lastEspSeen  = 0;
const unsigned long ESP_TIMEOUT = 15000; // 15 detik tanpa laporan = OFFLINE

struct SensorData {
  float temp1, hum1, temp2, hum2;
  uint16_t mq;
  bool aht1Ok, aht2Ok, mqDigitalAlarm;
};

SensorData slave1Data = {0, 0, 0, 0, 0, false, false, false};
SensorData slave2Data = {0, 0, 0, 0, 0, false, false, false};

float lastGoodTemp = 0.0;
float lastGoodHum  = 0.0;

String lastAccessStatus = "NONE";
String lastAccessUID    = "-";

unsigned long lastSensorUpdate = 0;
unsigned long lastRfidCheck    = 0;
const unsigned long SENSOR_INTERVAL = 2000;
const unsigned long RFID_INTERVAL   = 150;

// ==================================================
// KONTROL BUZZER (PIN 7) & LCD AUTO-DETECT
// ==================================================
void buzzerOn() {
  if (BUZZER_IS_PASSIVE) {
    tone(BUZZER_PIN, 2000);
  } else {
    digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? LOW : HIGH);
  }
}

void buzzerOff() {
  if (BUZZER_IS_PASSIVE) {
    noTone(BUZZER_PIN);
  } else {
    digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? HIGH : LOW);
  }
}

void buzzerBeep(int durationMs) {
  buzzerOn();
  delay(durationMs);
  buzzerOff();
}

void initLCDAuto() {
  Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);
#endif

  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() == 0) {
    lcd = LiquidCrystal_I2C(0x27, 16, 2);
    Serial.println("[LCD] Terdeteksi pada Alamat: 0x27");
  } else {
    Wire.beginTransmission(0x3F);
    if (Wire.endTransmission() == 0) {
      lcd = LiquidCrystal_I2C(0x3F, 16, 2);
      Serial.println("[LCD] Terdeteksi pada Alamat: 0x3F");
    } else {
      Serial.println("[ERROR] LCD I2C Tidak Ditemukan!");
    }
  }
  lcd.init();
  lcd.backlight();
  lcd.clear();
}

// ==================================================
// RECOVERY MODUL RFID RC522 (ANTI-LOCKUP SETELAH RELAY)
// ==================================================
void recoverRFID() {
  digitalWrite(SS1_PIN, HIGH);
  digitalWrite(SS2_PIN, HIGH);
  digitalWrite(SS_NFC_PIN, HIGH);
  delay(20);
  SPI.begin();
  mfrc522.PCD_Init();
}

// ==================================================
// KONTROL DUAL-DIRECTION MODUL RS485 (SERIAL1)
// ==================================================
void sendRS485(const String &msg) {
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(50);

  Serial1.println(msg);
  Serial1.flush();
  delayMicroseconds(50);

  digitalWrite(RS485_DE_RE, LOW);
}

// ==================================================
// CEK STATUS KONEKSI ESP32
// ==================================================
bool isEsp32Connected() {
  if (!esp32Online) return false;
  if (millis() - lastEspSeen > ESP_TIMEOUT) {
    esp32Online = false;
    esp32StatusDetail = "OFFLINE (TIMEOUT)";
    return false;
  }
  return true;
}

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

float combineSensorsCutOutlier(float vals[], int n, float minTol, float lastGood, int &keptCount) {
  keptCount = 0;
  if (n <= 0) return lastGood;
  if (n == 1) {
    keptCount = 1;
    return vals[0];
  }

  if (n == 2) {
    if (fabs(vals[0] - vals[1]) > (minTol * 2.5) && lastGood > 0.0) {
      keptCount = 1;
      return (fabs(vals[0] - lastGood) <= fabs(vals[1] - lastGood)) ? vals[0] : vals[1];
    }
    keptCount = 2;
    return (vals[0] + vals[1]) / 2.0;
  }

  float sorted[8];
  if (n > 8) n = 8;
  for (int i = 0; i < n; i++) sorted[i] = vals[i];
  sortFloat(sorted, n);

  float median = (n % 2 == 1)
                   ? sorted[n / 2]
                   : (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0;

  float dev[8];
  for (int i = 0; i < n; i++) dev[i] = fabs(vals[i] - median);
  sortFloat(dev, n);

  float mad = (n % 2 == 1)
                ? dev[n / 2]
                : (dev[n / 2 - 1] + dev[n / 2]) / 2.0;

  float sigmaEst  = 1.4826 * mad;
  float threshold = (2.0 * sigmaEst > minTol) ? (2.0 * sigmaEst) : minTol;

  float sum = 0.0;
  for (int i = 0; i < n; i++) {
    if (fabs(vals[i] - median) <= threshold) {
      sum += vals[i];
      keptCount++;
    }
  }

  if (keptCount == 0) {
    keptCount = 1;
    return median;
  }
  return sum / keptCount;
}

// ==================================================
// BACA DATA SPI SLAVE NANO
// ==================================================
bool readSPIOnce(int ssPin, SensorData &outData) {
  byte buf[PACKET_SIZE] = {0};

  SPI.beginTransaction(SPISettings(100000, MSBFIRST, SPI_MODE0));

  digitalWrite(SS_NFC_PIN, HIGH);
  digitalWrite(SS1_PIN, HIGH);
  digitalWrite(SS2_PIN, HIGH);

  digitalWrite(ssPin, LOW);
  delayMicroseconds(50);

  SPI.transfer(SYNC_CMD);
  delayMicroseconds(150);

  for (int i = 0; i < PACKET_SIZE; i++) {
    buf[i] = SPI.transfer(0x00);
    delayMicroseconds(100);
  }

  digitalWrite(ssPin, HIGH);
  SPI.endTransaction();

  if (buf[0] != HEADER_BYTE) return false;

  byte calcChecksum = 0;
  for (int i = 0; i < PACKET_SIZE - 1; i++) {
    calcChecksum ^= buf[i];
  }
  if (calcChecksum != buf[12]) return false;

  uint16_t t1_x10 = ((uint16_t)buf[1] << 8) | buf[2];
  uint16_t h1_x10 = ((uint16_t)buf[3] << 8) | buf[4];
  uint16_t t2_x10 = ((uint16_t)buf[5] << 8) | buf[6];
  uint16_t h2_x10 = ((uint16_t)buf[7] << 8) | buf[8];
  uint16_t mqVal  = ((uint16_t)buf[9] << 8) | buf[10];
  byte flags      = buf[11];

  if (mqVal > 1023) return false;

  outData.temp1          = t1_x10 / 10.0;
  outData.hum1           = h1_x10 / 10.0;
  outData.temp2          = t2_x10 / 10.0;
  outData.hum2           = h2_x10 / 10.0;
  outData.mq             = mqVal;
  outData.aht1Ok         = (flags & 0x01) != 0;
  outData.aht2Ok         = (flags & 0x02) != 0;
  outData.mqDigitalAlarm = (flags & 0x04) != 0;

  return true;
}

bool readSPI(int ssPin, SensorData &outData) {
  for (int attempt = 0; attempt < 2; attempt++) {
    if (readSPIOnce(ssPin, outData)) return true;
    delay(2);
  }
  return false;
}

// ==================================================
// KONTROL PINTU & RELAY + AUTO-RECOVERY RC522
// ==================================================
void triggerDoor(int doorNumber, String uid) {
  if (!nfcAllowed) {
    buzzerBeep(300);
    Serial.println("[NFC REJECTED] Akses NFC Dikunci");
    sendRS485("[LOG] NFC_REJECTED|DOOR:" + String(doorNumber));
    return;
  }

  Serial.println("[ACCESS GRANTED] Membuka Pintu " + String(doorNumber) + " | UID: " + uid);
  sendRS485("[ACCESS GRANTED] DOOR:" + String(doorNumber) + "|UID:" + uid);

  buzzerBeep(120);

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("ACCESS GRANTED");
  lcd.setCursor(0, 1); lcd.print("DOOR " + String(doorNumber) + " OPEN");

  int activeRelay = (doorNumber == 1) ? RELAY1 : RELAY2;
  digitalWrite(activeRelay, LOW);  // Relay ON (Active LOW)

  delay(2000);
  digitalWrite(activeRelay, HIGH); // Relay OFF (Terkunci kembali)

  delay(80);
  recoverRFID();

  Serial.println("[DOOR LOCKED] Pintu " + String(doorNumber) + " Terkunci Kembali");
  lcd.clear();
}

// ==================================================
// TRANSMISI TELEMETRI (USB, ESP32, & RS485)
// ==================================================
void sendTelemetry() {
  float validTemps[4];
  float validHums[4];
  int tCount = 0;
  int hCount = 0;

  if (slave1Online) {
    if (slave1Data.aht1Ok && slave1Data.temp1 >= 10.0 && slave1Data.temp1 <= 65.0) validTemps[tCount++] = slave1Data.temp1;
    if (slave1Data.aht2Ok && slave1Data.temp2 >= 10.0 && slave1Data.temp2 <= 65.0) validTemps[tCount++] = slave1Data.temp2;
    if (slave1Data.aht1Ok && slave1Data.hum1  >= 10.0 && slave1Data.hum1  <= 99.0) validHums[hCount++]  = slave1Data.hum1;
    if (slave1Data.aht2Ok && slave1Data.hum2  >= 10.0 && slave1Data.hum2  <= 99.0) validHums[hCount++]  = slave1Data.hum2;
  }
  if (slave2Online) {
    if (slave2Data.aht1Ok && slave2Data.temp1 >= 10.0 && slave2Data.temp1 <= 65.0) validTemps[tCount++] = slave2Data.temp1;
    if (slave2Data.aht2Ok && slave2Data.temp2 >= 10.0 && slave2Data.temp2 <= 65.0) validTemps[tCount++] = slave2Data.temp2;
    if (slave2Data.aht1Ok && slave2Data.hum1  >= 10.0 && slave2Data.hum1  <= 99.0) validHums[hCount++]  = slave2Data.hum1;
    if (slave2Data.aht2Ok && slave2Data.hum2  >= 10.0 && slave2Data.hum2  <= 99.0) validHums[hCount++]  = slave2Data.hum2;
  }

  int keptT = 0, keptH = 0;
  float finalTemp = combineSensorsCutOutlier(validTemps, tCount, 2.0, lastGoodTemp, keptT);
  float finalHum  = combineSensorsCutOutlier(validHums,  hCount, 5.0, lastGoodHum,  keptH);

  if (tCount > 0) lastGoodTemp = finalTemp;
  if (hCount > 0) lastGoodHum  = finalHum;

  uint16_t mq1 = slave1Online ? slave1Data.mq : 0;
  uint16_t mq2 = slave2Online ? slave2Data.mq : 0;
  bool espOk   = isEsp32Connected();

  if (slave1Online && slave2Online) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  static bool gasAlarmActive = false;
  bool gasDanger = (mq1 >= MQ1_ALARM_LIMIT) ||
                   (mq2 >= MQ2_ALARM_LIMIT) ||
                   (USE_MQ3_D2_ALARM && slave2Online && slave2Data.mqDigitalAlarm);
  if (gasDanger) {
    buzzerOn();
    gasAlarmActive = true;
  } else if (gasAlarmActive) {
    buzzerOff();
    gasAlarmActive = false;
  }

  // 1. Log Debug USB PC
  Serial.println("\n==================================================");
  Serial.println("       MBG MASTER - STATUS TELEMETRI LOKAL        ");
  Serial.println("==================================================");

  Serial.print(" [SLAVE 1 (Pin 48)] Status: ");
  if (slave1Online) {
    Serial.print("ONLINE | T1: "); Serial.print(slave1Data.temp1, 1);
    Serial.print("C H1: "); Serial.print(slave1Data.hum1, 0);
    Serial.print("% | T2: "); Serial.print(slave1Data.temp2, 1);
    Serial.print("C H2: "); Serial.print(slave1Data.hum2, 0);
    Serial.print("% | MQ135: "); Serial.println(slave1Data.mq);
  } else {
    Serial.println("OFFLINE / MATI");
  }

  Serial.print(" [SLAVE 2 (Pin 49)] Status: ");
  if (slave2Online) {
    Serial.print("ONLINE | T1: "); Serial.print(slave2Data.temp1, 1);
    Serial.print("C H1: "); Serial.print(slave2Data.hum1, 0);
    Serial.print("% | T2: "); Serial.print(slave2Data.temp2, 1);
    Serial.print("C H2: "); Serial.print(slave2Data.hum2, 0);
    Serial.print("% | MQ3: "); Serial.println(slave2Data.mq);
  } else {
    Serial.println("OFFLINE / MATI");
  }

  Serial.println(" [ESP32 BRIDGE] Status: " + String(espOk ? "TERKONEKSI" : "TERPUTUS") + " (" + esp32StatusDetail + ")");

  // 2. Update LCD Monitor
  lcd.setCursor(0, 0);
  lcd.print("T:" + String(finalTemp, 1) + "C H:" + String(finalHum, 0) + "%    ");
  lcd.setCursor(0, 1);
  lcd.print("S1:" + String(mq1) + " S2:" + String(mq2) + "   ");

  // 3. Format Payload untuk ESP32 (tetap standar) & RS485 (ditambah status ESP)
  String basePayload = "T:" + String(finalTemp, 1) +
                       "|H:" + String(finalHum, 0) +
                       "|MQ1:" + String(mq1) +
                       "|MQ2:" + String(mq2) +
                       "|S1OK:" + String(slave1Online ? 1 : 0) +
                       "|S2OK:" + String(slave2Online ? 1 : 0) +
                       "|ACC:" + lastAccessStatus +
                       "|UID:" + lastAccessUID;

  String rs485Payload = basePayload + "|ESP:" + String(espOk ? 1 : 0);

  Serial.println(" [PAYLOAD RS485] -> " + rs485Payload);
  Serial.println("==================================================");

  // 4. Kirim ke ESP32 (Serial2) dan RS485 (Serial1)
  Serial2.println(basePayload);
  sendRS485(rs485Payload);

  lastAccessStatus = "NONE";
  lastAccessUID    = "-";
}

// ==================================================
// PARSING PERINTAH & LAPORAN STATUS MULTI-CHANNEL SERIAL
// ==================================================
void executeCommand(String cmd, String source) {
  cmd.trim();
  if (cmd.length() < 3) return;

  for (unsigned int i = 0; i < cmd.length(); i++) {
    if ((byte)cmd[i] < 32 || (byte)cmd[i] > 126) return;
  }

  // Tangkap laporan status koneksi dari ESP32 lalu teruskan ke RS485 & USB PC
  if (source == "ESP32" && cmd.startsWith("ESP_STATUS:")) {
    esp32Online       = true;
    lastEspSeen       = millis();
    esp32StatusDetail = cmd.substring(11);

    String forwardMsg = "[ESP32] " + esp32StatusDetail;
    Serial.println(forwardMsg);
    sendRS485(forwardMsg);
    return;
  }

  Serial.println("\n[CMD RECEIVED FROM " + source + "] -> " + cmd);

  if (cmd == "PING") {
    Serial2.println("PONG: MBG SYSTEM ONLINE");
    sendRS485("PONG: MBG SYSTEM ONLINE");
  } else if (cmd == "PING_ESP") {
    Serial2.println("PING_ESP");
    sendRS485("[MASTER] Cek koneksi ESP32 dikirim...");
  } else if (cmd == "NFC_ENABLE") {
    nfcAllowed = true;
    sendRS485("LOG: NFC PERMISSION ENABLED");
  } else if (cmd == "NFC_DISABLE") {
    nfcAllowed = false;
    sendRS485("LOG: NFC PERMISSION DISABLED");
  } else if (cmd == "TEST_BUZZER") {
    buzzerBeep(250);
    Serial.println("[LOG] BUZZER PIN 7 TESTED");
  } else if (cmd.startsWith("TAP_NFC_1:")) {
    triggerDoor(1, cmd.substring(10));
  } else if (cmd.startsWith("TAP_NFC_2:")) {
    triggerDoor(2, cmd.substring(10));
  }
}

void processCommands() {
  if (Serial.available())  executeCommand(Serial.readStringUntil('\n'), "USB PC");
  if (Serial2.available()) executeCommand(Serial2.readStringUntil('\n'), "ESP32");
  if (Serial1.available()) executeCommand(Serial1.readStringUntil('\n'), "RS485");
}

// ==================================================
// SETUP
// ==================================================
void setup() {
  Serial.begin(9600);
  Serial1.begin(9600);
  Serial2.begin(9600);

  Serial.setTimeout(50);
  Serial1.setTimeout(50);
  Serial2.setTimeout(50);

  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);

  pinMode(SS1_PIN, OUTPUT);
  pinMode(SS2_PIN, OUTPUT);
  pinMode(SS_NFC_PIN, OUTPUT);
  digitalWrite(SS1_PIN, HIGH);
  digitalWrite(SS2_PIN, HIGH);
  digitalWrite(SS_NFC_PIN, HIGH);

  pinMode(RELAY1, OUTPUT);
  pinMode(RELAY2, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(RELAY1, HIGH);
  digitalWrite(RELAY2, HIGH);
  digitalWrite(LED_PIN, HIGH);
  buzzerOff();

  initLCDAuto();

  SPI.begin();
  mfrc522.PCD_Init();

  lcd.setCursor(0, 0); lcd.print("MBG SYSTEM");
  lcd.setCursor(0, 1); lcd.print("Starting...");

  buzzerBeep(100);
  delay(100);
  buzzerBeep(100);

  delay(800);
  lcd.clear();

  Serial.println("\n==================================================");
  Serial.println("   MBG SMART STORAGE - ARDUINO MEGA MASTER READY   ");
  Serial.println("   RS485 (Serial1) & ESP32 (Serial2) Active        ");
  Serial.println("==================================================\n");

  sendRS485("SYSTEM: MBG MASTER BOOT OK");
  Serial2.println("PING_ESP"); // Minta laporan status awal ESP32 saat Master menyala
}

// ==================================================
// LOOP UTAMA
// ==================================================
void loop() {
  unsigned long now = millis();

  // 1. UPDATE DATA SLAVE NANO VIA SPI (Tiap 2 detik)
  if (now - lastSensorUpdate >= SENSOR_INTERVAL) {
    lastSensorUpdate = now;

    slave1Online = readSPI(SS1_PIN, slave1Data);
    delay(5);
    slave2Online = readSPI(SS2_PIN, slave2Data);

    sendTelemetry();
  }

  // 2. PROSES PERINTAH & LAPORAN STATUS ESP32
  processCommands();

  // 3. PEMBACAAN RFID RC522 + DETEKSI REGISTER ANTENA
  if (now - lastRfidCheck >= RFID_INTERVAL) {
    lastRfidCheck = now;

    digitalWrite(SS1_PIN, HIGH);
    digitalWrite(SS2_PIN, HIGH);

    byte v = mfrc522.PCD_ReadRegister(mfrc522.VersionReg);
    byte txCtrl = mfrc522.PCD_ReadRegister(mfrc522.TxControlReg);

    if (v == 0x00 || v == 0xFF || (txCtrl & 0x03) != 0x03) {
      recoverRFID();
      return;
    }

    if (mfrc522.PICC_IsNewCardPresent() && mfrc522.PICC_ReadCardSerial()) {
      String uid = "";
      for (byte i = 0; i < mfrc522.uid.size; i++) {
        uid += String(mfrc522.uid.uidByte[i] < 0x10 ? "0" : "");
        uid += String(mfrc522.uid.uidByte[i], HEX);
      }
      uid.toUpperCase();

      Serial.println("\n--------------------------------------------------");
      Serial.println(" [NFC SCANNED] UID Kartu Terdeteksi: " + uid);
      Serial.println("--------------------------------------------------");

      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();

      if (uid == "93FFB20D") {
        lastAccessStatus = "GRANTED1";
        lastAccessUID = uid;
        sendTelemetry();
        triggerDoor(1, uid);
      }
      else if (uid == "E5F6G7H8") {
        lastAccessStatus = "GRANTED2";
        lastAccessUID = uid;
        sendTelemetry();
        triggerDoor(2, uid);
      }
      else {
        lastAccessStatus = "DENIED";
        lastAccessUID = uid;
        sendTelemetry();

        Serial.println("[ACCESS DENIED] Kartu Belum Terdaftar!");
        sendRS485("[ACCESS DENIED] UID:" + uid);

        buzzerBeep(800);

        lcd.clear();
        lcd.setCursor(0, 0); lcd.print("ACCESS DENIED");
        lcd.setCursor(0, 1); lcd.print("UID:" + uid);
        delay(2000);
        lcd.clear();
      }
    }
  }
}
