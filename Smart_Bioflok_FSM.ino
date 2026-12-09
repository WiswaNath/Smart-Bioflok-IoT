#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <time.h>
#include <ESP32Servo.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

/* ================= KONFIGURASI JARINGAN & SERVER ================= */
const char* ssid = "LivingLab";
const char* password = "LABTengah2026!";
const char* mqtt_server = "192.168.88.88"; 
const int mqtt_port = 1883;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

// TOPIK MQTT DISATUKAN
const char* TOPIC_STREAM = "livinglab/stream";
const char* TOPIC_CMD = "livinglab/cmd";

/* ================= PIN & INSTANSI SENSOR ================= */
Adafruit_ADS1115 ads;
LiquidCrystal_I2C lcd(0x27, 16, 2);

#define ONE_WIRE_BUS 4
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

#define TRIG_PIN 12
#define ECHO_PIN 13

#define FLOW_PIN 14
volatile int pulseCount = 0;
float flowRate = 0.0;
unsigned long totalMilliLitres = 0;
unsigned long oldTimeFlow = 0;

unsigned long lastLogTime = 0;
const long logInterval = 1800000; 

void IRAM_ATTR pulseCounter() { pulseCount++; }

/* ================= KONFIGURASI SERVO ================= */
#define SERVO_REFILL_PIN 18
#define SERVO_DRAIN_PIN 19
Servo servoDrain;
Servo servoRefill;

const int SERVO_DRAIN_TUTUP   = 175;
const int SERVO_DRAIN_BUKA    = 88;
const int SERVO_REFILL_TUTUP  = 175;
const int SERVO_REFILL_BUKA   = 88;

int lastDrainAngle = SERVO_DRAIN_TUTUP;
int lastRefillAngle = SERVO_REFILL_TUTUP;

// PERBAIKAN 1: Timer dan status pergerakan servo dipisah agar independen
unsigned long servoDrainMoveStartTime = 0;
unsigned long servoRefillMoveStartTime = 0;
bool isDrainMoving = false;
bool isRefillMoving = false;

/* ================= PARAMETER KALIBRASI SENSOR ================= */
float phValue = 0;
float tdsValue = 0;
float tempValue = 0;
float waterLevel = 0;
float globalPhVoltage = 0;    
float globalTdsVoltage = 0;  

float voltage_700 = 2.0300; 
float voltage_918 = 2.1000; 

const float TINGGI_TOTAL_BAK = 98.5;
const float NORMAL_POND_TEMP = 25.0; 

// ---> FITUR MODE SIMULASI INDIVIDUAL <---
bool simPhActive = false;
bool simTdsActive = false;
bool simWlActive = false;

float simPh = 7.5;
float simTds = 400;
float simWl = 75;

// Status Error Sensor untuk Notifikasi
String currentSensorError = "";
String lastSensorError = "";

/* ================= LOGIKA SISTEM KONTROL & FSM ================= */
bool systemRunning = false; 
enum SystemState { STANDBY, DRAIN, REFILL, FAIL_SAFE };
SystemState currentState = STANDBY;

String getStateString(SystemState state);

bool isPhDrain = false, isTdsDrain = false, isWlDrain = false, isWlRefill = false;
int drainValveAngle = 0, refillValveAngle = 0; 

unsigned long lastMqttPublish = 0;
unsigned long lastScreenChange = 0;
byte screenIndex = 0;
unsigned long stateStartTime = 0; 
int drainCycleCount = 0;
const int MAX_DRAIN_CYCLES = 5; 

String getStateString(SystemState state) {
  switch(state) {
    case STANDBY: return "STANDBY";
    case DRAIN: return "DRAIN";
    case REFILL: return "REFILL";
    case FAIL_SAFE: return "FAIL_SAFE";
    default: return "UNKNOWN";
  }
}

/* ================= IMPLEMENTASI FILTER DIGITAL SENSOR (MEDIAN FILTER) ================= */

float readTemperature() {
  sensors.requestTemperatures(); 
  float temp = sensors.getTempCByIndex(0); 
  if (temp == DEVICE_DISCONNECTED_C || temp < 0 || temp > 60) return NAN; 
  return temp; 
}

// Parameter currentTemp sudah dihapus
float readPH() {
  const int SAMPLES = 15; 
  float samples[SAMPLES];
  
  // 1. Ambil 15 sampel pembacaan
  for (int i = 0; i < SAMPLES; i++) {
    int16_t adc = ads.readADC_SingleEnded(0);
    samples[i] = ads.computeVolts(adc);
    delay(5); 
  }
  
  // 2. Sorting dari kecil ke besar (Sorting Filter)
  for (int i = 0; i < SAMPLES - 1; i++) {
    for (int j = i + 1; j < SAMPLES; j++) {
      if (samples[i] > samples[j]) {
        float tempSwap = samples[i]; // Diganti jadi tempSwap agar tidak rancu dengan suhu
        samples[i] = samples[j];
        samples[j] = tempSwap;
      }
    }
  }
  
  // 3. Ambil 5 nilai tengah dan rata-ratakan
  float sumVoltage = 0.0;
  for (int i = 5; i <= 9; i++) {
    sumVoltage += samples[i];
  }
  float medianVoltage = sumVoltage / 5.0;
  
  globalPhVoltage = medianVoltage; 

  // 4. Proteksi error hardware / probe tercabut
  if (isnan(medianVoltage) || isinf(medianVoltage) || medianVoltage < 0.05 || medianVoltage > 3.90) {
    return NAN;
  }
 
  // 5. Proteksi pembagian nol pada rumus kalibrasi
  if (fabs(voltage_918 - voltage_700) < 0.0001) {
    return NAN;
  }

  // 6. Hitung nilai pH dengan kalibrasi 2 titik
  float slope = (9.18 - 7.00) / (voltage_918 - voltage_700);
  float rawPH = 7.00 + (slope * (medianVoltage - voltage_700));
  
  if (isnan(rawPH) || isinf(rawPH)) {
    return NAN;
  }
  
  // 7. Batasi output akhir agar tidak lewat dari 0-14
  return constrain(rawPH, 0.0, 14.0);
}

float readTDS(float currentTemp) {
  const int SAMPLES = 15;
  float samples[SAMPLES];

  for (int i = 0; i < SAMPLES; i++) {
    int16_t adc = ads.readADC_SingleEnded(1); 
    samples[i] = adc * 4.096 / 32767.0;
    delay(5);
  }

  for (int i = 0; i < SAMPLES - 1; i++) {
    for (int j = i + 1; j < SAMPLES; j++) {
      if (samples[i] > samples[j]) {
        float t = samples[i];
        samples[i] = samples[j];
        samples[j] = t;
      }
    }
  }

  float medianVoltage = samples[SAMPLES / 2];
  globalTdsVoltage = medianVoltage; 

  if (medianVoltage < 0.05 || medianVoltage > 3.90) return NAN;

  float temp = isnan(currentTemp) ? NORMAL_POND_TEMP : currentTemp;
  float compensationCoefficient = 1.0 + 0.02 * (temp - 25.0);
  float compensationVoltage = medianVoltage / compensationCoefficient;

  float rawTDS = (133.42 * compensationVoltage * compensationVoltage * compensationVoltage
                - 255.86 * compensationVoltage * compensationVoltage
                + 857.39 * compensationVoltage) * 0.5;

  float calibratedTDS = 0;
  if (rawTDS <= 220.0) {
    calibratedTDS = rawTDS * 0.9689; 
  } else if (rawTDS <= 580.0) {
    calibratedTDS = (0.9770 * rawTDS) - 16.15;
  } else {
    calibratedTDS = (1.9816 * rawTDS) - 682.28;
  }

  return max(0.0f, calibratedTDS);
}

float readWaterLevel() {
  const int SAMPLES = 5;
  float samples[SAMPLES];
  int validSamples = 0;

  for (int i = 0; i < SAMPLES; i++) {
    digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    
    long duration = pulseIn(ECHO_PIN, HIGH, 30000); 
    if (duration > 0) {
      float distance = (duration * 0.0343) / 2;
      samples[validSamples] = TINGGI_TOTAL_BAK - distance;
      validSamples++;
    }
    delay(15); 
  }

  if (validSamples < 2) return NAN; 

  for (int i = 0; i < validSamples - 1; i++) {
    for (int j = i + 1; j < validSamples; j++) {
      if (samples[i] > samples[j]) {
        float temp = samples[i];
        samples[i] = samples[j];
        samples[j] = temp;
      }
    }
  }

  float sum = 0;
  int count = 0;
  int startIdx = (validSamples > 3) ? 1 : 0;
  int endIdx = (validSamples > 3) ? validSamples - 1 : validSamples;

  for (int i = startIdx; i < endIdx; i++) {
    sum += samples[i];
    count++;
  }
  return (sum / count) + 2.0;
}

/* ================= OPERASIONAL SISTEM UTAMA ================= */

void calculateWaterFlow() {
  if ((millis() - oldTimeFlow) >= 1000) {
    detachInterrupt(digitalPinToInterrupt(FLOW_PIN));
    flowRate = ((1000.0 / (millis() - oldTimeFlow)) * pulseCount) / 22.9;
    totalMilliLitres += (flowRate / 60) * 1000;
    pulseCount = 0; oldTimeFlow = millis();
    attachInterrupt(digitalPinToInterrupt(FLOW_PIN), pulseCounter, FALLING);
  }
}

// PERBAIKAN 1: Logika pergerakan dan detach servo dilakukan secara independen
void executeServos() {
  int physDrainAngle = map(drainValveAngle, 0, 90, SERVO_DRAIN_TUTUP, SERVO_DRAIN_BUKA);
  int physRefillAngle = map(refillValveAngle, 0, 90, SERVO_REFILL_TUTUP, SERVO_REFILL_BUKA);

  // Proses Servo Drain
  if (physDrainAngle != lastDrainAngle) {
    servoDrain.write(physDrainAngle); // Sinyal PWM aktif kembali
    lastDrainAngle = physDrainAngle; 
    servoDrainMoveStartTime = millis(); 
    isDrainMoving = true; 
  }

  // Proses Servo Refill
  if (physRefillAngle != lastRefillAngle) {
    servoRefill.write(physRefillAngle); // Sinyal PWM aktif kembali
    lastRefillAngle = physRefillAngle; 
    servoRefillMoveStartTime = millis(); 
    isRefillMoving = true; 
  }

  // Mematikan Torsi secara independen untuk Servo Drain
  if (isDrainMoving && (millis() - servoDrainMoveStartTime >= 2000)) {
    servoDrain.writeMicroseconds(0); // Memutus pulsa PWM, servo rileks tanpa detach
    isDrainMoving = false;
    Serial.println("[SERVO] Drain Torsi Dilepas (Aman dari panas).");
  }

  // Mematikan Torsi secara independen untuk Servo Refill
  if (isRefillMoving && (millis() - servoRefillMoveStartTime >= 2000)) {
    servoRefill.writeMicroseconds(0); // Memutus pulsa PWM, servo rileks tanpa detach
    isRefillMoving = false;
    Serial.println("[SERVO] Refill Torsi Dilepas (Aman dari panas).");
  }
}

const unsigned long FSM_TIMEOUT_MS = 30 * 60 * 1000UL; 

void runFSM() {
  static unsigned long lastValidSensorTime = 0;
  if (lastValidSensorTime == 0) lastValidSensorTime = millis();

  // 1. CEK VALIDITAS SENSOR & DETEKSI SENSOR NAN
  if (currentSensorError == "NONE") {
    lastValidSensorTime = millis(); 

    static unsigned long timerSurut = millis();
    if (waterLevel > 70) timerSurut = millis();          
    
    // Logika Refill
    if (millis() - timerSurut > 15000) isWlRefill = true;         
    if (waterLevel >= 75) isWlRefill = false;

    // Logika Drain
    if (waterLevel >= 80) isWlDrain = true;
    else if (waterLevel <= 75) isWlDrain = false;

    // Logika pH
    if (phValue <= 6.5 || phValue >= 9.0) isPhDrain = true;
    else if (phValue >= 7.25 && phValue <= 8.5) isPhDrain = false; 

    // Logika TDS
    if (tdsValue >= 700) isTdsDrain = true;
    else if (tdsValue <= 650) isTdsDrain = false; 
  } 
  else {
    // PERBAIKAN 2: Toleransi sensor error diperlebar menjadi 30 detik
    if (millis() - lastValidSensorTime >= 30000) {
      if (currentState != FAIL_SAFE) {
        currentState = FAIL_SAFE;
        Serial.println("[CRITICAL ALARM] Sensor " + currentSensorError + " NAN menetap! Memaksa masuk FAIL_SAFE.");
      }
    }
  }

  SystemState previousState = currentState;

  // 2. CEK TIMEOUT SAFETY
  if ((currentState == DRAIN || currentState == REFILL) && 
      (millis() - stateStartTime >= FSM_TIMEOUT_MS)) {
    currentState = FAIL_SAFE;
    Serial.println("[ALARM] FSM Timeout 30 Menit! Memaksa masuk FAIL_SAFE.");
  }

  // 3. LOGIKA STATE MACHINE
  switch (currentState) {
    case STANDBY:
      drainValveAngle = 0; refillValveAngle = 0;
      if (millis() - stateStartTime >= 30000) { 
        if (isWlRefill) {
          currentState = REFILL;
          Serial.println("[SAFETY] Air surut terdeteksi! Mengalihkan ke REFILL.");
        } 
        else if (isWlDrain || isPhDrain || isTdsDrain) {
          if (drainCycleCount < MAX_DRAIN_CYCLES) {
              currentState = DRAIN;
          } else {
              currentState = FAIL_SAFE; 
              Serial.println("[CRITICAL] Batas DRAIN harian tercapai!");
          }
        }
      }
      break;

    case DRAIN:
      refillValveAngle = 0; drainValveAngle = 0;
      if (isPhDrain) drainValveAngle = max(drainValveAngle, 45);
      if (isTdsDrain) drainValveAngle = max(drainValveAngle, 60);
      if (isWlDrain) drainValveAngle = max(drainValveAngle, 90);
      
      if (!isWlDrain && !isPhDrain && !isTdsDrain) {
        currentState = STANDBY;
        Serial.println("[SYSTEM] Proses DRAIN Selesai: Kualitas air sudah normal.");
      } 
      else if (isWlRefill) {
        currentState = STANDBY;
        Serial.println("[SAFETY] DRAIN Dipaksa Berhenti: Air mencapai batas minimum. Beralih ke REFILL.");
      }
      break;

    case REFILL:
      drainValveAngle = 0; refillValveAngle = 90;
      if (!isWlRefill) {
        currentState = STANDBY;
      }
      break;

    case FAIL_SAFE:
      drainValveAngle = 0; refillValveAngle = 0;
      if (currentSensorError == "NONE") {
        currentState = STANDBY;
        lastValidSensorTime = millis(); 
        Serial.println("[SYSTEM] Semua sensor pulih, kembali ke STANDBY.");
      }
      break;
  }

  executeServos();

  // 4. LOGIKA PENGIRIMAN DATA TRANSISI (MEMICU TELEGRAM ALARM)
  if (currentState != previousState) {
    if (previousState == DRAIN && currentState == STANDBY) {
        drainCycleCount++;
    }

    Serial.print("FSM Berubah: ");
    Serial.print(getStateString(previousState));
    Serial.print(" -> ");
    Serial.println(getStateString(currentState));

    unsigned long durasiDetikTotal = (millis() - stateStartTime) / 1000;
    String keterangan = "TRANSISI";
    if (previousState == STANDBY && (currentState == DRAIN || currentState == REFILL)) {
      keterangan = "MEMULAI PROSES"; 
      durasiDetikTotal = 0;          
    } else if ((previousState == DRAIN || previousState == REFILL) && currentState == STANDBY) {
      keterangan = "PROSES SELESAI"; 
    } else if (currentState == FAIL_SAFE) {
      keterangan = "ALARM FAIL-SAFE: Sensor Error (" + currentSensorError + ")"; 
    }

    int menit = durasiDetikTotal / 60;
    int detik = durasiDetikTotal % 60;
    String durasiTeks = String(menit) + " menit " + String(detik) + " detik";

    float volMasuk = 0.0;
    if (previousState == REFILL) {
      volMasuk = totalMilliLitres / 1000.0; 
    }

    StaticJsonDocument<512> docLog;
    docLog["state_lama"] = getStateString(previousState);
    docLog["state_baru"] = getStateString(currentState);
    docLog["durasi_detik"] = durasiDetikTotal;
    docLog["durasi_teks"] = durasiTeks;        
    docLog["volume_masuk"] = volMasuk;
    docLog["sudut_drain"] = drainValveAngle;    
    docLog["sudut_refill"] = refillValveAngle;   
    docLog["sensor_error"] = currentSensorError;
    
    // PENAMBAHAN VOLTAGE KE LOG FSM TRANSISI
    docLog["voltage_ph"] = globalPhVoltage;
    docLog["voltage_tds"] = globalTdsVoltage;

    if (isnan(phValue)) docLog["ph_snapshot"] = nullptr; else docLog["ph_snapshot"] = phValue;
    if (isnan(tdsValue)) docLog["tds_snapshot"] = nullptr; else docLog["tds_snapshot"] = tdsValue;
    if (isnan(waterLevel)) docLog["wl_snapshot"] = nullptr; else docLog["wl_snapshot"] = waterLevel;
    if (isnan(tempValue)) docLog["temp_snapshot"] = nullptr; else docLog["temp_snapshot"] = tempValue;
    docLog["keterangan_event"] = keterangan; 
 
    char logBuffer[512];
    serializeJson(docLog, logBuffer);
    mqttClient.publish(TOPIC_STREAM, logBuffer);

    totalMilliLitres = 0;
    stateStartTime = millis();
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  for (int i = 0; i < length; i++) { message += (char)payload[i]; }

  StaticJsonDocument<512> doc;
  DeserializationError error = deserializeJson(doc, message);
  if (error) return;

  if (doc.containsKey("cmd")) {
    String cmd = doc["cmd"].as<String>();

    if (cmd == "start_fsm") {
      systemRunning = true;
      currentState = STANDBY;
      stateStartTime = millis();
      drainCycleCount = 0;

      isPhDrain = false;
      isTdsDrain = false;
      isWlDrain = false;
      isWlRefill = false;

      Serial.println("[CMD] Mode Otomatis (FSM) DIAKTIFKAN. Status Sensor Direset.");
    }
    else if (cmd == "stop_fsm") {
      systemRunning = false;
      drainValveAngle = 0; refillValveAngle = 0;
      executeServos();
      Serial.println("[CMD] Mode Otomatis (FSM) DIMATIKAN.");
    }
    else if (cmd == "manual") {
      if (!systemRunning && !isDrainMoving && !isRefillMoving) {
        
        // Cek data masing-masing agar servo bergerak secara mandiri
        if (doc.containsKey("drain")) {
          drainValveAngle = constrain(doc["drain"].as<int>(), 0, 90);
        }
        if (doc.containsKey("refill")) {
          refillValveAngle = constrain(doc["refill"].as<int>(), 0, 90);
        }
        
        executeServos();
      }
    }
  }
}

void reconnectMQTT() {
  if (!mqttClient.connected()) {
    Serial.print("Mencoba koneksi MQTT...");
    if (mqttClient.connect("ESP32_LivingLab")) {
      mqttClient.subscribe(TOPIC_CMD);
      Serial.println("Terhubung!");
    } else {
      delay(500);
    }
  }
}

void updateLCD() {
  if (millis() - lastScreenChange >= 4000) {
    screenIndex = (screenIndex + 1) % 5;
    lastScreenChange = millis();
  }

  lcd.setCursor(0, 0);
  switch (screenIndex) {
    case 0: if (isnan(phValue)) lcd.print("pH : Error      "); else { lcd.print("pH : "); lcd.print(phValue, 1); lcd.print("      "); } break;
    case 1: if (isnan(tdsValue)) lcd.print("TDS: Error      "); else { lcd.print("TDS: "); lcd.print(tdsValue, 0); lcd.print(" ppm    "); } break;
    case 2: if (isnan(tempValue)) lcd.print("Tmp: Error      "); else { lcd.print("Tmp: "); lcd.print(tempValue, 1); lcd.print("C      "); } break;
    case 3: if (isnan(waterLevel)) lcd.print("Air: Error      "); else { lcd.print("Air: "); lcd.print(waterLevel, 0); lcd.print(" cm    "); } break;
    case 4: lcd.print("Flw: "); lcd.print(flowRate, 1); lcd.print(" L/m    "); break;
  }

  lcd.setCursor(0, 1);
  if ((millis() / 2000) % 2 == 0) {
    if (!systemRunning) { lcd.print("FSM NONAKTIF    "); } 
    else {
      lcd.print("FSM:");
      switch (currentState) {
        case STANDBY:   lcd.print("AKTIF-STBY  "); break;
        case DRAIN:    lcd.print("AKTIF-DRN   "); break;
        case REFILL:    lcd.print("AKTIF-RFL   "); break;
        case FAIL_SAFE: lcd.print("FAIL-SAFE   "); break;
      }
    }
  } else {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 10)) {
      char timeStringBuff[17];
      strftime(timeStringBuff, sizeof(timeStringBuff), "%d/%m/%y %H:%M", &timeinfo);
      lcd.print(timeStringBuff);
    } else {
      lcd.print("Sync Time...    ");
    }
  }
}

void setup() {
  Serial.begin(115200); 
  Wire.begin();

  ESP32PWM::allocateTimer(0); 
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); 
  ESP32PWM::allocateTimer(3);
  servoDrain.setPeriodHertz(50); 
  servoRefill.setPeriodHertz(50);

  servoDrain.write(SERVO_DRAIN_TUTUP);
  servoRefill.write(SERVO_REFILL_TUTUP);

  servoDrain.attach(SERVO_DRAIN_PIN, 500, 2400);
  servoRefill.attach(SERVO_REFILL_PIN, 500, 2400);

  delay(1000);

  lcd.init(); 
  lcd.backlight(); 
  lcd.print("Booting Sistem..");

  pinMode(TRIG_PIN, OUTPUT); 
  pinMode(ECHO_PIN, INPUT);
  pinMode(FLOW_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FLOW_PIN), pulseCounter, FALLING);

  sensors.begin(); 
  ads.begin(); 
  ads.setGain(GAIN_ONE);

  WiFi.begin(ssid, password);
  lcd.setCursor(0, 1);
  lcd.print("Konek WiFi...   ");
  while (WiFi.status() != WL_CONNECTED) { 
    delay(500); 
    Serial.print(".");
  }
  Serial.println("\nWiFi Terhubung!");
  
  configTime(8 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setBufferSize(512);
  mqttClient.setCallback(mqttCallback);

  lcd.clear(); 
  lcd.setCursor(0, 0);
  lcd.print("Sistem Siap!"); 
  delay(1000);

  oldTimeFlow = millis(); 
  stateStartTime = millis();
}

void loop() {
  // 1. AUTO-RECONNECT WIFI
  static unsigned long lastWiFiCheck = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWiFiCheck >= 5000) { 
      Serial.println("[WIFI] Terputus! Mencoba sambung ulang...");
      WiFi.disconnect();
      WiFi.reconnect();
      lastWiFiCheck = millis();
    }
  }

  // 2. FITUR LOG BERKALA (HEARTBEAT - TIAP 30 MENIT)
  if (millis() - lastLogTime >= logInterval) {
    StaticJsonDocument<512> doc;
    doc["state_lama"] = getStateString(currentState); 
    doc["state_baru"] = getStateString(currentState); 
    if (currentState == STANDBY) {
      doc["durasi_teks"] = "Monitoring Kondisi Kolam"; 
      doc["keterangan_event"] = "KONDISI KOLAM STABIL";
    } else if (currentState == FAIL_SAFE) {
      doc["durasi_teks"] = "Pengecekan Sistem Error"; 
      doc["keterangan_event"] = "STATUS BAHAYA (FAIL-SAFE: " + currentSensorError + ")";
    } else {
      doc["durasi_teks"] = "Pengecekan Saat Proses FSM"; 
      doc["keterangan_event"] = "SEDANG DALAM PROSES";
    }
    doc["volume_masuk"] = 0.0;
    doc["sensor_error"] = currentSensorError;

    doc["voltage_ph"] = globalPhVoltage;
    doc["voltage_tds"] = globalTdsVoltage;

    if (isnan(phValue)) doc["ph_snapshot"] = nullptr; else doc["ph_snapshot"] = phValue;
    if (isnan(tdsValue)) doc["tds_snapshot"] = nullptr; else doc["tds_snapshot"] = tdsValue;
    if (isnan(waterLevel)) doc["wl_snapshot"] = nullptr; else doc["wl_snapshot"] = waterLevel;
    if (isnan(tempValue)) doc["temp_snapshot"] = nullptr; else doc["temp_snapshot"] = tempValue;
    doc["sudut_refill"] = refillValveAngle; 
    doc["sudut_drain"] = drainValveAngle;   

    char buffer[512];
    serializeJson(doc, buffer);
    mqttClient.publish(TOPIC_STREAM, buffer); 
    lastLogTime = millis(); 
  }

  // 3. MQTT LOOP
  if (WiFi.status() == WL_CONNECTED) {
    reconnectMQTT();
    mqttClient.loop();
  }

  // SIMULASI VIA SERIAL
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    input.toUpperCase(); 

    if (input.startsWith("WL:")) {
      simWl = input.substring(3).toFloat();
      simWlActive = true;
      Serial.println("\n[SIMULASI] Water Level dipalsukan menjadi: " + String(simWl) + " cm");
    } 
    else if (input.startsWith("PH:")) {
      simPh = input.substring(3).toFloat();
      simPhActive = true;
      Serial.println("\n[SIMULASI] pH dipalsukan menjadi: " + String(simPh));
    } 
    else if (input.startsWith("TDS:")) {
      simTds = input.substring(4).toFloat();
      simTdsActive = true;
      Serial.println("\n[SIMULASI] TDS dipalsukan menjadi: " + String(simTds) + " ppm");
    } 
    else if (input == "RESET") {
      simPhActive = false;
      simTdsActive = false;
      simWlActive = false;
      
      isPhDrain = false;
      isTdsDrain = false;
      isWlDrain = false;
      isWlRefill = false;
      currentState = STANDBY;
      stateStartTime = millis();
      
      Serial.println("\n[SIMULASI DIMATIKAN] Semua sensor fisik kembali aktif & FSM di-reset ke STANDBY!");
    }
  }

  // 4. PEMBACAAN SENSOR BERKALA (SETIAP 5 DETIK)
  static unsigned long lastSensorRead = 0;

  // TAMBAHKAN VARIABEL COUNTER INI (Pencegah glitch sesaat)
  static int tempFailCount = 0;
  static int phFailCount = 0;
  static int tdsFailCount = 0;
  static int wlFailCount = 0;

  if (millis() - lastSensorRead >= 5000) {  
    float realTemp = readTemperature(); 
    float realPh = readPH(); 
    float realTds = readTDS(realTemp);
    float realWaterLevel = readWaterLevel();

    // --- DEBOUNCE / FILTER ERROR SENSOR ---
    if (isnan(realTemp)) {
      tempFailCount++;
      if (tempFailCount >= 3) tempValue = NAN; // Baru benar-benar NAN setelah 3x gagal beruntun
    } else {
      tempFailCount = 0;
      tempValue = realTemp;
    }

    // Blok kode aslimu di bawahnya tetap sama
    if (isnan(realPh)) {
      phFailCount++;
      if (phFailCount >= 3) phValue = NAN;
    } else {
      phFailCount = 0;
      phValue = simPhActive ? simPh : realPh;
    }

    if (isnan(realTds)) {
      tdsFailCount++;
      if (tdsFailCount >= 3) tdsValue = NAN;
    } else {
      tdsFailCount = 0;
      tdsValue = simTdsActive ? simTds : realTds;
    }

    if (isnan(realWaterLevel)) {
      wlFailCount++;
      if (wlFailCount >= 3) waterLevel = NAN;
    } else {
      wlFailCount = 0;
      waterLevel = simWlActive ? simWl : realWaterLevel;
    }

    // EVALUASI ERROR SENSOR NAN
    currentSensorError = "";
    if (isnan(phValue)) currentSensorError += "[pH] ";
    if (isnan(tdsValue)) currentSensorError += "[TDS] ";
    if (isnan(waterLevel)) currentSensorError += "[Water Level] ";
    if (isnan(tempValue)) currentSensorError += "[Suhu] ";
    
    if (currentSensorError == "") {
      currentSensorError = "NONE";
    }

    // INSTANT EMERGENCY ALERT KE MQTT JIKA BARU TERJADI SENSOR NAN
    if (currentSensorError != "NONE" && lastSensorError == "NONE") {
      StaticJsonDocument<512> alertDoc;
      // PERBAIKAN 2: Jangan langsung set "FAIL_SAFE" di notif jika belum masuk state-nya
      alertDoc["state_lama"] = getStateString(currentState);
      alertDoc["state_baru"] = getStateString(currentState); 
      alertDoc["keterangan_event"] = "WARNING: SENSOR " + currentSensorError + " ERROR (NAN)!";
      alertDoc["sensor_error"] = currentSensorError;
      alertDoc["voltage_ph_snapshot"] = globalPhVoltage;
      alertDoc["voltage_tds_snapshot"] = globalTdsVoltage;

      if (isnan(phValue)) alertDoc["ph_snapshot"] = nullptr; else alertDoc["ph_snapshot"] = phValue;
      if (isnan(tdsValue)) alertDoc["tds_snapshot"] = nullptr; else alertDoc["tds_snapshot"] = tdsValue;
      if (isnan(waterLevel)) alertDoc["wl_snapshot"] = nullptr; else alertDoc["wl_snapshot"] = waterLevel;
      if (isnan(tempValue)) alertDoc["temp_snapshot"] = nullptr; else alertDoc["temp_snapshot"] = tempValue;

      char alertBuffer[512];
      serializeJson(alertDoc, alertBuffer);
      mqttClient.publish(TOPIC_STREAM, alertBuffer);
      Serial.println("[EMERGENCY MQTT] Alert Sensor NAN dikirim ke MQTT!");
    }
    lastSensorError = currentSensorError;

    lastSensorRead = millis();  

    Serial.print("[SENSOR STATUS] ");
    Serial.print("Suhu: "); Serial.print(tempValue, 1); Serial.print("C  |  ");
    Serial.print("V_pH: "); Serial.print(globalPhVoltage, 4); Serial.print("V  |  pH: "); Serial.print(phValue, 2); 
    if (simPhActive) Serial.print(" (SIM)");
    Serial.print("  ||  ");
    Serial.print("V_TDS: "); Serial.print(globalTdsVoltage, 4); Serial.print("V  |  TDS: "); Serial.print(tdsValue, 0); 
    if (simTdsActive) Serial.print(" (SIM)");
    Serial.println(" ppm");
    
    Serial.print("Water Level: "); Serial.print(waterLevel); Serial.print(" cm");
    if (simWlActive) Serial.println(" (SIM)");
    else Serial.println();
    
    if (currentSensorError != "NONE") {
      Serial.println("[WARNING] Sensor Error Terdeteksi: " + currentSensorError);
    }
  }
  calculateWaterFlow();

  // 5. TELEMETRI RUTIN KE MQTT
  unsigned long intervalTelemetri;
  if (currentState == DRAIN || currentState == REFILL || (!systemRunning && (drainValveAngle > 0 || refillValveAngle > 0))) {
    intervalTelemetri = 30000; 
  } else {
    intervalTelemetri = 300000; 
  }

  if (millis() - lastMqttPublish >= intervalTelemetri) {
    StaticJsonDocument<512> doc;
    if (isnan(phValue)) doc["ph"] = nullptr; else doc["ph"] = phValue;
    doc["voltage_ph"] = globalPhVoltage;
    if (isnan(tdsValue)) doc["tds"] = nullptr; else doc["tds"] = tdsValue;
    doc["voltage_tds"] = globalTdsVoltage;
    if (isnan(tempValue)) doc["temp"] = nullptr; else doc["temp"] = tempValue;
    if (isnan(waterLevel)) doc["wl"] = nullptr; else doc["wl"] = waterLevel;
    doc["flow"] = flowRate;
    doc["fsm_state"] = systemRunning ? getStateString(currentState) : "MANUAL";
    doc["sudut_servo_refill"] = refillValveAngle;
    doc["sudut_servo_drain"] = drainValveAngle;
    doc["sensor_error"] = currentSensorError;
  
    char buffer[512];
    serializeJson(doc, buffer);
    mqttClient.publish(TOPIC_STREAM, buffer);
    lastMqttPublish = millis();
  }

  // 6. JALANKAN LOGIKA SISTEM UTAMA
  if (systemRunning) { 
    runFSM(); 
  } else { 
    executeServos(); 
  }
  
  updateLCD();
}