
// ESP1: Cruise Control (Motor, Ultrasonic, Blynk, BLE)

#define BLYNK_TEMPLATE_ID   "TMPL6U65uNSNF"
#define BLYNK_TEMPLATE_NAME "FinproIOTKelompok12"
#define BLYNK_AUTH_TOKEN "pLewZWRs_MO5ZzjYY-ZNdQXd3YAofVD4"
#define BLYNK_PRINT Serial
const char* WIFI_SSID = "heng";
const char* WIFI_PASS = "kelompok11";

#include <Arduino.h>
#include "freertos/timers.h"
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// Pin
const int PIN_ENA  = 25;
const int PIN_IN1  = 26;
const int PIN_IN2  = 27;
const int PIN_TRIG = 5;
const int PIN_ECHO = 18;

// Konfigurasi
#define LOW_POWER   1
#define PWM_FREQ    5000
#define PWM_RES     8
#define MIN_PCT     30
#define CTRL_MS     50

#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_UUID    "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// Data yang digunakan bersama
struct Shared {
  float dist = 400;
  int   pwmPct = 0;
  int   targetBle = 0, targetBlynk = 50;
  bool  estopBle = false, estopBlynk = false, estopEff = false;
  bool  bleAlive = false;
  uint32_t lastBleMs = 0;
  float safeDist = 20;
  float kp = 2.0;
} S;

SemaphoreHandle_t mtx;       // Melindungi data bersama
QueueHandle_t     distQ;     // Menyimpan jarak terbaru
TaskHandle_t      ctrlTask;
TimerHandle_t     ctrlTimer;

// Pengaturan PWM untuk ESP32 core 2.x dan 3.x
void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, 0);
#endif
}
void pwmWrite(uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_ENA, duty);
#else
  ledcWrite(0, duty);
#endif
}
void motorSet(float pct) {
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  pwmWrite((uint8_t)(pct * 255.0f / 100.0f));
}

// BLE server
class SrvCb : public BLEServerCallbacks {
  void onDisconnect(BLEServer*) { BLEDevice::startAdvertising(); }
};
class CharCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    uint8_t* d = c->getData();
    size_t n = c->getLength();
    if (n >= 2) {
      xSemaphoreTake(mtx, portMAX_DELAY);
      S.targetBle = constrain((int)d[0], 0, 100);
      S.estopBle = d[1] != 0;
      S.lastBleMs = millis();
      xSemaphoreGive(mtx);
    }
  }
};
void bleInit() {
  BLEDevice::init("CruiseCar");
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService* svc = srv->createService(SERVICE_UUID);
  BLECharacteristic* ch = svc->createCharacteristic(
      CHAR_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  ch->setCallbacks(new CharCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("\nBLE MAC ESP1: %s\n\n", BLEDevice::getAddress().toString().c_str());
}

// Membaca jarak dari sensor ultrasonik
float readOnce() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long d = pulseIn(PIN_ECHO, HIGH, 25000);
  if (d == 0) return 400;
  return d * 0.0343f / 2.0f;
}

// Task sensor
void taskSensor(void*) {
  for (;;) {
    float a = readOnce(); vTaskDelay(pdMS_TO_TICKS(10));
    float b = readOnce(); vTaskDelay(pdMS_TO_TICKS(10));
    float c = readOnce();
    float m = max(min(a, b), min(max(a, b), c));
    xQueueOverwrite(distQ, &m);
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// Task kontrol motor
void ctrlTimerCb(TimerHandle_t) { xTaskNotifyGive(ctrlTask); }

void taskControl(void*) {
  float dist = 400;
  int cnt = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    float d;
    if (xQueuePeek(distQ, &d, 0) == pdTRUE) dist = d;

    xSemaphoreTake(mtx, portMAX_DELAY);
    bool alive = S.lastBleMs && (millis() - S.lastBleMs < 1500);
    int target = alive ? S.targetBle : S.targetBlynk;
    bool estop = (alive && S.estopBle) || S.estopBlynk;
    float safe = S.safeDist, kp = S.kp;
    xSemaphoreGive(mtx);

    float pct = 0;
    if (!estop && target > 0) {
      float err = dist - safe;
      if (err > 1.0f) {
        pct = kp * err;
        if (pct > target) pct = target;
        if (pct < MIN_PCT) pct = (target < MIN_PCT) ? target : MIN_PCT;
      }
    }
    motorSet(pct);

    xSemaphoreTake(mtx, portMAX_DELAY);
    S.dist = dist; S.pwmPct = (int)pct; S.estopEff = estop; S.bleAlive = alive;
    xSemaphoreGive(mtx);

    if (++cnt >= 10) {
      cnt = 0;
      Serial.printf("Jarak: %.1f cm | Target: %d%% | PWM: %d%% | E-stop: %d | Mode: %s\n",
                    dist, target, (int)pct, estop, alive ? "BLE" : "BLYNK");
    }
  }
}

// Blynk
// V0: Jarak | V1: PWM | V2: Target
// V3: Jarak aman | V4: Kp | V5: E-stop | V6: Status
BLYNK_CONNECTED() { Blynk.syncVirtual(V2, V3, V4, V5); }
BLYNK_WRITE(V2) { xSemaphoreTake(mtx, portMAX_DELAY); S.targetBlynk = constrain(param.asInt(), 0, 100); xSemaphoreGive(mtx); }
BLYNK_WRITE(V3) { xSemaphoreTake(mtx, portMAX_DELAY); S.safeDist = param.asFloat(); xSemaphoreGive(mtx); }
BLYNK_WRITE(V4) { xSemaphoreTake(mtx, portMAX_DELAY); S.kp = param.asFloat(); xSemaphoreGive(mtx); }
BLYNK_WRITE(V5) { xSemaphoreTake(mtx, portMAX_DELAY); S.estopBlynk = param.asInt() != 0; xSemaphoreGive(mtx); }

// Menghubungkan ESP32 ke WiFi dan Blynk
void taskBlynk(void*) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.setSleep(true);
  Blynk.config(BLYNK_AUTH_TOKEN);
  uint32_t lastPush = 0, lastEvt = 0;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      if (!Blynk.connected()) Blynk.connect(5000);
      if (Blynk.connected()) {
        Blynk.run();
        if (millis() - lastPush > 500) {
          lastPush = millis();
          xSemaphoreTake(mtx, portMAX_DELAY);
          Shared c = S;
          xSemaphoreGive(mtx);
          String st = c.estopEff ? "E-STOP" : (c.pwmPct == 0 ? "BERHENTI" : "JALAN");
          st += c.bleAlive ? " | REMOTE" : " | BLYNK";
          Blynk.virtualWrite(V0, c.dist);
          Blynk.virtualWrite(V1, c.pwmPct);
          Blynk.virtualWrite(V6, st);
          if (c.dist < c.safeDist && !c.estopEff && millis() - lastEvt > 30000) {
            lastEvt = millis();
            Blynk.logEvent("jarak_kritis", "Objek terlalu dekat, mobil berhenti!");
          }
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// Inisialisasi sistem
void setup() {
  Serial.begin(115200);
#if LOW_POWER
  setCpuFrequencyMhz(80);
#endif
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pwmInit();
  motorSet(0);

  mtx = xSemaphoreCreateMutex();
  distQ = xQueueCreate(1, sizeof(float));

  bleInit();

  xTaskCreatePinnedToCore(taskSensor,  "sensor",  4096, NULL, 2, NULL,      1);
  xTaskCreatePinnedToCore(taskControl, "control", 4096, NULL, 3, &ctrlTask, 1);
  ctrlTimer = xTimerCreate("ctrl", pdMS_TO_TICKS(CTRL_MS), pdTRUE, NULL, ctrlTimerCb);
  xTimerStart(ctrlTimer, 0);
  xTaskCreatePinnedToCore(taskBlynk,   "blynk",   8192, NULL, 1, NULL,      0);
}

void loop() { vTaskDelete(NULL); }
