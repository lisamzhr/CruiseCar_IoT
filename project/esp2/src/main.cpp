// ===== ESP2: Remote (potensiometer + tombol e-stop -> BLE client) =====
#include <BLEDevice.h>
#include <Arduino.h>
#include "freertos/timers.h"

// Isi dengan MAC yang dicetak ESP1 di Serial Monitor (">>> BLE MAC ESP1 ...")
const char* ESP1_MAC = "AA:BB:CC:DD:EE:FF";

#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_UUID    "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// ---------- PIN ----------
const int PIN_POT = 34;  // potensiometer: kaki kiri 3V3, kanan GND, tengah ke GPIO34
const int PIN_BTN = 14;  // tombol: satu kaki ke GPIO14, satu kaki ke GND
const int PIN_LED = 2;   // LED bawaan board: nyala = terhubung ke ESP1

struct Cmd { uint8_t speed; uint8_t estop; } cmd = {0, 0};
SemaphoreHandle_t mtx;

BLEClient* client;
BLERemoteCharacteristic* chr = nullptr;

// ---------- TASK INPUT ----------
void taskInput(void*) {
  float smooth = 0;
  bool last = HIGH;
  uint32_t lastChange = 0;
  bool estop = false;
  for (;;) {
    long sum = 0;
    for (int i = 0; i < 8; i++) sum += analogRead(PIN_POT);
    int raw = sum / 8;
    int target = constrain(map(raw, 50, 4000, 0, 100), 0, 100);
    smooth = 0.8f * smooth + 0.2f * target;

    bool now = digitalRead(PIN_BTN);
    if (now == LOW && last == HIGH && millis() - lastChange > 250) {  // tekan = toggle e-stop
      estop = !estop;
      lastChange = millis();
    }
    last = now;

    xSemaphoreTake(mtx, portMAX_DELAY);
    cmd.speed = (uint8_t)smooth;
    cmd.estop = estop ? 1 : 0;
    xSemaphoreGive(mtx);

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------- TASK BLE ----------
bool connectToCar() {
  if (!client->connect(BLEAddress(ESP1_MAC))) return false;
  BLERemoteService* s = client->getService(SERVICE_UUID);
  if (!s) { client->disconnect(); return false; }
  chr = s->getCharacteristic(CHAR_UUID);
  if (!chr) { client->disconnect(); return false; }
  return true;
}

void taskBle(void*) {
  for (;;) {
    if (!client->isConnected()) {
      digitalWrite(PIN_LED, LOW);
      Serial.println("Menghubungkan ke ESP1...");
      if (!connectToCar()) {
        Serial.println("Gagal, coba lagi 2 detik");
        vTaskDelay(pdMS_TO_TICKS(2000));
        continue;
      }
      Serial.println("Terhubung!");
    }
    digitalWrite(PIN_LED, HIGH);

    uint8_t pkt[2];
    xSemaphoreTake(mtx, portMAX_DELAY);
    pkt[0] = cmd.speed;
    pkt[1] = cmd.estop;
    xSemaphoreGive(mtx);

    chr->writeValue(pkt, (size_t)2, false);
    Serial.printf("kirim: speed=%d%% estop=%d\n", pkt[0], pkt[1]);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  analogReadResolution(12);

  mtx = xSemaphoreCreateMutex();
  BLEDevice::init("CruiseRemote");
  client = BLEDevice::createClient();

  xTaskCreatePinnedToCore(taskInput, "input", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskBle,   "ble",   8192, NULL, 1, NULL, 1);
}

void loop() { vTaskDelete(NULL); }