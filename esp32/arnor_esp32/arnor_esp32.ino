// Arnor Dash — ESP32-S3 CAN/OBD modülü
// designed by Can Berk Yarar · Arnor Garage
//
// Katmanlar:
//   1) CAN (TWAI, 500 kbit/s, D-CAN: OBD pin 6/14)
//   2) ELM327 uyumlu yorumlayıcı + ISO-TP (elm.h) — OBD ve BMW UDS (ATSH6F1 / ATCEA12 / ATCRA612)
//   3) Dağıtım: WiFi (AP "Arnor-Dash", TCP 192.168.4.1:35000), BLE (FFF0/FFF1/FFF2), USB seri
//   (ileride) 4) ESP-NOW ile LCD gösterge
//
// Bağlantı: SN65HVD230  CTX -> GPIO5, CRX -> GPIO4, 3V3, GND
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "driver/twai.h"
#include "esp_sleep.h"
#include "freertos/queue.h"
#include "elm.h"

#define FW_VERSION "1.1"
#define PIN_CAN_TX GPIO_NUM_5
#define PIN_CAN_RX GPIO_NUM_4

static const char* AP_SSID = "Arnor-Dash";
static const char* AP_PASS = "arnordash";   // en az 8 karakter (WPA2)
static const uint16_t TCP_PORT = 35000;
static const char* BLE_NAME = "Arnor-OBD";

// Uyku: istemci yok + CAN sessiz + bu süre geçti -> derin uyku
static const uint32_t IDLE_MS = 120000;       // 2 dk
static const uint32_t TIMER_WAKE_S = 60;      // her 60 sn kısa uyanış
static const uint32_t TIMER_GRACE_MS = 15000; // zamanlayıcı uyanışında bekleme

// ---------------- CAN katmanı ----------------
static volatile uint32_t lastCanRx = 0;
static bool canOk = false;

struct TwaiCan : CanIf {
  bool send(const CanFrame& f) override {
    if (!canOk) return false;
    twai_message_t m = {};
    m.identifier = f.id;
    m.data_length_code = f.len;
    memcpy(m.data, f.d, 8);
    return twai_transmit(&m, pdMS_TO_TICKS(50)) == ESP_OK;
  }
  bool recv(CanFrame& f, uint32_t timeoutMs) override {
    if (!canOk) { delay(timeoutMs ? timeoutMs : 1); return false; }
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(timeoutMs)) != ESP_OK) return false;
    lastCanRx = millis();
    if (m.extd || m.rtr) return false;
    f.id = m.identifier;
    f.len = m.data_length_code > 8 ? 8 : m.data_length_code;
    memcpy(f.d, m.data, 8);
    return true;
  }
  uint32_t ms() override { return millis(); }
  void delayMs(uint32_t d) override { delay(d); }
};

static TwaiCan can;
static Elm elm(can);

static void canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 8;
  g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fl = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canOk = twai_driver_install(&g, &t, &fl) == ESP_OK && twai_start() == ESP_OK;
  Serial.printf("[CAN] %s\n", canOk ? "hazir (500k)" : "BASLATILAMADI");
}

static void canService() {
  if (!canOk) return;
  uint32_t al;
  if (twai_read_alerts(&al, 0) == ESP_OK) {
    if (al & TWAI_ALERT_BUS_OFF) { Serial.println("[CAN] bus-off, kurtariliyor"); twai_initiate_recovery(); }
    if (al & TWAI_ALERT_BUS_RECOVERED) { twai_start(); Serial.println("[CAN] tekrar aktif"); }
  }
}

// ---------------- Dağıtım katmanı ----------------
enum Src { SRC_SERIAL = 0, SRC_TCP = 1, SRC_BLE = 2 };
static int cur = SRC_SERIAL;  // Src (Arduino prototipleri için int)
static std::string lineBuf[3];

static WiFiServer server(TCP_PORT);
static WiFiClient client;

static BLECharacteristic* bleTx = nullptr;
static volatile bool bleConn = false;
static QueueHandle_t bleQ;
static uint32_t lastActivity = 0;

static void writeTo(int s, const std::string& t) {
  if (t.empty()) return;
  if (s == SRC_SERIAL) { Serial.write((const uint8_t*)t.data(), t.size()); return; }
  if (s == SRC_TCP) { if (client && client.connected()) client.write((const uint8_t*)t.data(), t.size()); return; }
  if (s == SRC_BLE && bleConn && bleTx) {
    for (size_t i = 0; i < t.size(); i += 20) {
      size_t n = t.size() - i < 20 ? t.size() - i : 20;
      bleTx->setValue((uint8_t*)t.data() + i, n);
      bleTx->notify();
      delay(4);
    }
  }
}

class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { bleConn = true; }
  void onDisconnect(BLEServer* s) override { bleConn = false; s->startAdvertising(); }
};
class RxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    auto v = c->getValue();
    for (size_t i = 0; i < v.length(); i++) { char ch = v[i]; xQueueSend(bleQ, &ch, 0); }
  }
};

static void bleBegin() {
  bleQ = xQueueCreate(1024, 1);
  BLEDevice::init(BLE_NAME);
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService* svc = srv->createService(BLEUUID((uint16_t)0xFFF0));
  bleTx = svc->createCharacteristic(BLEUUID((uint16_t)0xFFF1), BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  bleTx->addDescriptor(new BLE2902());
  BLECharacteristic* rx = svc->createCharacteristic(BLEUUID((uint16_t)0xFFF2),
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLEUUID((uint16_t)0xFFF0));
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("[BLE] %s yayinda\n", BLE_NAME);
}

static void wifiBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
  WiFi.setSleep(false);
  server.begin();
  server.setNoDelay(true);
  Serial.printf("[WiFi] %s  %s:%u\n", AP_SSID, WiFi.softAPIP().toString().c_str(), TCP_PORT);
}

// Bir karakter geldi: satır tamamlanınca ELM'e ver
// ATMA başladıktan sonraki ilk 500 ms'de gelen karakterler yok sayılır
// (bazı BLE yığınları komutun arkasından fazladan bayt gönderebiliyor).
static uint32_t monStart = 0;
static unsigned monIgn = 0;
static char monIgnHex[40] = "";

static void feed(int s, char ch) {
  lastActivity = millis();
  if (elm.monitoring) {  // ATMA sırasında herhangi bir tuş durdurur
    if (s != cur) return;
    if (millis() - monStart < 500) {
      size_t n = strlen(monIgnHex);
      if (n + 4 < sizeof monIgnHex) snprintf(monIgnHex + n, sizeof monIgnHex - n, "%02X ", (uint8_t)ch);
      monIgn++;
      return;
    }
    elm.stopMonitor();
    return;
  }
  if (ch == '\r' || ch == '\n') {
    if (ch == '\n' && lineBuf[s].empty()) return;
    cur = s;
    std::string l = lineBuf[s];
    lineBuf[s].clear();
    elm.line(l);
    if (elm.monitoring) { monStart = millis(); monIgn = 0; monIgnHex[0] = 0; }
  } else if (lineBuf[s].size() < 8200) {
    lineBuf[s] += ch;
  }
}

static void pollInputs() {
  while (Serial.available()) feed(SRC_SERIAL, (char)Serial.read());

  if (server.hasClient()) {
    WiFiClient n = server.accept();
    if (client) client.stop();  // yeni bağlantı eskisinin yerini alır
    client = n;
    client.setNoDelay(true);
    lineBuf[SRC_TCP].clear();
    lastActivity = millis();
    Serial.println("[WiFi] istemci baglandi");
  }
  if (client) {
    while (client.available()) feed(SRC_TCP, (char)client.read());
  }

  char ch;
  while (bleQ && xQueueReceive(bleQ, &ch, 0) == pdTRUE) feed(SRC_BLE, ch);
}

// ---------------- Uyku ----------------
static Preferences prefs;
static bool sleepOn = true;
static uint32_t graceUntil = 0;

static bool anyClient() { return (client && client.connected()) || bleConn; }

static void goSleep() {
  Serial.println("[GUC] derin uyku (CAN hareketi ya da 60 sn ile uyanir)");
  Serial.flush();
  if (canOk) { twai_stop(); twai_driver_uninstall(); canOk = false; }
  WiFi.mode(WIFI_OFF);
  btStop();
  esp_sleep_enable_ext0_wakeup(PIN_CAN_RX, 0);  // CAN dominant (0) -> uyan
  esp_sleep_enable_timer_wakeup((uint64_t)TIMER_WAKE_S * 1000000ULL);
  esp_deep_sleep_start();
}

static void sleepService() {
  if (!sleepOn) return;
  uint32_t now = millis();
  if (anyClient()) return;
  if ((int32_t)(graceUntil - now) > 0) return;
  if (now - lastCanRx < IDLE_MS) return;
  if (now - lastActivity < IDLE_MS) return;
  goSleep();
}

// ---------------- Özel komutlar ----------------
static std::string extAt(const std::string& a) {
  if (a == "ZSLEEP0" || a == "ZSLEEP1") {
    sleepOn = a == "ZSLEEP1";
    prefs.putBool("sleep", sleepOn);
    return sleepOn ? "UYKU ACIK" : "UYKU KAPALI";
  }
  if (a == "ZINFO") {
    twai_status_info_t st = {};
    if (canOk) twai_get_status_info(&st);
    char b[300];
    snprintf(b, sizeof b, "ARNOR %s | CAN %s tx_err %lu rx_err %lu | son CAN %lus once | WiFi %s | BLE %s | uyku %s | ATMA yok sayilan %u: %s",
             FW_VERSION, canOk ? (st.state == TWAI_STATE_RUNNING ? "calisiyor" : "hata") : "yok",
             (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
             (unsigned long)((millis() - lastCanRx) / 1000),
             (client && client.connected()) ? "bagli" : "-", bleConn ? "bagli" : "-", sleepOn ? "acik" : "kapali", monIgn, monIgnHex);
    return b;
  }
  return "";
}

// ---------------- Kurulum / döngü ----------------
void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.printf("\n[Arnor] ESP32 OBD %s\n", FW_VERSION);

  prefs.begin("arnor", false);
  sleepOn = prefs.getBool("sleep", true);

  esp_sleep_wakeup_cause_t why = esp_sleep_get_wakeup_cause();
  uint32_t now = millis();
  if (why == ESP_SLEEP_WAKEUP_TIMER) graceUntil = now + TIMER_GRACE_MS;
  else if (why == ESP_SLEEP_WAKEUP_EXT0) graceUntil = now + IDLE_MS;
  else graceUntil = now + 5UL * 60UL * 1000UL;  // ilk açılış: 5 dk kurulum süresi
  // Zamanlayıcı uyanışında sadece kısa bekleme geçerli olsun
  lastCanRx = why == ESP_SLEEP_WAKEUP_TIMER ? now - IDLE_MS : now;
  lastActivity = lastCanRx;

  elm.out = [](const std::string& s) { writeTo(cur, s); };
  elm.extAt = extAt;

  canBegin();
  wifiBegin();
  bleBegin();
  Serial.println("[Arnor] hazir. Seri: ATI, 0100, ATZINFO");
}

void loop() {
  canService();
  pollInputs();

  if (elm.monitoring) {  // ATMA: hattaki her şeyi yazdır
    CanFrame f;
    for (int i = 0; i < 20 && elm.monitoring; i++) {
      if (!can.recv(f, i == 0 ? 5 : 0)) break;
      elm.monitorFrame(f);
    }
  } else {
    // Dinlenmeyen frame'leri boşalt (kuyruk dolmasın), CAN hareketini işaretle
    CanFrame f;
    while (can.recv(f, 0)) {}
    delay(1);
  }

  sleepService();
}
