#include <Arduino.h>
#include <sys/time.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "esp_sleep.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"

// ================= KONFIGURASI PIN & PARAMETER =================
#define DOOR_PIN              GPIO_NUM_4   // RTC_GPIO4 pada ESP32-S3 (aman, non-strapping)
#define BLE_BTN_PIN           GPIO_NUM_0   // Tombol BOOT bawaan ESP32-S3 (RTC_GPIO0, aktif LOW)
#define STATUS_PIN            GPIO_NUM_5   // Opsional: hubungkan ke LED/probe saat uji, matikan saat ukur arus

// MC-38 NC + Pull-up 1M: pintu tutup = LOW (0), pintu buka = HIGH (1)
#define DOOR_OPEN_LEVEL       1
#define DOOR_CLOSED_LEVEL     0

#define DEBOUNCE_US           50000ULL                 // 50 ms light-sleep debounce
#define PERIODIC_SAVE_US      (3600ULL * 1000000ULL)   // Simpan berkala ke NVS tiap 1 jam (ubah ke 30ULL*1e6 saat tes cepat)
#define SAVE_EVERY_N          5                        // Atau langsung simpan tiap 5 kejadian

// ================= KONFIGURASI BLE ON-DEMAND (KEUWLSOFT) =================
#define BLE_DEVICE_NAME        "DoorNode-S3"
#define BLE_SESSION_TIMEOUT_MS 60000UL               // Durasi maksimal mode BLE on-demand (60 detik)
#define BLE_UPDATE_INTERVAL_MS 2000UL                  // Interval pembaruan dashboard ke HP (2 detik agar hemat baterai)
#define BLE_DISCONNECT_GRACE_MS 3000UL                 // Waktu tunggu setelah HP putus sebelum tidur lagi
#define BLE_KNOCK_COUNT        3                       // Pola buka-tutup cepat 3x untuk memanggil BLE tanpa tombol BOOT
#define BLE_KNOCK_WINDOW_MS    6000LL                  // Jendela waktu pola ketukan pintu (6 detik)

// HM-10 BLE UART Service UUIDs (FFE0 / FFE1) yang didukung aplikasi Bluetooth Electronics (Keuwlsoft)
#define BLE_SERVICE_UUID       "0000FFE0-0000-1000-8000-00805F9B34FB"
#define BLE_CHAR_UUID          "0000FFE1-0000-1000-8000-00805F9B34FB"

// Mode debug & pengukuran:
// 0 = Operasi normal (hemat daya maksimal)
// 1 = Mode ukur arus steady-state (Active 10s -> Light-Sleep 10s -> Deep-Sleep 10s)
#define TEST_CURRENT_MODE     1
// 1 = Aktifkan output HIGH di STATUS_PIN selama fase Active (untuk LED / Logic Analyzer)
// 0 = Matikan saat pengukuran arus sebenarnya!
#define ENABLE_STATUS_PIN     1

// ================= VARIABEL RTC (BERTAHAN SAAT DEEP-SLEEP) =================
RTC_DATA_ATTR uint32_t doorCount        = 0;
RTC_DATA_ATTR uint32_t lastSavedCount   = 0;
RTC_DATA_ATTR uint32_t bootCount        = 0;
RTC_DATA_ATTR uint64_t totalActiveUs    = 0;
RTC_DATA_ATTR uint64_t totalLightUs     = 0;
RTC_DATA_ATTR uint32_t bleSyncCount     = 0;
RTC_DATA_ATTR uint8_t  rapidTapCount      = 0;
RTC_DATA_ATTR int64_t  rapidWindowStartMs = 0;

Preferences prefs;

// ================= STATE BLE ON-DEMAND =================
static BLECharacteristic* pTxChar = nullptr;
static volatile bool bleClientConnected = false;
static volatile bool bleWasConnected    = false;
static volatile bool bleCmdReset        = false;
static volatile bool bleCmdSave         = false;
static volatile bool bleCmdSleep        = false;
static volatile uint32_t bleDisconnectAtMs = 0;

class DoorBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    (void)pServer;
    bleClientConnected = true;
    bleWasConnected = true;
  }

  void onDisconnect(BLEServer* pServer) override {
    bleClientConnected = false;
    bleDisconnectAtMs = millis();
    pServer->getAdvertising()->start();
  }
};

class DoorBleRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    String rx = pCharacteristic->getValue();
    rx.trim();
    rx.toUpperCase();
    if (rx == "R" || rx == "RESET" || rx == "0") {
      bleCmdReset = true;
    } else if (rx == "W" || rx == "SAVE") {
      bleCmdSave = true;
    } else if (rx == "S" || rx == "SLEEP") {
      bleCmdSleep = true;
    }
  }
};

// ================= FUNGSI BANTU =================
int64_t getRtcTimeMs() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return ((int64_t)tv.tv_sec * 1000LL) + ((int64_t)tv.tv_usec / 1000LL);
}

static inline void setStatusPin(bool on) {
#if ENABLE_STATUS_PIN
  digitalWrite(STATUS_PIN, on ? HIGH : LOW);
#else
  (void)on;
#endif
}

void saveToNVS(const char* reason) {
  if (doorCount == lastSavedCount) {
    Serial.printf("[NVS] Skip (%s): data sudah sinkron (%lu)\n",
                  reason, (unsigned long)doorCount);
    return;
  }
  prefs.begin("door_node", false);
  prefs.putUInt("count", doorCount);
  prefs.end();
  lastSavedCount = doorCount;
  Serial.printf("[NVS] Tersimpan (%s) -> total = %lu\n",
                reason, (unsigned long)doorCount);
}

void loadFromNVS() {
  prefs.begin("door_node", true);
  doorCount = prefs.getUInt("count", 0);
  prefs.end();
  lastSavedCount = doorCount;
}

void resetNVS() {
  prefs.begin("door_node", false);
  prefs.clear();
  prefs.end();
  doorCount = 0;
  lastSavedCount = 0;
  totalActiveUs = 0;
  totalLightUs = 0;
  rapidTapCount = 0;
  rapidWindowStartMs = 0;
  Serial.println("[NVS] Semua data berhasil di-reset ke 0.");
}

// Light-sleep berbasis timer (untuk debounce)
void lightSleepTimer(uint64_t durationUs) {
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_timer_wakeup(durationUs);

  setStatusPin(false);
  Serial.flush();
  int64_t t0 = esp_timer_get_time();
  esp_light_sleep_start();
  int64_t dt = esp_timer_get_time() - t0;
  setStatusPin(true);

  totalLightUs += (uint64_t)dt;
}

// Light-sleep menunggu pintu tertutup kembali
void waitDoorClosedLightSleep() {
  if (digitalRead(DOOR_PIN) == DOOR_CLOSED_LEVEL) return;

  Serial.println("[LIGHT-SLEEP] Menunggu pintu tertutup (GPIO 4 -> LOW)...");
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  gpio_wakeup_enable(DOOR_PIN,
                     DOOR_CLOSED_LEVEL == 0 ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
  esp_sleep_enable_gpio_wakeup();

  setStatusPin(false);
  Serial.flush();
  int64_t t0 = esp_timer_get_time();
  esp_light_sleep_start();
  int64_t dt = esp_timer_get_time() - t0;
  setStatusPin(true);

  gpio_wakeup_disable(DOOR_PIN);
  totalLightUs += (uint64_t)dt;

  Serial.printf("[WAKE-LIGHT] Pintu tertutup setelah %.2f ms -> debounce 50 ms...\n",
                dt / 1000.0);

  // Debounce singkat setelah pintu tertutup agar tidak memicu false trigger
  lightSleepTimer(DEBOUNCE_US);
}

void printCsvSummary(const char* eventName, uint64_t thisActiveUs) {
  // Format CSV mudah disalin ke Excel / Google Sheets
  Serial.printf("CSV,%lu,%s,%lu,%lu,%.2f,%.2f\n",
                (unsigned long)bootCount,
                eventName,
                (unsigned long)doorCount,
                (unsigned long)lastSavedCount,
                thisActiveUs / 1000.0,
                totalLightUs / 1000.0);
}

void enterDeepSleep(int64_t wakeStartUs, const char* eventName) {
  // Pastikan pintu sudah tertutup sebelum arming EXT0
  waitDoorClosedLightSleep();

  uint64_t activeThisCycleUs = (uint64_t)(esp_timer_get_time() - wakeStartUs);
  // Kurangi waktu light-sleep dalam siklus ini hanya sebagai estimasi kasar jika ingin dipisah
  totalActiveUs += activeThisCycleUs;

  printCsvSummary(eventName, activeThisCycleUs);
  Serial.println("[DEEP-SLEEP] Masuk deep-sleep (EXT1 GPIO4=pintu, EXT0 GPIO0=tombol BOOT BLE, timer simpan)...\n");
  Serial.flush();

  setStatusPin(false);

  // Matikan pull-up/pull-down internal RTC agar DOOR_PIN hanya memakai 1 MOhm eksternal (hemat arus!)
  rtc_gpio_init(DOOR_PIN);
  rtc_gpio_set_direction(DOOR_PIN, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pullup_en(DOOR_PIN);
  rtc_gpio_pulldown_dis(DOOR_PIN);

  // Tombol BOOT (GPIO 0) aktif LOW -> aktifkan internal pull-up RTC
  rtc_gpio_init(BLE_BTN_PIN);
  rtc_gpio_set_direction(BLE_BTN_PIN, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pullup_en(BLE_BTN_PIN);
  rtc_gpio_pulldown_dis(BLE_BTN_PIN);

  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_ext0_wakeup(BLE_BTN_PIN, 0);  // Tombol BOOT ditekan (LOW) -> mode BLE on-demand
  esp_sleep_enable_ext1_wakeup(1ULL << DOOR_PIN,
                               DOOR_OPEN_LEVEL == 1 ? ESP_EXT1_WAKEUP_ANY_HIGH : ESP_EXT1_WAKEUP_ANY_LOW);
  esp_sleep_enable_timer_wakeup(PERIODIC_SAVE_US);

  esp_deep_sleep_start();
}

// ================= BLE ON-DEMAND (BLUETOOTH ELECTRONICS KEUWLSOFT) =================
void bleSendRaw(const String& msg) {
  if (!bleClientConnected || pTxChar == nullptr) return;
  const size_t maxChunk = 20; // Aman untuk default BLE MTU 23 byte
  size_t len = msg.length();
  for (size_t offset = 0; offset < len; offset += maxChunk) {
    if (!bleClientConnected) break;
    String chunk = msg.substring(offset, min(offset + maxChunk, len));
    pTxChar->setValue((uint8_t*)chunk.c_str(), chunk.length());
    pTxChar->notify();
    delay(35); // Beri jeda pemulihan tegangan baterai antar paket TX
  }
}

void bleSendKeuwlsoftDashboard(uint32_t remainingSec) {
  if (!bleClientConnected) return;

  bool isOpen = (digitalRead(DOOR_PIN) == DOOR_OPEN_LEVEL);
  const char* statusStr = isOpen ? "Terbuka" : "Tertutup";
  float totalLightSec = totalLightUs / 1000000.0f;

  // Format Keuwlsoft: *<ReceiveChar><Konten>*
  bleSendRaw("*TTotal Pintu Dibuka: " + String(doorCount) + "x*");
  bleSendRaw("*SStatus Pintu: " + String(statusStr) + "*");
  bleSendRaw(isOpen ? "*LR255G0B0*" : "*LR0G255B0*");
  bleSendRaw("*N" + String(lastSavedCount) + "*");
  bleSendRaw("*B" + String(bootCount) + "*");
  bleSendRaw("*DDurasi Light-Sleep: " + String(totalLightSec, 1) + "s*");
  bleSendRaw("*MSisa waktu Mode BLE: " + String(remainingSec) + "s*");

  String logLine = "*C[BLE] Count=" + String(doorCount) +
                   " | Pintu=" + String(statusStr) +
                   " | Sync#" + String(bleSyncCount) + "\n*";
  bleSendRaw(logLine);
}

void runBleOnDemandSession() {
  bleSyncCount++;
  bleClientConnected = false;
  bleWasConnected = false;
  bleCmdReset = false;
  bleCmdSave = false;
  bleCmdSleep = false;
  bleDisconnectAtMs = 0;

  Serial.printf("\n[BLE] Mode On-Demand aktif (%lu s). Hubungkan via Bluetooth Electronics -> '%s'\n",
                BLE_SESSION_TIMEOUT_MS / 1000UL, BLE_DEVICE_NAME);

  // Tunggu tombol BOOT dilepas (maks 2 detik) agar tidak terjadi bounce
  uint32_t btnWaitStart = millis();
  while (digitalRead(BLE_BTN_PIN) == LOW && (millis() - btnWaitStart < 2000)) {
    delay(10);
  }
  delay(50);

  BLEDevice::init(BLE_DEVICE_NAME);
  // Turunkan daya pancar BLE (-3 dBm) agar puncak arus di baterai AA lebih stabil
  BLEDevice::setPower(ESP_PWR_LVL_N3, ESP_BLE_PWR_TYPE_DEFAULT);
  BLEDevice::setPower(ESP_PWR_LVL_N3, ESP_BLE_PWR_TYPE_ADV);
  BLEDevice::setPower(ESP_PWR_LVL_N3, ESP_BLE_PWR_TYPE_SCAN);

  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new DoorBleServerCallbacks());

  BLEService* pService = pServer->createService(BLE_SERVICE_UUID);
  pTxChar = pService->createCharacteristic(
      BLE_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ |
      BLECharacteristic::PROPERTY_WRITE |
      BLECharacteristic::PROPERTY_WRITE_NR |
      BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());
  pTxChar->setCallbacks(new DoorBleRxCallbacks());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  uint32_t sessionStartMs = millis();
  uint32_t lastPushMs = 0;
  bool lastClientState = false;
  int lastDoorState = digitalRead(DOOR_PIN);

  while ((millis() - sessionStartMs) < BLE_SESSION_TIMEOUT_MS) {
    uint32_t now = millis();
    uint32_t remainingSec = (BLE_SESSION_TIMEOUT_MS - (now - sessionStartMs) + 999UL) / 1000UL;
    bool needPush = false;

    // Deteksi koneksi baru dari HP
    if (bleClientConnected && !lastClientState) {
      Serial.println("[BLE] HP terhubung! Mengirim data dashboard...");
      delay(500); // Beri waktu Android menyelesaikan GATT discovery & mengaktifkan CCCD notify FFE1
      needPush = true;
    }
    lastClientState = bleClientConnected;

    // Pantau buka-tutup pintu secara live selama sesi BLE (dengan debounce 50 ms)
    int currentDoorState = digitalRead(DOOR_PIN);
    if (currentDoorState != lastDoorState) {
      delay(50);
      currentDoorState = digitalRead(DOOR_PIN);
      if (currentDoorState != lastDoorState) {
        lastDoorState = currentDoorState;
        if (currentDoorState == DOOR_OPEN_LEVEL) {
          doorCount++;
          Serial.printf("[BLE-LIVE] Pintu DIBUKA! Hitungan = %lu\n", (unsigned long)doorCount);
          if ((doorCount - lastSavedCount) >= SAVE_EVERY_N) {
            saveToNVS("tiap 5 kejadian");
          }
        } else {
          Serial.println("[BLE-LIVE] Pintu TERTUTUP.");
        }
        needPush = true;
      }
    }

    // Proses perintah dari aplikasi Bluetooth Electronics
    if (bleCmdReset) {
      bleCmdReset = false;
      Serial.println("[BLE] Perintah RESET diterima dari HP!");
      resetNVS();
      bleSendRaw("*C[BLE] Memory & Counter di-reset ke 0!\n*");
      needPush = true;
    }
    if (bleCmdSave) {
      bleCmdSave = false;
      saveToNVS("perintah BLE");
      bleSendRaw("*C[BLE] Disimpan ke NVS!\n*");
      needPush = true;
    }
    if (bleCmdSleep) {
      bleCmdSleep = false;
      Serial.println("[BLE] Perintah tidur diterima dari HP.");
      bleSendRaw("*SStatus Pintu: Deep-Sleep*");
      bleSendRaw("*C[BLE] Masuk deep-sleep...\n*");
      delay(100);
      break;
    }

    // Kirim pembaruan dashboard segera saat berubah atau tiap 1 detik
    if (bleClientConnected && (needPush || (now - lastPushMs) >= BLE_UPDATE_INTERVAL_MS)) {
      bleSendKeuwlsoftDashboard(remainingSec);
      lastPushMs = millis();
    }

    // Jika HP memutus koneksi setelah sempat terhubung, tunggu sebentar lalu keluar hemat baterai
    if (bleWasConnected && !bleClientConnected && (now - bleDisconnectAtMs) >= BLE_DISCONNECT_GRACE_MS) {
      Serial.println("[BLE] Koneksi HP terputus. Mengakhiri sesi BLE...");
      break;
    }

    delay(25);
  }

  // Simpan perubahan terakhir ke NVS sebelum mematikan radio BLE
  if (doorCount != lastSavedCount) {
    saveToNVS("akhir sesi BLE");
  }

  BLEDevice::getAdvertising()->stop();
  BLEDevice::deinit(true);
  pTxChar = nullptr;
  Serial.println("[BLE] Radio BLE dimatikan total.");
}

// ================= MODE KHUSUS PENGUKURAN ARUS MULTIMETER =================
#if TEST_CURRENT_MODE
void runCurrentMeasurementMode() {
  Serial.println("\n=== MODE PENGUKURAN ARUS TIAP FASE (10 DETIK PER FASE) ===");

  // FASE 1: ACTIVE (10 detik)
  Serial.println("[FASE 1] ACTIVE (10 detik) -> catat arus I_active di multimeter...");
  Serial.flush();
  setStatusPin(true);
  uint32_t tStart = millis();
  volatile uint32_t dummy = 0;
  while (millis() - tStart < 10000) {
    dummy += analogRead(1); // Beban CPU wajar saat aktif
    delay(1);
  }
  setStatusPin(false);

  // FASE 2: LIGHT-SLEEP (10 detik)
  Serial.println("[FASE 2] LIGHT-SLEEP (10 detik) -> catat arus I_light di multimeter...");
  Serial.flush();
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_timer_wakeup(10ULL * 1000000ULL);
  esp_light_sleep_start();

  // FASE 3: DEEP-SLEEP (10 detik)
  Serial.println("[FASE 3] DEEP-SLEEP (10 detik) -> catat arus I_deep di multimeter...");
  Serial.flush();
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_timer_wakeup(10ULL * 1000000ULL);
  esp_deep_sleep_start();
}
#endif

// ================= SETUP =================
void setup() {
  int64_t wakeStartUs = esp_timer_get_time();

  // Turunkan clock CPU ke 80 MHz (clock minimum yang mendukung BLE) untuk menekan puncak arus baterai
  setCpuFrequencyMhz(80);
  Serial.begin(115200);
  // Jika pakai port Native USB-CDC (bukan UART), aktifkan baris delay di bawah saat debugging:
  // delay(1500);
  delay(20);

#if ENABLE_STATUS_PIN
  pinMode(STATUS_PIN, OUTPUT);
  setStatusPin(true);
#endif

#if TEST_CURRENT_MODE
  runCurrentMeasurementMode();
  return;
#endif

  // Kembalikan GPIO 4 dan GPIO 0 dari mode RTC ke mode Digital GPIO biasa
  rtc_gpio_deinit(DOOR_PIN);
  pinMode(DOOR_PIN, INPUT_PULLUP);         // Pull-up memakai resistor eksternal 1 MOhm
  rtc_gpio_deinit(BLE_BTN_PIN);
  pinMode(BLE_BTN_PIN, INPUT_PULLUP);

  bootCount++;
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  const char* eventName = "UNKNOWN";

  if (cause == ESP_SLEEP_WAKEUP_UNDEFINED) {
    loadFromNVS();
    rapidTapCount = 0;
    rapidWindowStartMs = 0;
    eventName = "BOOT";
    Serial.println("\n=== NODE PENGHITUNG PINTU (ESP32-S3 + MC-38 + BLE ON-DEMAND) ===");
    Serial.println("CSV,bootCount,event,doorCount,savedNVS,cycleMs,totalLightMs");
    Serial.printf("[BOOT] Power-on / Reset. Total NVS = %lu | Buka-tutup pintu 3x cepat (<6 dtk) atau tekan tombol BOOT saat sleep untuk BLE, atau kirim 'R' dalam 2 detik untuk reset.\n",
                  (unsigned long)doorCount);

    // Kesempatan 2 detik saat boot awal untuk reset counter via Serial Monitor
    uint32_t t0 = millis();
    while (millis() - t0 < 2000) {
      if (Serial.available()) {
        char c = Serial.read();
        if (c == 'R' || c == 'r') resetNVS();
      }
      delay(10);
    }
  }
  else if (cause == ESP_SLEEP_WAKEUP_EXT1) {
    Serial.println("[WAKEUP] EXT1 terpicu (pintu dibuka) -> light-sleep debounce 50 ms...");
    lightSleepTimer(DEBOUNCE_US);

    if (digitalRead(DOOR_PIN) == DOOR_OPEN_LEVEL) {
      int64_t nowRtcMs = getRtcTimeMs();
      if (rapidTapCount == 0 || nowRtcMs < rapidWindowStartMs || (nowRtcMs - rapidWindowStartMs) > BLE_KNOCK_WINDOW_MS) {
        rapidTapCount = 1;
        rapidWindowStartMs = nowRtcMs;
      } else {
        rapidTapCount++;
      }

      if (rapidTapCount >= BLE_KNOCK_COUNT) {
        // Batalkan 2 hitungan sebelumnya dari pola ketukan agar tidak ikut terhitung sebagai orang masuk
        uint32_t rollback = BLE_KNOCK_COUNT - 1;
        doorCount = (doorCount >= rollback) ? (doorCount - rollback) : 0;
        rapidTapCount = 0;
        rapidWindowStartMs = 0;
        eventName = "BLE_GESTURE";

        Serial.printf("[BLE-GESTURE] Pola %dx buka-tutup cepat terdeteksi! Counter dikembalikan -> %lu, masuk Mode BLE On-Demand...\n",
                      BLE_KNOCK_COUNT, (unsigned long)doorCount);
        runBleOnDemandSession();
      } else {
        doorCount++;
        eventName = "DOOR_OPEN";
        Serial.printf("[EVENT] Pintu DIBUKA! Hitungan = %lu (terakhir simpan NVS = %lu) [ketukan %u/%d]\n",
                      (unsigned long)doorCount, (unsigned long)lastSavedCount, rapidTapCount, BLE_KNOCK_COUNT);

        if ((doorCount - lastSavedCount) >= SAVE_EVERY_N) {
          saveToNVS("tiap 5 kejadian");
        }
      }
    } else {
      eventName = "GLITCH_IGNORED";
      Serial.println("[DEBOUNCE] Sinyal singkat/pantulan diabaikan.");
    }
  }
  else if (cause == ESP_SLEEP_WAKEUP_EXT0) {
    eventName = "BLE_SYNC";
    Serial.println("[WAKEUP] EXT0 terpicu (tombol BOOT) -> masuk Mode BLE On-Demand...");
    runBleOnDemandSession();
  }
  else if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    eventName = "TIMER_SAVE";
    Serial.println("[WAKEUP] Timer berkala -> sinkronisasi ke NVS...");
    saveToNVS("timer berkala");
  }

  enterDeepSleep(wakeStartUs, eventName);
}

void loop() {
  // Tidak pernah dijalankan karena selalu kembali ke deep-sleep di akhir setup()
}