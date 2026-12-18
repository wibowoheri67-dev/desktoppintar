/*
 * =========================================================================
 * Desktop Pintar ESP32 — Pengontrol 5 Mode (Multi-Sesi Flip-Flop & Menu Android)
 * =========================================================================
 * Mode 1: Timer Utama (Multi-sesi flip-flop DH48S-S) -> SSR 1 (Q0)
 * Mode 2: Suhu & Kelembaban (DHT11)                 -> SSR 2 (Q1) & SSR 3 (Q2)
 * Mode 3: Timer Lampu (Multi-sesi flip-flop)         -> SSR 4 (Q3)
 * Mode 4: Sensor Dingin (DS18B20 Probe)              -> SSR 5 (Q4)
 * Mode 5: Timer Air / Pompa (Multi-sesi flip-flop)   -> SSR 6 (Q5)
 *
 * Fitur LCD 1,8" ST7735 (160x128 Mode Tidur):
 * - Bilah atas: Jam (HH:MM:SS) & Tanggal (DD/MM/YY) selalu tampil
 * - Beranda gaya Android 3x2 (TIMER, SUHU, LAMPU, DINGIN, AIR, JAM)
 * - Atur jam & tanggal (plus sakelar AUTO JAM HP agar sinkron otomatis dari HP)
 * - Hingga 6 sesi jadwal per mode timer; tiap sesi punya 2 opsi simpel (ON & OFF)
 *   dengan pilihan satuan bebas: JAM, MNT, DTK, atau MS (presisi tick 10ms)
 * - Sakelar ON/OFF di tiap pengaturan: AKTIF, PAKAI JAM (OFF = 24 jam),
 *   JEDA MATI (OFF = nyala terus), serta SUHU/LEMBAB/DINGIN (opsi otomatis sembunyi)
 * - Simpan otomatis ke memori NVS ESP32 ("desktoppintar5") + RTC DS3231 (dengan
 *   cadangan waktu di NVS) agar pengaturan tidak hilang saat mati lampu.
 *
 * Kontrol Rotary Encoder KY-040 (Putar geser, klik masuk/keluar, tanpa tahan):
 * - Di Beranda: putar geser pilih ikon, klik masuk
 * - Di Mode: putar pilih < BALIK atau ATUR >, klik masuk/keluar
 * - Di Menu & Sesi: putar geser, klik ON/OFF atau ubah nilai (otomatis tersimpan)
 * - Di Editor Jam: putar pilih kotak, klik ubah, klik lagi kunci, lalu SIMPAN/BATAL
 * =========================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Wire.h>
#include <SPI.h>
#include <RTClib.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ArduinoJson.h>
#include <WiFiClient.h>
#include <HTTPClient.h>
#define USE_MQTT 1
#include <WiFiClientSecure.h>
#include <PubSubClient.h> // Instal: "PubSubClient" oleh Nick O'Leary

// -------------------- Konfigurasi Wi-Fi & Setup Hotspot --------------------
// Saat pertama kali menyala (atau gagal konek Wi-Fi), ESP32 memancarkan hotspot ini.
// Sambungkan HP -> buka http://192.168.4.1 -> klik "Cari Wi-Fi" -> pilih Wi-Fi rumah.
// Tahan tombol rotary encoder (SW) saat menyalakan ESP32 untuk paksa masuk mode setup.
const char* AP_SSID           = "DesktopPintar-Setup";
const char* AP_PASS           = "12345678";
const char* DEFAULT_WIFI_SSID = ""; // Opsional
const char* DEFAULT_WIFI_PASS = "";
const char* DEVICE_TOKEN      = ""; // Kosongkan jika tanpa token

// -------------------- Konfigurasi MQTT (Akses Luar Rumah) ------------------
// Ganti dengan broker privat Anda (mis. HiveMQ Cloud / EMQX Cloud / Mosquitto).
// Bisa juga diubah langsung dari HP lewat halaman http://desktoppintar.local/wifi
const char* DEFAULT_MQTT_HOST  = ""; // Kosongkan untuk menonaktifkan MQTT
const uint16_t DEFAULT_MQTT_PORT = 8883;
const bool DEFAULT_MQTT_TLS    = true; // true=8883 (TLS), false=1883 (TCP)
const char* DEFAULT_MQTT_USER  = "";
const char* DEFAULT_MQTT_PASS  = "";
const char* DEFAULT_MQTT_TOPIC = "desktoppintar/alat1";

// -------------------- Pinout ESP32 --------------------
#define TFT_CS   5
#define TFT_RST  4
#define TFT_DC   16
#define TFT_BL   17
#define TFT_ROTATION 1 // 1 = Mode Tidur (160x128), 0 = Berdiri (128x160)

#define ENC_CLK  32
#define ENC_DT   33
#define ENC_SW   19

#define DHT_PIN  13
#define DHT_TYPE DHT11
#define ONE_WIRE_BUS 14

#define USE_74HC595 0
const uint8_t SSR_PINS[6] = { 25, 26, 27, 15, 2, 12 };
#define RELAY_ACTIVE_LOW 0

#define USE_MUX4067 0

// -------------------- Konstanta & Struktur Data --------------------
#define MAX_SLOTS 6
// Jika 1 klik rotary butuh 2 putaran atau loncat 2, ubah 4 menjadi 2.
#define ENC_STEPS_PER_CLICK 4

struct FlipFlopSlot {
  bool enabled;
  bool useSchedule;  // false = aktif 24 jam (jam mulai/akhir tetap tersimpan)
  bool useFlipFlop;  // false = nyala terus (durasi mati tetap tersimpan)
  uint16_t startMin; // 0..1439
  uint16_t endMin;
  uint32_t onMs;     // Minimal 100 ms (0,1 detik)
  uint32_t offMs;    // 0 = nyala terus dalam sesi
  uint8_t onUnit;    // 0=JAM, 1=MNT, 2=DTK, 3=MS
  uint8_t offUnit;   // 0=JAM, 1=MNT, 2=DTK, 3=MS
};

struct Dh48Timer {
  bool enabled;
  uint8_t overrideMode; // 0=auto, 1=force ON, 2=force OFF
  uint8_t slotCount;
  FlipFlopSlot slots[MAX_SLOTS];
  // Runtime (tidak disimpan permanen)
  int8_t activeSlotIdx;
  bool phaseOn;
  uint32_t remainingMs;
  uint32_t cycles;
};

struct ClimateChannel {
  bool enabled;
  float onThreshold;
  float offThreshold;
  uint8_t overrideMode; // 0=auto, 1=force ON, 2=force OFF
  bool state;
};

// -------------------- Objek Global --------------------
Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
RTC_DS3231 rtc;
DHT dht(DHT_PIN, DHT_TYPE);
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature coldSensor(&oneWire);
WebServer server(80);
DNSServer dnsServer;
Preferences prefs;

bool apMode = false;
unsigned long pendingRestartMs = 0;
String savedSsid = "";
String savedPass = "";

#if USE_MQTT
WiFiClient mqttPlainClient;
WiFiClientSecure mqttTlsClient;
PubSubClient mqttClient;
String mqttHost = "";
uint16_t mqttPort = 8883;
bool mqttUseTls = true;
String mqttUser = "";
String mqttPass = "";
String mqttTopic = "desktoppintar/alat1";
unsigned long lastMqttAttemptMs = 0;
unsigned long lastMqttPubMs = 0;
bool lastPubRelays[6] = { false, false, false, false, false, false };
uint32_t lastPubCfgRev = 0xFFFFFFFFUL;
#endif

Dh48Timer mainTimer;
Dh48Timer lampTimer;
Dh48Timer waterTimer;

ClimateChannel tempCh = { true, 30.0f, 27.0f, 0, false };
ClimateChannel humCh  = { true, 55.0f, 75.0f, 0, false };
ClimateChannel coldCh = { true, 16.0f, 12.0f, 0, false };

bool relays[6] = { false, false, false, false, false, false };
float curTemp = 28.0f, curHum = 65.0f, curCold = 14.0f;
bool rtcOk = false;

// Navigasi UI Android di LCD (klik masuk, klik keluar, tanpa tekan lama)
// uiScreen: 0=Menu (3x2 + < BERANDA), 1=Mode (1..5), 2=Editor Jam & Tgl, 3=Layar Utama (Jam + Cuaca + Status Rainbow)
uint8_t uiScreen = 3;
uint8_t activeMode = 1; // 1..5
// uiLevel (saat uiScreen==1):
//   0=View (< BALIK / ATUR >), 1=Menu List, 2=Ubah Nilai Iklim,
//   3=Daftar Pengaturan Sesi (gulir Android: ON/OFF, jam, mnt/dtk/ms, hapus, kembali)
uint8_t uiLevel = 0;
int8_t uiCursor = 0;
uint8_t viewAction = 1; // 0=< BALIK, 1=ATUR >
bool uiEditing = false;
bool confirmDelete = false;
bool confirmApReset = false;
bool forceMqttReconnect = false;
String prevNetSig = "";
uint8_t editSlotIdx = 0;

// Draft editor jam & tanggal
uint16_t clkYear = 2026;
uint8_t clkMonth = 1, clkDay = 1, clkHour = 7, clkMin = 0, clkSec = 0;
uint32_t clkBackupEpoch = 0;
bool clkTouched = false;

// Simpan otomatis NVS & cadangan jam RTC
bool autoRtcSync = true;
bool cfgDirty = false;
unsigned long cfgDirtyAt = 0;
uint32_t cfgRev = 0;
uint32_t rtcFallbackEpoch = 0;
unsigned long rtcFallbackBaseMs = 0;
unsigned long lastRtcBackupMs = 0;

// Encoder kuadratur berbasis interupsi (anti-getar & tidak pernah lewat langkah)
DRAM_ATTR static const int8_t ENC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int16_t encAccum = 0;
volatile uint8_t encPrevAB = 3;
bool btnLatched = false;
unsigned long btnLastChangeMs = 0;
unsigned long lastStepMs = 0;
unsigned long lastUiInputMs = 0;
volatile bool btnPendingPress = false;
volatile uint32_t btnIsrLastUs = 0;

void IRAM_ATTR isrEncoder() {
  uint8_t a = (uint8_t)digitalRead(ENC_CLK);
  uint8_t b = (uint8_t)digitalRead(ENC_DT);
  uint8_t ab = (a << 1) | b;
  uint8_t idx = ((encPrevAB & 0x03) << 2) | ab;
  encPrevAB = ab;
  int8_t d = ENC_TABLE[idx];
  if (d != 0) {
    portENTER_CRITICAL_ISR(&encMux);
    encAccum += d;
    portEXIT_CRITICAL_ISR(&encMux);
  }
}

void IRAM_ATTR isrButton() {
  uint32_t nowUs = (uint32_t)micros();
  if ((uint32_t)(nowUs - btnIsrLastUs) >= 35000UL) {
    btnIsrLastUs = nowUs;
    btnPendingPress = true;
  }
}

unsigned long lastTickMs = 0;
unsigned long lastSensorMs = 0;
unsigned long lastColdReqMs = 0;
bool coldReqPending = false;
bool needRedraw = true;
bool forceMenuRows = false;
float coldHist[36];
uint8_t coldHistCount = 0;
uint32_t coldHistVer = 0;
uint8_t prevLoopRelayMask = 0xFF;

// Pelacak gambar ulang sebagian (anti-kedip / anti-fliker penuh di ST7735)
int8_t prevScreen = -1, prevMode = -1, prevLevel = -1;
int8_t prevCursor = -1, prevListStart = -1, prevViewAct = -1, prevMenuTotal = -1;
bool prevEditing = false, prevConfirmDel = false, prevApMode = false, prevAutoRtc = true;
bool prevHomeDots[6] = { false, false, false, false, false, false };
uint8_t prevSec = 255, prevDay = 255, prevMonth = 255;
uint16_t prevYear = 0;
uint8_t prevRelayMask = 0xFF;
String prevHint = "";
int8_t prevMSlotIdx = -2, prevMOvr = -1, prevMEn = -1, prevMBadge = -1, prevMBigKind = -1;
bool prevMSubSec = false;
uint32_t prevMRem = 0xFFFFFFFFUL, prevMCyc = 0xFFFFFFFFUL;
int16_t prevMBarPx = -1;
uint16_t prevMBarCol = 0;
uint8_t prevMSlotCnt = 255, prevMEnCnt = 255;
int16_t prevTemp10 = -9999, prevHumI = -9999, prevCold10 = -9999;
bool prevR1 = false, prevR2 = false, prevR4 = false;
uint32_t prevColdHistVer = 0xFFFFFFFFUL;

// Cuaca lokasi (Open-Meteo, tanpa API key, disimpan terpisah di NVS "ks_wx")
String wxCity = "";
float wxLat = 0.0f;
float wxLon = 0.0f;
bool wxHasLoc = false;
bool wxAuto = true;
bool wxValid = false;
bool wxLastOk = false;
bool wxFetchedOnce = false;
float wxTemp = 0.0f;
uint8_t wxHum = 0;
uint8_t wxCode = 0;
bool wxIsDay = true;
unsigned long lastWxMs = 0;

// Layar utama (dashboard) bergantian + garis rainbow halus
uint8_t dashIdx = 0;
unsigned long lastDashSwapMs = 0;
unsigned long lastRainbowMs = 0;
uint8_t rainbowPhase = 0;
String prevDashClock = "";
String prevDashDate = "";
String prevDashCity = "";
String prevDashWx = "";
String prevDashVal = "";
String prevDashBadge = "";
int8_t prevDashIdx = -1;
bool prevDashOn = false;

// Warna RGB565 (sesuai pratinjau konsol web)
const uint16_t C_BG       = 0x0062; // #070C12
const uint16_t C_BAR      = 0x0884; // #0B1320
const uint16_t C_HDR      = 0x08C4; // #0F1A27
const uint16_t C_CARD     = 0x08A4; // #0E1722
const uint16_t C_TILE     = 0x10C4; // #101A26
const uint16_t C_CARD_HI  = 0x0948; // #0F2942
const uint16_t C_BORDER   = 0x1947; // #1E293B
const uint16_t C_CYAN     = 0x3DFF; // #38BDF8
const uint16_t C_SKY      = 0x7E9F; // #7DD3FC
const uint16_t C_BLUE     = 0x0354; // #0369A1
const uint16_t C_GREEN    = 0x1509; // #16A34A
const uint16_t C_SAVE_BG  = 0x02E8; // #065F46
const uint16_t C_EMERALD  = 0x15D0; // #10B981
const uint16_t C_MINT     = 0x3693; // #34D399
const uint16_t C_AMBER    = 0xFDE4; // #FBBF24
const uint16_t C_AMBER_DK = 0x9201; // #92400E
const uint16_t C_ADJ_BG   = 0x71A1; // #78350F
const uint16_t C_DEL_BG   = 0x78E3; // #7F1D1D
const uint16_t C_RED      = 0xFB8E; // #F87171
const uint16_t C_SUB      = 0x63B1; // #64748B
const uint16_t C_MUTED    = 0x9517; // #94A3B8
const uint16_t C_TEXT     = 0xCEBC; // #CBD5E1

// Warna badge gelap & ikon 6 menu Android (TIMER, SUHU, LAMPU, DINGIN, AIR, JAM)
const uint16_t TILE_TINT[6] = { 0x0267, 0x79A1, 0x71E2, 0x0A4D, 0x126C, 0x382C };
const uint16_t ICON_COL[6]  = { 0x3693, 0xFDE4, 0xFF08, 0x3DFF, 0x269D, 0xC5BF };

// Ikon bitmap 11x11 piksel (sama persis dengan pratinjau konsol web)
const uint16_t APP_ICONS[6][11] PROGMEM = {
  // 0: TIMER (stopwatch)
  { 0b00011111000, 0b00000100000, 0b00111111100, 0b01000000010, 0b10000100001,
    0b10000100001, 0b10000111101, 0b10000000001, 0b01000000010, 0b00111111100, 0b00000000000 },
  // 1: SUHU (termometer)
  { 0b00001110000, 0b00010001000, 0b00010101000, 0b00010101000, 0b00010101000,
    0b00100100100, 0b01011111010, 0b01011111010, 0b01001110010, 0b00100000100, 0b00011111000 },
  // 2: LAMPU (bohlam)
  { 0b00011111000, 0b00100000100, 0b01000000010, 0b01000100010, 0b01001110010,
    0b00100100100, 0b00010001000, 0b00011111000, 0b00011111000, 0b00001110000, 0b00000100000 },
  // 3: DINGIN (keping salju)
  { 0b00000100000, 0b00100100100, 0b00010101000, 0b01011111010, 0b00001110000,
    0b11111111111, 0b00001110000, 0b01011111010, 0b00010101000, 0b00100100100, 0b00000100000 },
  // 4: AIR (tetes air)
  { 0b00000100000, 0b00001110000, 0b00011111000, 0b00110111000, 0b01101111110,
    0b01011111110, 0b11011111111, 0b11111111111, 0b01111111110, 0b00111111100, 0b00001110000 },
  // 5: JAM (kalender/jam)
  { 0b00100000100, 0b01111111110, 0b10100000101, 0b11111111111, 0b10000000001,
    0b10011011001, 0b10011011001, 0b10000000001, 0b10011011001, 0b10000000001, 0b01111111110 }
};

// -------------------- Inisialisasi Default --------------------
void initDefaultMain() {
  mainTimer.enabled = true;
  mainTimer.overrideMode = 0;
  mainTimer.slotCount = 3;
  mainTimer.slots[0] = { true, true, true, 472, 480, 10000UL, 20000UL, 2, 2 };
  mainTimer.slots[1] = { true, true, true, 720, 780, 5000UL, 10000UL, 2, 2 };
  mainTimer.slots[2] = { true, true, true, 1020, 1080, 30000UL, 60000UL, 2, 1 };
  mainTimer.activeSlotIdx = -1;
  mainTimer.phaseOn = true;
  mainTimer.remainingMs = 0;
  mainTimer.cycles = 0;
}

void initDefaultLamp() {
  lampTimer.enabled = true;
  lampTimer.overrideMode = 0;
  lampTimer.slotCount = 2;
  lampTimer.slots[0] = { true, true, true, 540, 480, 8000UL, 12000UL, 2, 2 };
  lampTimer.slots[1] = { true, true, false, 1080, 360, 60000UL, 0UL, 1, 2 };
  lampTimer.activeSlotIdx = -1;
  lampTimer.phaseOn = true;
  lampTimer.remainingMs = 0;
  lampTimer.cycles = 0;
}

void initDefaultWater() {
  waterTimer.enabled = true;
  waterTimer.overrideMode = 0;
  waterTimer.slotCount = 2;
  waterTimer.slots[0] = { true, true, true, 420, 480, 10000UL, 20000UL, 2, 2 };
  waterTimer.slots[1] = { true, true, true, 990, 1050, 15000UL, 45000UL, 2, 2 };
  waterTimer.activeSlotIdx = -1;
  waterTimer.phaseOn = true;
  waterTimer.remainingMs = 0;
  waterTimer.cycles = 0;
}

Dh48Timer* getTimerByMode(uint8_t m) {
  if (m == 1) return &mainTimer;
  if (m == 3) return &lampTimer;
  return &waterTimer;
}

uint8_t daysInMonth(uint16_t y, uint8_t m) {
  const uint8_t d[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
  if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || (y % 400 == 0))) return 29;
  return d[(m - 1) % 12];
}

// -------------------- Helper Satuan Durasi (JAM/MNT/DTK/MS) --------------------
const uint8_t DU_H = 0, DU_M = 1, DU_S = 2, DU_MS = 3;
const uint32_t MAX_DUR_MS = 86400000UL;

uint8_t inferUnitFromMs(uint32_t ms) {
  if (ms == 0) return DU_S;
  if (ms < 1000U) return DU_MS;
  if (ms % 3600000U == 0) return DU_H;
  if (ms % 60000U == 0 && (ms / 60000U) <= 99U) return DU_M;
  if (ms % 1000U == 0 && (ms / 1000U) <= 99U) return DU_S;
  if (ms % 60000U == 0) return DU_M;
  if (ms % 1000U == 0) return DU_S;
  return DU_MS;
}

uint16_t unitMinVal(uint8_t u) { return (u == DU_MS) ? 100 : 1; }

uint16_t unitMaxVal(uint8_t u) {
  if (u == DU_H) return 24;
  if (u == DU_MS) return 9900;
  return 99;
}

uint32_t unitFactorMs(uint8_t u) {
  if (u == DU_H) return 3600000UL;
  if (u == DU_M) return 60000UL;
  if (u == DU_S) return 1000UL;
  return 1UL;
}

uint16_t getUnitVal(uint32_t ms, uint8_t u) {
  uint32_t f = unitFactorMs(u);
  uint32_t raw = (u == DU_MS) ? ms : (ms + f / 2U) / f;
  uint16_t lo = unitMinVal(u);
  uint16_t hi = unitMaxVal(u);
  if (raw < (uint32_t)lo) return lo;
  if (raw > (uint32_t)hi) return hi;
  return (uint16_t)raw;
}

uint32_t unitValToMs(uint16_t val, uint8_t u) {
  uint16_t lo = unitMinVal(u);
  uint16_t hi = unitMaxVal(u);
  if (val < lo) val = lo;
  if (val > hi) val = hi;
  return (uint32_t)val * unitFactorMs(u);
}

uint32_t convertUnitMs(uint32_t curMs, uint8_t oldU, uint8_t newU) {
  if (oldU == newU) return unitValToMs(getUnitVal(curMs, newU), newU);
  uint16_t oldV = getUnitVal(curMs, oldU);
  if (newU == DU_MS) {
    uint16_t nv = (oldV >= 1 && oldV <= 9) ? (uint16_t)(oldV * 100) : 500;
    return unitValToMs(nv, DU_MS);
  }
  if (oldU == DU_MS) {
    uint16_t nv = (uint16_t)((oldV + 50) / 100);
    if (nv < 1) nv = 1;
    return unitValToMs(nv, newU);
  }
  return unitValToMs(oldV, newU);
}

const char* unitLcdLabel(uint8_t u) {
  static const char* L[4] = { "JAM", "MNT", "DTK", "MS" };
  return L[u < 4 ? u : DU_S];
}

const char* unitCodeStr(uint8_t u) {
  static const char* C[4] = { "h", "m", "s", "ms" };
  return C[u < 4 ? u : DU_S];
}

uint8_t parseUnitStr(const char* s, uint32_t fallbackMs) {
  if (s) {
    if (strcmp(s, "h") == 0) return DU_H;
    if (strcmp(s, "m") == 0) return DU_M;
    if (strcmp(s, "s") == 0) return DU_S;
    if (strcmp(s, "ms") == 0) return DU_MS;
  }
  return inferUnitFromMs(fallbackMs);
}

// -------------------- Penyimpanan NVS Otomatis & Cadangan RTC --------------------
const uint32_t CFG_MAGIC = 0x4B533530UL; // "KS50"
const uint16_t CFG_VERSION = 2;

struct PersistConfig {
  uint32_t magic;
  uint16_t version;
  uint8_t autoRtcSync;
  uint8_t reserved;
  Dh48Timer mainTimer;
  Dh48Timer lampTimer;
  Dh48Timer waterTimer;
  ClimateChannel tempCh;
  ClimateChannel humCh;
  ClimateChannel coldCh;
  uint32_t checksum;
};

uint32_t calcChecksum(const uint8_t* data, size_t len) {
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < len; i++) {
    h ^= data[i];
    h *= 16777619UL;
  }
  return h;
}

void sanitizeLoadedTimer(Dh48Timer& t) {
  if (t.overrideMode > 2) t.overrideMode = 0;
  if (t.slotCount > MAX_SLOTS) t.slotCount = MAX_SLOTS;
  for (uint8_t i = 0; i < t.slotCount; i++) {
    t.slots[i].startMin %= 1440;
    t.slots[i].endMin %= 1440;
    if (t.slots[i].onMs < 100U) t.slots[i].onMs = 100U;
    if (t.slots[i].onMs > MAX_DUR_MS) t.slots[i].onMs = MAX_DUR_MS;
    if (t.slots[i].offMs > MAX_DUR_MS) t.slots[i].offMs = MAX_DUR_MS;
    if (t.slots[i].onUnit > 3) t.slots[i].onUnit = inferUnitFromMs(t.slots[i].onMs);
    if (t.slots[i].offUnit > 3) t.slots[i].offUnit = (t.slots[i].offMs > 0) ? inferUnitFromMs(t.slots[i].offMs) : DU_S;
  }
  t.activeSlotIdx = -1;
  t.phaseOn = true;
  t.remainingMs = 0;
  t.cycles = 0;
}

void saveConfig() {
  PersistConfig pc;
  memset(&pc, 0, sizeof(pc));
  pc.magic = CFG_MAGIC;
  pc.version = CFG_VERSION;
  pc.autoRtcSync = autoRtcSync ? 1 : 0;
  pc.mainTimer = mainTimer;
  pc.lampTimer = lampTimer;
  pc.waterTimer = waterTimer;
  pc.tempCh = tempCh;
  pc.humCh = humCh;
  pc.coldCh = coldCh;
  pc.checksum = calcChecksum((const uint8_t*)&pc, offsetof(PersistConfig, checksum));
  prefs.begin("desktoppintar5", false);
  prefs.putBytes("cfg", &pc, sizeof(PersistConfig));
  prefs.end();
  cfgDirty = false;
  cfgRev++;
}

void markConfigDirty() {
  cfgDirty = true;
  cfgDirtyAt = millis();
}

void loadConfig() {
  initDefaultMain();
  initDefaultLamp();
  initDefaultWater();
  autoRtcSync = true;
  prefs.begin("desktoppintar5", true);
  bool ok = false;
  PersistConfig pc;
  if (prefs.getBytesLength("cfg") == sizeof(PersistConfig)) {
    prefs.getBytes("cfg", &pc, sizeof(PersistConfig));
    uint32_t sum = calcChecksum((const uint8_t*)&pc, offsetof(PersistConfig, checksum));
    if (pc.magic == CFG_MAGIC && pc.version == CFG_VERSION && pc.checksum == sum) {
      autoRtcSync = (pc.autoRtcSync != 0);
      mainTimer = pc.mainTimer;
      lampTimer = pc.lampTimer;
      waterTimer = pc.waterTimer;
      tempCh = pc.tempCh;
      humCh = pc.humCh;
      coldCh = pc.coldCh;
      sanitizeLoadedTimer(mainTimer);
      sanitizeLoadedTimer(lampTimer);
      sanitizeLoadedTimer(waterTimer);
      if (tempCh.overrideMode > 2) tempCh.overrideMode = 0;
      if (humCh.overrideMode > 2) humCh.overrideMode = 0;
      if (coldCh.overrideMode > 2) coldCh.overrideMode = 0;
      tempCh.state = false;
      humCh.state = false;
      coldCh.state = false;
      ok = true;
    }
  }
  prefs.end();
  if (!ok) {
    saveConfig();
  }
}

void saveRtcFallback(uint32_t epoch) {
  if (epoch < 1704067200UL) return; // < 2024-01-01
  rtcFallbackEpoch = epoch;
  rtcFallbackBaseMs = millis();
  prefs.begin("ks_rtc", false);
  prefs.putUInt("epoch", epoch);
  prefs.end();
}

void loadRtcFallback() {
  prefs.begin("ks_rtc", true);
  uint32_t ep = prefs.getUInt("epoch", 0);
  prefs.end();
  if (ep >= 1704067200UL) {
    rtcFallbackEpoch = ep;
    rtcFallbackBaseMs = millis();
  }
}

// -------------------- Cuaca Lokasi (NVS "ks_wx" + Open-Meteo) --------------------
String sanitizeCityAscii(const String& raw) {
  String out = "";
  for (size_t i = 0; i < raw.length() && out.length() < 22; i++) {
    char c = raw.charAt(i);
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
        c == ' ' || c == ',' || c == '.' || c == '-') {
      out += c;
    }
  }
  out.trim();
  return out;
}

void saveWeatherLoc() {
  prefs.begin("ks_wx", false);
  prefs.putString("city", wxCity);
  prefs.putFloat("lat", wxLat);
  prefs.putFloat("lon", wxLon);
  prefs.putBool("has", wxHasLoc);
  prefs.putBool("auto", wxAuto);
  prefs.end();
}

void loadWeatherLoc() {
  prefs.begin("ks_wx", true);
  wxCity = sanitizeCityAscii(prefs.getString("city", ""));
  wxLat = prefs.getFloat("lat", 0.0f);
  wxLon = prefs.getFloat("lon", 0.0f);
  wxHasLoc = prefs.getBool("has", false);
  wxAuto = prefs.getBool("auto", true);
  prefs.end();
  if (!isfinite(wxLat) || !isfinite(wxLon) || (wxLat == 0.0f && wxLon == 0.0f)) {
    wxHasLoc = false;
  }
}

volatile bool wxTaskRunning = false;
volatile bool wxTaskDone = false;
bool wxResLocOk = false;
float wxResLat = 0.0f;
float wxResLon = 0.0f;
char wxResCity[24] = {0};
bool wxResWeatherOk = false;
float wxResTemp = 0.0f;
uint8_t wxResHum = 0;
uint8_t wxResCode = 0;
bool wxResIsDay = true;

bool fetchWeatherSync(bool inLocOk, bool inAuto, float inLat, float inLon,
                      bool& outLocChanged, float& outLat, float& outLon, String& outCity,
                      bool& outWxOk, float& outTemp, uint8_t& outHum, uint8_t& outCode, bool& outDay) {
  outLocChanged = false;
  outWxOk = false;
  bool hasLoc = inLocOk;
  float lat = inLat;
  float lon = inLon;

  WiFiClient wxClient;
  HTTPClient http;
  http.setConnectTimeout(1800);
  http.setTimeout(2200);
  http.setReuse(false);

  if (!hasLoc && inAuto) {
    if (http.begin(wxClient, "http://ip-api.com/json/?fields=status,city,regionName,lat,lon")) {
      int code = http.GET();
      if (code == 200) {
        JsonDocument doc;
        if (!deserializeJson(doc, http.getString())) {
          const char* st = doc["status"] | "";
          if (strcmp(st, "success") == 0) {
            float la = doc["lat"] | 0.0f;
            float lo = doc["lon"] | 0.0f;
            String ct = sanitizeCityAscii(String(doc["city"] | ""));
            if (ct.length() == 0) ct = sanitizeCityAscii(String(doc["regionName"] | "Lokasi"));
            if (isfinite(la) && isfinite(lo) && (la != 0.0f || lo != 0.0f)) {
              lat = la; lon = lo; hasLoc = true;
              outLocChanged = true; outLat = la; outLon = lo; outCity = ct;
            }
          }
        }
      }
      http.end();
    }
  }
  if (!hasLoc) return false;

  char url[192];
  snprintf(url, sizeof(url),
    "http://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f&current=temperature_2m,relative_humidity_2m,weather_code,is_day&timezone=auto",
    lat, lon);
  if (http.begin(wxClient, url)) {
    int code = http.GET();
    if (code == 200) {
      JsonDocument doc;
      if (!deserializeJson(doc, http.getString())) {
        JsonObject cur = doc["current"].as<JsonObject>();
        if (!cur.isNull() && cur["temperature_2m"].is<float>()) {
          outTemp = cur["temperature_2m"].as<float>();
          int hm = (int)lroundf(cur["relative_humidity_2m"] | 0.0f);
          outHum = (uint8_t)constrain(hm, 0, 100);
          outCode = (uint8_t)(cur["weather_code"] | 0);
          outDay = ((int)(cur["is_day"] | 1)) != 0;
          outWxOk = true;
        }
      }
    }
    http.end();
  }
  return outWxOk;
}

void wxBgTask(void* param) {
  (void)param;
  bool locChg = false, wxOk = false, day = true;
  float la = 0.0f, lo = 0.0f, tp = 0.0f;
  uint8_t hm = 0, cd = 0;
  String ct = "";
  fetchWeatherSync(wxHasLoc, wxAuto, wxLat, wxLon, locChg, la, lo, ct, wxOk, tp, hm, cd, day);
  wxResLocOk = locChg;
  if (locChg) {
    wxResLat = la;
    wxResLon = lo;
    strncpy(wxResCity, ct.c_str(), sizeof(wxResCity) - 1);
    wxResCity[sizeof(wxResCity) - 1] = 0;
  }
  wxResWeatherOk = wxOk;
  wxResTemp = tp;
  wxResHum = hm;
  wxResCode = cd;
  wxResIsDay = day;
  wxTaskDone = true;
  wxTaskRunning = false;
  vTaskDelete(NULL);
}

void pollWeather(bool force) {
  if (wxTaskDone) {
    wxTaskDone = false;
    if (wxResLocOk) {
      wxLat = wxResLat;
      wxLon = wxResLon;
      wxCity = String(wxResCity);
      wxHasLoc = true;
      saveWeatherLoc();
    }
    if (wxResWeatherOk) {
      wxTemp = wxResTemp;
      wxHum = wxResHum;
      wxCode = wxResCode;
      wxIsDay = wxResIsDay;
      wxValid = true;
      wxLastOk = true;
      if (uiScreen == 3) needRedraw = true;
    } else {
      wxLastOk = false;
    }
  }
  if (WiFi.status() != WL_CONNECTED || apMode || pendingRestartMs > 0) return;
  unsigned long nowMs = millis();
  if (!force) {
    if (wxTaskRunning) return;
    if (uiEditing || uiScreen == 2 || (nowMs - lastUiInputMs < 3000UL)) return;
    if (!wxFetchedOnce) {
      if (nowMs < 4000UL) return;
    } else {
      unsigned long interval = wxLastOk ? 900000UL : 90000UL;
      if (nowMs - lastWxMs < interval) return;
    }
    lastWxMs = nowMs;
    wxFetchedOnce = true;
    wxTaskRunning = true;
    if (xTaskCreatePinnedToCore(wxBgTask, "wxBg", 6144, NULL, 1, NULL, 0) != pdPASS) {
      wxTaskRunning = false;
    }
    return;
  }
  lastWxMs = nowMs;
  wxFetchedOnce = true;
  bool locChg = false, wxOk = false, day = true;
  float la = 0.0f, lo = 0.0f, tp = 0.0f;
  uint8_t hm = 0, cd = 0;
  String ct = "";
  fetchWeatherSync(wxHasLoc, wxAuto, wxLat, wxLon, locChg, la, lo, ct, wxOk, tp, hm, cd, day);
  if (locChg) { wxLat = la; wxLon = lo; wxCity = ct; wxHasLoc = true; saveWeatherLoc(); }
  if (wxOk) {
    wxTemp = tp; wxHum = hm; wxCode = cd; wxIsDay = day; wxValid = true; wxLastOk = true;
    if (uiScreen == 3) needRedraw = true;
  } else {
    wxLastOk = false;
  }
}

// -------------------- Logika Multi-Sesi Flip-Flop (Presisi ms) --------------------
inline bool slotIsFullDay(const FlipFlopSlot& s) {
  return !s.useSchedule || (s.startMin == s.endMin);
}

inline uint32_t slotGetOnMs(const FlipFlopSlot& s) {
  return max((uint32_t)100, s.onMs);
}

inline uint32_t slotGetOffMs(const FlipFlopSlot& s) {
  return s.useFlipFlop ? s.offMs : 0UL;
}

inline bool slotIsSubSec(const FlipFlopSlot& s) {
  uint32_t onM = slotGetOnMs(s);
  uint32_t offM = slotGetOffMs(s);
  return (onM % 1000UL != 0) || (offM > 0 && (offM % 1000UL != 0));
}

int8_t findActiveSlotIdx(const Dh48Timer& t, uint16_t nowMin) {
  int8_t fallback24 = -1;
  uint8_t cnt = min((uint8_t)MAX_SLOTS, t.slotCount);
  for (uint8_t i = 0; i < cnt; i++) {
    const FlipFlopSlot& s = t.slots[i];
    if (!s.enabled) continue;
    if (slotIsFullDay(s)) {
      if (fallback24 < 0) fallback24 = i;
      continue;
    }
    bool inWin = (s.startMin < s.endMin)
      ? (nowMin >= s.startMin && nowMin < s.endMin)
      : (nowMin >= s.startMin || nowMin < s.endMin);
    if (inWin) return i;
  }
  return fallback24;
}

bool updateDh48(Dh48Timer& t, uint32_t dtMs, uint16_t nowMin) {
  if (!t.enabled) return false;
  if (t.overrideMode == 1) return true;
  if (t.overrideMode == 2) return false;

  int8_t idx = findActiveSlotIdx(t, nowMin);
  if (idx < 0) {
    t.activeSlotIdx = -1;
    t.remainingMs = 0;
    return false;
  }

  FlipFlopSlot& s = t.slots[idx];
  uint32_t onM = slotGetOnMs(s);
  uint32_t offM = slotGetOffMs(s);

  if (t.activeSlotIdx != idx) {
    t.activeSlotIdx = idx;
    t.phaseOn = true;
    t.remainingMs = onM;
    t.cycles = 0;
    return true;
  }

  if (offM == 0) {
    t.phaseOn = true;
    t.remainingMs = onM;
    return true;
  }

  if (dtMs >= t.remainingMs) {
    if (t.phaseOn) {
      t.cycles++;
      t.phaseOn = false;
      t.remainingMs = offM;
    } else {
      t.phaseOn = true;
      t.remainingMs = onM;
    }
  } else {
    t.remainingMs -= dtMs;
  }
  return t.phaseOn;
}

bool updateClimate(ClimateChannel& ch, float val) {
  if (!ch.enabled) { ch.state = false; return false; }
  if (ch.overrideMode == 1) { ch.state = true; return true; }
  if (ch.overrideMode == 2) { ch.state = false; return false; }
  if (ch.onThreshold >= ch.offThreshold) {
    if (val >= ch.onThreshold) ch.state = true;
    else if (val <= ch.offThreshold) ch.state = false;
  } else {
    if (val <= ch.onThreshold) ch.state = true;
    else if (val >= ch.offThreshold) ch.state = false;
  }
  return ch.state;
}

uint8_t lastWrittenRelayMask = 0xFF;

void writeRelays(bool force = false) {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 6; i++) {
    bool lvl = RELAY_ACTIVE_LOW ? !relays[i] : relays[i];
    if (lvl) mask |= (1 << i);
  }
  if (!force && mask == lastWrittenRelayMask) return;
  lastWrittenRelayMask = mask;
#if USE_74HC595
  digitalWrite(SR_LATCH, LOW);
  shiftOut(SR_DATA, SR_CLK, MSBFIRST, mask);
  digitalWrite(SR_LATCH, HIGH);
#else
  for (uint8_t i = 0; i < 6; i++) {
    digitalWrite(SSR_PINS[i], (mask & (1 << i)) ? HIGH : LOW);
  }
#endif
}

// -------------------- Tampilan LCD Gaya Android --------------------
DateTime getNowSafe() {
  if (rtcOk) return rtc.now();
  if (rtcFallbackEpoch >= 1704067200UL) {
    return DateTime(rtcFallbackEpoch + (uint32_t)((millis() - rtcFallbackBaseMs) / 1000UL));
  }
  return DateTime(2026, 1, 1, 0, 0, 0) + TimeSpan(millis() / 1000UL);
}

int wrapMod(int val, int delta, int mod) {
  int r = (val + delta) % mod;
  return r < 0 ? r + mod : r;
}

uint8_t getRelayMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < 6; i++) if (relays[i]) m |= (1 << i);
  return m;
}

void drawAppIcon(uint8_t idx, int x, int y, uint16_t color) {
  if (idx >= 6) return;
  tft.startWrite();
  for (int r = 0; r < 11; r++) {
    uint16_t row = pgm_read_word(&APP_ICONS[idx][r]);
    for (int c = 0; c < 11; c++) {
      if (row & (1 << (10 - c))) {
        tft.writePixel(x + c, y + r, color);
      }
    }
  }
  tft.endWrite();
}

void drawBox(int x, int y, int w, int h, uint16_t fill, uint16_t stroke, bool thick = false) {
  tft.fillRoundRect(x, y, w, h, 3, fill);
  tft.drawRoundRect(x, y, w, h, 3, stroke);
  if (thick) {
    tft.drawRoundRect(x + 1, y + 1, w - 2, h - 2, 2, stroke);
  }
}

void printCenter(const char* txt, int cx, int y, uint8_t sz, uint16_t fg, uint16_t bg) {
  int tw = (int)strlen(txt) * 6 * sz - sz;
  tft.setTextSize(sz);
  tft.setTextColor(fg, bg);
  tft.setCursor(cx - tw / 2, y);
  tft.print(txt);
}

void printRight(const char* txt, int rx, int y, uint8_t sz, uint16_t fg, uint16_t bg) {
  int tw = (int)strlen(txt) * 6 * sz - sz;
  tft.setTextSize(sz);
  tft.setTextColor(fg, bg);
  tft.setCursor(rx - tw, y);
  tft.print(txt);
}

void fmtCompactMs(uint32_t ms, char* out, size_t n) {
  if (ms == 0) { snprintf(out, n, "0S"); return; }
  if (ms < 1000UL) {
    if (ms % 100UL == 0) snprintf(out, n, ".%luS", ms / 100UL);
    else snprintf(out, n, "%luMS", ms);
    return;
  }
  uint32_t s = ms / 1000UL;
  uint32_t remMs = ms % 1000UL;
  uint32_t h = s / 3600UL;
  uint32_t m = (s % 3600UL) / 60UL;
  uint32_t sec = s % 60UL;
  if (h > 0 && m == 0 && sec == 0 && remMs == 0) snprintf(out, n, "%luH", h);
  else if (h == 0 && m > 0 && sec == 0 && remMs == 0) snprintf(out, n, "%luM", m);
  else if (h == 0 && m == 0) {
    uint32_t d = remMs / 100UL;
    if (d > 0) snprintf(out, n, "%lu.%luS", sec, d);
    else snprintf(out, n, "%luS", sec);
  }
  else if (h > 0) snprintf(out, n, "%luH%02luM", h, m);
  else snprintf(out, n, "%luM%02luS", m, sec);
}

void drawSwitch(int x, int y, bool on) {
  tft.fillRoundRect(x, y, 16, 7, 3, on ? C_GREEN : C_BORDER);
  tft.fillRect(on ? x + 10 : x + 1, y + 1, 5, 5, ST77XX_WHITE);
}

void drawHintIfChanged(const char* txt, uint16_t col, int w, int h, bool full) {
  if (!full && prevHint == txt) return;
  prevHint = txt;
  tft.fillRect(2, h - 11, w - 4, 9, C_BG);
  printCenter(txt, w / 2, h - 10, 1, col, C_BG);
}

void drawStatusBar(const DateTime& now, bool full) {
  int w = tft.width();
  bool hi = (uiScreen == 2);
  uint16_t bg = hi ? 0x0969 : C_BAR;
  if (full) {
    tft.fillRect(0, 0, w, 13, bg);
    tft.drawFastHLine(0, 13, w, hi ? C_CYAN : C_BORDER);
  }
  if (full || now.second() != prevSec) {
    prevSec = now.second();
    char tBuf[12];
    snprintf(tBuf, sizeof(tBuf), "%02d:%02d:%02d", now.hour(), now.minute(), now.second());
    tft.setTextSize(1);
    tft.setTextColor(hi ? C_SKY : ST77XX_WHITE, bg);
    tft.setCursor(4, 3);
    tft.print(tBuf);
  }
  if (full || now.day() != prevDay || now.month() != prevMonth || now.year() != prevYear) {
    prevDay = now.day();
    prevMonth = now.month();
    prevYear = now.year();
    char dBuf[12];
    snprintf(dBuf, sizeof(dBuf), "%02d/%02d/%02d", now.day(), now.month(), now.year() % 100);
    printRight(dBuf, w - 4, 3, 1, hi ? C_TEXT : C_MUTED, bg);
  }
}

void drawRelayBar(int w, int h, bool full) {
  uint8_t mask = getRelayMask();
  if (!full && mask == prevRelayMask) return;
  int barY = h - 12;
  if (full) {
    tft.fillRect(0, barY - 1, w, 13, 0x0883);
    tft.drawFastHLine(0, barY - 1, w, C_BORDER);
  }
  int gap = 2, padX = 3;
  int cw = (w - padX * 2 - gap * 5) / 6;
  int ox = (w - (cw * 6 + gap * 5)) / 2;
  char lbl[4];
  for (int i = 0; i < 6; i++) {
    if (!full && ((mask ^ prevRelayMask) & (1 << i)) == 0) continue;
    int cx = ox + i * (cw + gap);
    bool on = (mask & (1 << i)) != 0;
    uint16_t bg = on ? C_GREEN : C_CARD;
    tft.fillRect(cx, barY + 1, cw, 9, bg);
    snprintf(lbl, sizeof(lbl), "S%d", i + 1);
    printCenter(lbl, cx + cw / 2, barY + 2, 1, on ? ST77XX_WHITE : C_SUB, bg);
  }
  prevRelayMask = mask;
}

void drawViewButtons(int w, int h, uint8_t act, bool full) {
  if (!full && (int8_t)act == prevViewAct) return;
  prevViewAct = act;
  int btnY = h - 25;
  int btnH = 11;
  int btnW = (w - 14) / 2;
  int lx = 5;
  int rx = 9 + btnW;

  bool lSel = (act == 0);
  drawBox(lx, btnY, btnW, btnH, lSel ? C_CARD_HI : C_CARD, lSel ? C_CYAN : C_BORDER);
  printCenter("< BALIK", lx + btnW / 2, btnY + 2, 1, lSel ? ST77XX_WHITE : C_SUB, lSel ? C_CARD_HI : C_CARD);

  bool rSel = (act == 1);
  drawBox(rx, btnY, btnW, btnH, rSel ? C_CARD_HI : C_CARD, rSel ? C_CYAN : C_BORDER);
  printCenter("ATUR >", rx + btnW / 2, btnY + 2, 1, rSel ? ST77XX_WHITE : C_SUB, rSel ? C_CARD_HI : C_CARD);
}

enum MenuKind : uint8_t {
  MK_TEMP_EN = 1, MK_TEMP_ON, MK_TEMP_OFF,
  MK_HUM_EN, MK_HUM_ON, MK_HUM_OFF,
  MK_COLD_EN, MK_COLD_ON, MK_COLD_OFF, MK_COLD_OVR,
  MK_BACK
};

uint8_t buildClimateMenu(uint8_t* list) {
  uint8_t n = 0;
  if (activeMode == 2) {
    list[n++] = MK_TEMP_EN;
    if (tempCh.enabled) {
      list[n++] = MK_TEMP_ON;
      list[n++] = MK_TEMP_OFF;
    }
    list[n++] = MK_HUM_EN;
    if (humCh.enabled) {
      list[n++] = MK_HUM_ON;
      list[n++] = MK_HUM_OFF;
    }
  } else {
    list[n++] = MK_COLD_EN;
    if (coldCh.enabled) {
      list[n++] = MK_COLD_ON;
      list[n++] = MK_COLD_OFF;
      list[n++] = MK_COLD_OVR;
    }
  }
  list[n++] = MK_BACK;
  return n;
}

uint8_t getMenuCount() {
  if (activeMode == 1 || activeMode == 3 || activeMode == 5) {
    Dh48Timer* t = getTimerByMode(activeMode);
    return 1 + t->slotCount + (t->slotCount < MAX_SLOTS ? 1 : 0) + 1;
  }
  uint8_t tmp[8];
  return buildClimateMenu(tmp);
}

enum SlotKind : uint8_t {
  SK_ENABLED = 0, SK_USE_SCHED,
  SK_S_HR, SK_S_MIN, SK_E_HR, SK_E_MIN,
  SK_ON_UNIT, SK_ON_VAL,
  SK_USE_FF,
  SK_OFF_UNIT, SK_OFF_VAL,
  SK_DELETE, SK_BACK
};

uint8_t buildSlotMenu(const FlipFlopSlot& s, uint8_t* list) {
  uint8_t n = 0;
  list[n++] = SK_ENABLED;
  list[n++] = SK_USE_SCHED;
  if (s.useSchedule) {
    list[n++] = SK_S_HR;
    list[n++] = SK_S_MIN;
    list[n++] = SK_E_HR;
    list[n++] = SK_E_MIN;
  }
  list[n++] = SK_ON_UNIT;
  list[n++] = SK_ON_VAL;
  list[n++] = SK_USE_FF;
  if (s.useFlipFlop) {
    list[n++] = SK_OFF_UNIT;
    list[n++] = SK_OFF_VAL;
  }
  list[n++] = SK_DELETE;
  list[n++] = SK_BACK;
  return n;
}

uint16_t rainbow565(uint8_t pos) {
  uint8_t r, g, b;
  if (pos < 85) {
    r = (uint8_t)(255 - pos * 3);
    g = (uint8_t)(pos * 3);
    b = 0;
  } else if (pos < 170) {
    uint8_t q = (uint8_t)(pos - 85);
    r = 0;
    g = (uint8_t)(255 - q * 3);
    b = (uint8_t)(q * 3);
  } else {
    uint8_t q = (uint8_t)(pos - 170);
    r = (uint8_t)(q * 3);
    g = 0;
    b = (uint8_t)(255 - q * 3);
  }
  r = (uint8_t)(86 + ((uint16_t)r * 164) / 255);
  g = (uint8_t)(86 + ((uint16_t)g * 164) / 255);
  b = (uint8_t)(86 + ((uint16_t)b * 164) / 255);
  return ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
}

void writeRainbowHLine(int x, int y, int w, uint8_t phase) {
  if (w <= 0) return;
  for (int i = 0; i < w; i++) {
    uint8_t p = (uint8_t)(phase + ((uint16_t)i * 220) / (uint16_t)w);
    tft.writePixel(x + i, y, rainbow565(p));
  }
}

const char* wxCodeLabel(uint8_t code) {
  if (code == 0) return "CERAH";
  if (code == 1 || code == 2) return "BERAWAN";
  if (code == 3) return "MENDUNG";
  if (code == 45 || code == 48) return "KABUT";
  if (code >= 51 && code <= 57) return "GERIMIS";
  if ((code >= 61 && code <= 67) || (code >= 80 && code <= 82)) return "HUJAN";
  if ((code >= 71 && code <= 77) || code == 85 || code == 86) return "SALJU";
  if (code >= 95) return "BADAI";
  return "BERAWAN";
}

uint8_t wxIconKind(uint8_t code, bool isDay) {
  // 0=sun, 1=moon, 2=partly, 3=cloud, 4=fog, 5=rain, 6=storm
  if (code == 0) return isDay ? 0 : 1;
  if (code == 1 || code == 2) return isDay ? 2 : 3;
  if (code == 3) return 3;
  if (code == 45 || code == 48) return 4;
  if ((code >= 51 && code <= 67) || (code >= 80 && code <= 82)) return 5;
  if (code >= 95) return 6;
  return 3;
}

static const uint16_t WX_CLOUD[5] PROGMEM = {
  0b00011110000, 0b00111111000, 0b01111111100, 0b11111111110, 0b01111111110
};
static const uint16_t WX_SUN[9] PROGMEM = {
  0b000010000, 0b010010010, 0b001111100, 0b001111100, 0b110111011,
  0b001111100, 0b001111100, 0b010010010, 0b000010000
};
static const uint8_t WX_MOON[7] PROGMEM = {
  0b0001111, 0b0111110, 0b1111000, 0b1111000, 0b1111000, 0b0111110, 0b0001111
};
static const uint8_t WX_BOLT[5] PROGMEM = {
  0b0011, 0b0110, 0b1110, 0b0110, 0b1000
};

void drawWeatherIcon(uint8_t kind, int x, int y, uint16_t bg) {
  tft.fillRect(x, y, 13, 11, bg);
  tft.startWrite();
  auto drawCloud = [&](int ox, int oy, int rows, uint16_t col) {
    for (int r = 0; r < rows; r++) {
      uint16_t m = pgm_read_word(&WX_CLOUD[r]);
      for (int c = 0; c < 11; c++) if (m & (1 << (10 - c))) tft.writePixel(x + ox + c, y + oy + r, col);
    }
  };
  if (kind == 0) {
    for (int r = 0; r < 9; r++) {
      uint16_t m = pgm_read_word(&WX_SUN[r]);
      for (int c = 0; c < 9; c++) if (m & (1 << (8 - c))) tft.writePixel(x + 2 + c, y + 1 + r, C_AMBER);
    }
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) tft.writePixel(x + 5 + c, y + 4 + r, 0xFF71);
  } else if (kind == 1) {
    for (int r = 0; r < 7; r++) {
      uint8_t m = pgm_read_byte(&WX_MOON[r]);
      for (int c = 0; c < 7; c++) if (m & (1 << (6 - c))) tft.writePixel(x + 2 + c, y + 2 + r, 0xE73C);
    }
    tft.writePixel(x + 10, y + 2, 0xFF31);
    tft.writePixel(x + 11, y + 5, 0xBF3F);
  } else if (kind == 2) {
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) tft.writePixel(x + 6 + c, y + 1 + r, C_AMBER);
    tft.writePixel(x + 8, y, 0xFF08);
    tft.writePixel(x + 11, y + 2, 0xFF08);
    drawCloud(1, 4, 5, 0xE73C);
  } else if (kind == 3) {
    drawCloud(1, 3, 5, C_TEXT);
  } else if (kind == 4) {
    drawCloud(1, 1, 4, C_MUTED);
    for (int c = 1; c < 11; c++) tft.writePixel(x + c, y + 7, C_SUB);
    for (int c = 2; c < 11; c++) tft.writePixel(x + c, y + 9, C_SUB);
  } else if (kind == 5) {
    drawCloud(1, 1, 5, C_TEXT);
    tft.writePixel(x + 3, y + 7, C_CYAN); tft.writePixel(x + 3, y + 8, C_CYAN);
    tft.writePixel(x + 6, y + 8, C_CYAN); tft.writePixel(x + 6, y + 9, C_CYAN);
    tft.writePixel(x + 9, y + 7, C_CYAN); tft.writePixel(x + 9, y + 8, C_CYAN);
  } else {
    drawCloud(1, 1, 5, C_MUTED);
    for (int r = 0; r < 5; r++) {
      uint8_t m = pgm_read_byte(&WX_BOLT[r]);
      for (int c = 0; c < 4; c++) if (m & (1 << (3 - c))) tft.writePixel(x + 4 + c, y + 6 + r, 0xFF08);
    }
  }
  tft.endWrite();
}

void drawDashboardRainbow(int w, int h, bool land, uint8_t phase) {
  (void)h;
  const uint16_t C_DASH_CARD = 0x08A3; // #0B121C
  int sx = land ? 5 : 6;
  int sy = land ? 60 : 85;
  int sw = w - sx * 2;
  int sh = land ? 37 : 44;
  uint16_t leftCol = rainbow565((uint8_t)(phase + 24));
  uint16_t rightCol = rainbow565((uint8_t)(phase + 156));
  uint16_t accent = rainbow565((uint8_t)(phase + 60));

  tft.startWrite();
  writeRainbowHLine(0, 0, w, phase);
  writeRainbowHLine(0, 1, w, (uint8_t)(phase + 8));
  writeRainbowHLine(sx, sy, sw, (uint8_t)(phase + 24));
  writeRainbowHLine(sx, sy + 1, sw, (uint8_t)(phase + 32));
  writeRainbowHLine(sx, sy + sh - 2, sw, (uint8_t)(phase + 148));
  writeRainbowHLine(sx, sy + sh - 1, sw, (uint8_t)(phase + 156));
  for (int y = sy + 2; y < sy + sh - 2; y++) {
    tft.writePixel(sx, y, leftCol);
    tft.writePixel(sx + sw - 1, y, rightCol);
  }
  for (int dy = 0; dy < 5; dy++) {
    for (int dx = 0; dx < 3; dx++) {
      tft.writePixel(sx + 6 + dx, sy + 7 + dy, accent);
    }
  }
  int dotY = sy + sh - 5;
  int totalDotsW = 32; // 4*3 + 8 + 4*3
  int dx = sx + (sw - totalDotsW) / 2;
  uint8_t curIdx = dashIdx % 5;
  for (uint8_t i = 0; i < 5; i++) {
    int dw = (i == curIdx) ? 8 : 3;
    if (i == curIdx) {
      for (int c = 0; c < dw; c++) {
        tft.writePixel(dx + c, dotY, accent);
        tft.writePixel(dx + c, dotY + 1, accent);
      }
    }
    dx += dw + 3;
  }
  tft.endWrite();

  static const char* dNames[5] = { "TIMER", "SUHU", "LAMPU", "DINGIN", "AIR" };
  tft.setTextSize(1);
  tft.setTextColor(accent, C_DASH_CARD);
  tft.setCursor(sx + 12, sy + 6);
  tft.print(dNames[curIdx]);
}

void fmtDashTimer(const Dh48Timer& t, char* val, size_t vn, char* badge, size_t bn, bool& isOn, bool& isWait) {
  isOn = false; isWait = false;
  if (!t.enabled) { snprintf(val, vn, "MATI"); snprintf(badge, bn, "NON"); return; }
  if (t.overrideMode == 1) { snprintf(val, vn, "PAKSA ON"); snprintf(badge, bn, "ON"); isOn = true; return; }
  if (t.overrideMode == 2) { snprintf(val, vn, "PAKSA OFF"); snprintf(badge, bn, "OFF"); return; }
  if (t.activeSlotIdx < 0 || t.activeSlotIdx >= t.slotCount) {
    snprintf(val, vn, "SIAGA"); snprintf(badge, bn, "WAIT"); isWait = true; return;
  }
  const FlipFlopSlot& s = t.slots[t.activeSlotIdx];
  if (slotGetOffMs(s) == 0) { snprintf(val, vn, "TERUS"); snprintf(badge, bn, "ON"); isOn = true; return; }
  isOn = t.phaseOn;
  snprintf(badge, bn, isOn ? "ON" : "OFF");
  if (slotIsSubSec(s) && t.remainingMs < 3600000UL) {
    uint32_t ts = t.remainingMs / 1000UL;
    uint32_t d = (t.remainingMs % 1000UL) / 100UL;
    snprintf(val, vn, "%02lu:%02lu.%lu", (unsigned long)(ts / 60UL), (unsigned long)(ts % 60UL), (unsigned long)d);
  } else {
    uint32_t sc = (t.remainingMs + 999UL) / 1000UL;
    uint32_t h = sc / 3600UL, m = (sc % 3600UL) / 60UL, ss = sc % 60UL;
    if (h > 0) snprintf(val, vn, "%02lu:%02lu:%02lu", (unsigned long)h, (unsigned long)m, (unsigned long)ss);
    else snprintf(val, vn, "%02lu:%02lu", (unsigned long)m, (unsigned long)ss);
  }
}

void drawDashboard(const DateTime& now, int w, int h, bool land, bool full) {
  static const char* DAYS_S[7] = { "MIN", "SEN", "SEL", "RAB", "KAM", "JUM", "SAB" };
  static const char* MONS_S[12] = { "JAN", "FEB", "MAR", "APR", "MEI", "JUN", "JUL", "AGU", "SEP", "OKT", "NOV", "DES" };
  const uint16_t C_DASH_CARD = 0x08A3; // #0B121C
  const uint16_t C_YEL_SOFT = 0xFF71;  // #FEF08A

  int sx = land ? 5 : 6;
  int sy = land ? 60 : 85;
  int sw = w - sx * 2;
  int sh = land ? 37 : 44;

  if (full) {
    tft.fillRect(sx, sy + 1, sw, sh - 2, C_DASH_CARD);
    if (land) {
      tft.drawFastVLine(108, 18, 36, C_BORDER);
    } else {
      drawBox(6, 58, 116, 21, C_BAR, C_BORDER);
    }
    // Bottom MENU button
    int my = land ? 103 : 135;
    int mh = 19;
    drawBox(sx, my, sw, mh, C_CARD_HI, C_CYAN, true);
    int labelW = 4 * 6 - 1;
    int groupX = sx + (sw - (labelW + 10)) / 2;
    tft.drawFastHLine(groupX, my + 6, 7, C_SKY);
    tft.drawFastHLine(groupX, my + 9, 7, C_SKY);
    tft.drawFastHLine(groupX, my + 12, 7, C_SKY);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE, C_CARD_HI);
    tft.setCursor(groupX + 10, my + 6);
    tft.print("MENU");
    printRight("OK", sx + sw - 7, my + 6, 1, C_SKY, C_CARD_HI);
  }

  // City + right tag (live status Server/Wi-Fi)
  int maxCity = land ? 14 : 12;
  String cityShow = wxCity.length() > 0 ? wxCity : (apMode ? String("SETUP AP") : (WiFi.status() == WL_CONNECTED ? savedSsid : String("LOKASI...")));
  cityShow.toUpperCase();
  if ((int)cityShow.length() > maxCity) cityShow = cityShow.substring(0, maxCity);
  char rhBuf[14];
  uint16_t tagCol = C_SUB;
  if (apMode) { snprintf(rhBuf, sizeof(rhBuf), "AP MODE"); tagCol = C_CYAN; }
  else if (WiFi.status() != WL_CONNECTED) { snprintf(rhBuf, sizeof(rhBuf), "NO WIFI"); tagCol = C_RED; }
  else if (mqttClient.connected()) { snprintf(rhBuf, sizeof(rhBuf), "EMQX OK"); tagCol = C_MINT; }
  else if (mqttHost.length() == 0) { snprintf(rhBuf, sizeof(rhBuf), "WIFI OK"); tagCol = C_AMBER; }
  else { snprintf(rhBuf, sizeof(rhBuf), "SRV OFF"); tagCol = C_AMBER; }
  String cityKey = cityShow + "|" + rhBuf + "|" + String((unsigned)tagCol);
  if (full || cityKey != prevDashCity) {
    prevDashCity = cityKey;
    tft.fillRect(0, 4, w, 10, C_BG);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED, C_BG);
    tft.setCursor(5, 5);
    tft.print(cityShow);
    printRight(rhBuf, w - 5, 5, 1, tagCol, C_BG);
  }

  // Clock HH:MM (scale 3) + SS (scale 1 cyan)
  prevSec = now.second();
  char hhmm[8], ssBuf[4], clkKey[12];
  snprintf(hhmm, sizeof(hhmm), "%02d:%02d", now.hour(), now.minute());
  snprintf(ssBuf, sizeof(ssBuf), "%02d", now.second());
  snprintf(clkKey, sizeof(clkKey), "%s:%s", hhmm, ssBuf);
  if (full || prevDashClock != clkKey) {
    bool hmChanged = full || prevDashClock.length() < 5 || prevDashClock.substring(0, 5) != hhmm;
    prevDashClock = clkKey;
    int clockW = 5 * 6 * 3 - 3; // 87 px
    if (land) {
      if (hmChanged) {
        tft.setTextSize(3);
        tft.setTextColor(ST77XX_WHITE, C_BG);
        tft.setCursor(5, 20);
        tft.print(hhmm);
      }
      tft.setTextSize(1);
      tft.setTextColor(C_CYAN, C_BG);
      tft.setCursor(7 + clockW, 33);
      tft.print(ssBuf);
    } else {
      if (hmChanged) {
        printCenter(hhmm, w / 2 - 4, 20, 3, ST77XX_WHITE, C_BG);
      }
      tft.setTextSize(1);
      tft.setTextColor(C_CYAN, C_BG);
      tft.setCursor(w / 2 - 2 + clockW / 2, 33);
      tft.print(ssBuf);
    }
  }

  // Date RAB, 16 DES 2026
  uint8_t dow = now.dayOfTheWeek() % 7;
  uint8_t mo = constrain((int)now.month(), 1, 12) - 1;
  char dateBuf[24];
  snprintf(dateBuf, sizeof(dateBuf), "%s, %02d %s %04d", DAYS_S[dow], now.day(), MONS_S[mo], now.year());
  if (full || prevDashDate != dateBuf) {
    prevDashDate = dateBuf;
    if (land) {
      tft.fillRect(4, 44, 102, 9, C_BG);
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED, C_BG);
      tft.setCursor(5, 45);
      tft.print(dateBuf);
    } else {
      tft.fillRect(2, 44, w - 4, 9, C_BG);
      printCenter(dateBuf, w / 2, 45, 1, C_MUTED, C_BG);
    }
  }

  // Weather readout
  int tRound = wxValid ? (int)lroundf(wxTemp) : -999;
  uint8_t ik = wxValid ? wxIconKind(wxCode, wxIsDay) : 2;
  const char* wLbl = wxValid ? wxCodeLabel(wxCode) : "CUACA";
  char wxKey[24];
  snprintf(wxKey, sizeof(wxKey), "%d|%u|%u|%s", tRound, (unsigned)ik, (unsigned)wxHum, wLbl);
  if (full || prevDashWx != wxKey) {
    prevDashWx = wxKey;
    char tTxt[10];
    if (wxValid) snprintf(tTxt, sizeof(tTxt), "%dC", tRound);
    else snprintf(tTxt, sizeof(tTxt), "--C");
    if (land) {
      int wxCx = 134;
      tft.fillRect(111, 17, w - 112, 38, C_BG);
      drawWeatherIcon(ik, wxCx - 6, 18, C_BG);
      printCenter(tTxt, wxCx, 33, 1, C_YEL_SOFT, C_BG);
      printCenter(wLbl, wxCx, 45, 1, C_SKY, C_BG);
    } else {
      tft.fillRect(9, 60, 110, 17, C_BAR);
      drawWeatherIcon(ik, 12, 63, C_BAR);
      tft.setTextSize(1);
      tft.setTextColor(C_YEL_SOFT, C_BAR);
      tft.setCursor(30, 65);
      tft.print(tTxt);
      tft.setTextColor(C_SKY, C_BAR);
      tft.setCursor(60, 65);
      tft.print(wLbl);
      if (wxValid) {
        char hp[8];
        snprintf(hp, sizeof(hp), "%u%%", (unsigned)wxHum);
        printRight(hp, 117, 65, 1, C_MUTED, C_BAR);
      }
    }
  }

  // Cycling 5-channel status content
  uint8_t curIdx = dashIdx % 5;
  char valBuf[20], badgeBuf[8];
  bool isOn = false, isWait = false;
  if (curIdx == 0) fmtDashTimer(mainTimer, valBuf, sizeof(valBuf), badgeBuf, sizeof(badgeBuf), isOn, isWait);
  else if (curIdx == 1) {
    snprintf(valBuf, sizeof(valBuf), "%.1fC %d%%", curTemp, (int)lroundf(curHum));
    isOn = relays[1] || relays[2];
    snprintf(badgeBuf, sizeof(badgeBuf), (!tempCh.enabled && !humCh.enabled) ? "NON" : (isOn ? "ON" : "OK"));
  } else if (curIdx == 2) fmtDashTimer(lampTimer, valBuf, sizeof(valBuf), badgeBuf, sizeof(badgeBuf), isOn, isWait);
  else if (curIdx == 3) {
    snprintf(valBuf, sizeof(valBuf), "%.1fC", curCold);
    isOn = relays[4];
    snprintf(badgeBuf, sizeof(badgeBuf), !coldCh.enabled ? "NON" : (isOn ? "ON" : "OFF"));
  } else fmtDashTimer(waterTimer, valBuf, sizeof(valBuf), badgeBuf, sizeof(badgeBuf), isOn, isWait);

  bool idxChanged = full || (int8_t)curIdx != prevDashIdx;
  if (idxChanged) {
    prevDashIdx = (int8_t)curIdx;
    tft.fillRect(sx + 10, sy + 5, 58, 9, C_DASH_CARD);
    // Redraw all 5 pagination dots base (inactive)
    int dotY = sy + sh - 5;
    tft.fillRect(sx + 4, dotY, sw - 8, 2, C_DASH_CARD);
    int dx = sx + (sw - 32) / 2;
    uint16_t accent = rainbow565((uint8_t)(rainbowPhase + 60));
    for (uint8_t i = 0; i < 5; i++) {
      int dw = (i == curIdx) ? 8 : 3;
      tft.fillRect(dx, dotY, dw, 2, (i == curIdx) ? accent : 0x320A);
      dx += dw + 3;
    }
  }
  if (idxChanged || prevDashBadge != badgeBuf || prevDashOn != isOn) {
    prevDashBadge = badgeBuf;
    prevDashOn = isOn;
    tft.fillRect(sx + sw - 38, sy + 5, 34, 9, C_DASH_CARD);
    uint16_t bCol = isOn ? C_MINT : (isWait ? C_AMBER : C_MUTED);
    printRight(badgeBuf, sx + sw - 6, sy + 6, 1, bCol, C_DASH_CARD);
  }
  if (idxChanged || prevDashVal != valBuf) {
    prevDashVal = valBuf;
    tft.fillRect(sx + 3, sy + 14, sw - 6, (sh - 21), C_DASH_CARD);
    int innerW = sw - 12;
    int tw2 = (int)strlen(valBuf) * 12 - 2;
    uint8_t vSz = (tw2 <= innerW) ? 2 : 1;
    int valY = land ? (vSz == 2 ? sy + 15 : sy + 18) : (vSz == 2 ? sy + 18 : sy + 21);
    uint16_t vCol = isOn ? ST77XX_WHITE : (isWait ? 0xFF31 : C_TEXT);
    printCenter(valBuf, sx + sw / 2, valY, vSz, vCol, C_DASH_CARD);
  }

  if (full || idxChanged) {
    drawDashboardRainbow(w, h, land, rainbowPhase);
  }
}

void drawHomeTile(int i, bool land, bool sel, bool dotOn) {
  static const char* labels[6] = { "TIMER", "SUHU", "LAMPU", "DINGIN", "AIR", "JAM" };
  int w = tft.width();
  int cols = land ? 3 : 2;
  int tw = land ? 46 : 53;
  int th = land ? 39 : 37;
  int gx = land ? 5 : 6;
  int gy = 4;
  int ox = (w - (cols * tw + (cols - 1) * gx)) / 2;
  int oy = 17;
  int x = ox + (i % cols) * (tw + gx);
  int y = oy + (i / cols) * (th + gy);
  uint16_t tileBg = sel ? C_CARD_HI : C_TILE;

  drawBox(x, y, tw, th, tileBg, sel ? C_CYAN : C_BORDER, sel);

  int bs = land ? 19 : 18;
  int bx = x + (tw - bs) / 2;
  int by = y + 4;
  tft.fillRoundRect(bx, by, bs, bs, 3, TILE_TINT[i]);
  if (sel) tft.drawRoundRect(bx, by, bs, bs, 3, ICON_COL[i]);
  drawAppIcon(i, bx + (bs - 11) / 2, by + (bs - 11) / 2, sel ? ST77XX_WHITE : ICON_COL[i]);

  if (dotOn) {
    tft.fillRect(x + tw - 6, y + 4, 3, 3, 0x262B);
  }
  printCenter(labels[i], x + tw / 2, y + th - 10, 1, sel ? ST77XX_WHITE : C_TEXT, tileBg);
}

void drawHomeBottomBtns(bool land, int8_t cursor) {
  int by = land ? 102 : 141;
  int bh = land ? 13 : 14;
  int lx = land ? 6 : 8;
  int lw = land ? 71 : 53;
  int rx = lx + lw + (land ? 6 : 6);
  int rw = land ? 71 : 53;
  bool selBack = (cursor == 6);
  bool selNet = (cursor == 7);
  uint16_t bgBack = selBack ? C_CARD_HI : C_CARD;
  drawBox(lx, by, lw, bh, bgBack, selBack ? C_CYAN : C_BORDER, selBack);
  printCenter(land ? "< BERANDA" : "< HOME", lx + lw / 2, by + (bh - 7) / 2, 1, selBack ? ST77XX_WHITE : C_MUTED, bgBack);

  uint16_t bgNet = selNet ? C_CARD_HI : C_CARD;
  uint16_t dotCol = apMode ? C_CYAN : (WiFi.status() != WL_CONNECTED ? C_RED : (mqttClient.connected() ? C_MINT : C_AMBER));
  drawBox(rx, by, rw, bh, bgNet, selNet ? C_CYAN : C_BORDER, selNet);
  tft.fillRect(rx + 5, by + (bh - 4) / 2, 4, 4, dotCol);
  printCenter(land ? "WIFI/SRV" : "SERVER", rx + rw / 2 + 3, by + (bh - 7) / 2, 1, selNet ? ST77XX_WHITE : C_TEXT, bgNet);
}

String buildNetStatusSig() {
  return String(apMode ? 1 : 0) + "|" + String((int)WiFi.status()) + "|" +
    String(mqttClient.connected() ? 1 : 0) + "|" + String(mqttClient.state()) + "|" +
    (confirmApReset ? "1" : "0");
}

void drawNetRow(uint8_t idx, int ry, int rw, uint8_t rowH, bool sel) {
  bool isApWarn = (idx == 9 && sel && confirmApReset);
  uint16_t bg = isApWarn ? C_DEL_BG : (sel ? C_CARD_HI : C_CARD);
  uint16_t st = isApWarn ? C_RED : (sel ? C_CYAN : C_BORDER);
  drawBox(4, ry, rw, rowH, bg, st, sel || isApWarn);
  int ty = ry + (rowH - 7) / 2;
  tft.setTextSize(1);
  tft.setCursor(8, ty);
  char val[28];
  uint16_t vCol = C_CYAN;
  bool wifiOk = (!apMode && WiFi.status() == WL_CONNECTED);
  bool mqOk = mqttClient.connected();
  bool narrow = (rw <= 120);

  if (idx == 0) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("WI-FI");
    if (apMode) { snprintf(val, sizeof(val), "MODE AP"); vCol = C_CYAN; }
    else if (wifiOk) { snprintf(val, sizeof(val), "TERHUBUNG"); vCol = C_MINT; }
    else { snprintf(val, sizeof(val), "TERPUTUS"); vCol = C_RED; }
    printRight(val, 4 + rw - 5, ty, 1, vCol, bg);
  } else if (idx == 1) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("SSID");
    String ss = apMode ? String(AP_SSID) : (savedSsid.length() > 0 ? savedSsid : String("-"));
    size_t lim = narrow ? 10 : 14;
    if (ss.length() > lim) ss = ss.substring(0, lim - 2) + "..";
    printRight(ss.c_str(), 4 + rw - 5, ty, 1, C_TEXT, bg);
  } else if (idx == 2) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("IP");
    String ipS = apMode ? WiFi.softAPIP().toString() : (wifiOk ? WiFi.localIP().toString() : String("0.0.0.0"));
    printRight(ipS.c_str(), 4 + rw - 5, ty, 1, wifiOk ? C_SKY : C_SUB, bg);
  } else if (idx == 3) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("SINYAL");
    if (wifiOk) {
      int rssi = WiFi.RSSI();
      snprintf(val, sizeof(val), "%d dBm", rssi);
      vCol = (rssi >= -67) ? C_MINT : ((rssi >= -80) ? C_AMBER : C_RED);
    } else {
      snprintf(val, sizeof(val), "--");
      vCol = C_SUB;
    }
    printRight(val, 4 + rw - 5, ty, 1, vCol, bg);
  } else if (idx == 4) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("SERVER");
    if (mqOk) { snprintf(val, sizeof(val), "TERHUBUNG"); vCol = C_MINT; }
    else if (mqttHost.length() == 0) { snprintf(val, sizeof(val), "BELUM SET"); vCol = C_AMBER; }
    else if (apMode) { snprintf(val, sizeof(val), "MODE AP"); vCol = C_CYAN; }
    else if (!wifiOk) { snprintf(val, sizeof(val), "NO WI-FI"); vCol = C_RED; }
    else {
      int stc = mqttClient.state();
      if (stc == 4 || stc == 5) snprintf(val, sizeof(val), "USER/PW!");
      else snprintf(val, sizeof(val), "GAGAL(%d)", stc);
      vCol = C_RED;
    }
    printRight(val, 4 + rw - 5, ty, 1, vCol, bg);
  } else if (idx == 5) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("HOST");
    String hs = mqttHost.length() > 0 ? mqttHost : String("KOSONG");
    size_t lim = narrow ? 10 : 15;
    if (hs.length() > lim) hs = hs.substring(0, lim - 2) + "..";
    printRight(hs.c_str(), 4 + rw - 5, ty, 1, mqttHost.length() > 0 ? C_TEXT : C_AMBER, bg);
  } else if (idx == 6) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("PORT/TLS");
    snprintf(val, sizeof(val), "%u %s", (unsigned)mqttPort, mqttUseTls ? "TLS" : "TCP");
    printRight(val, 4 + rw - 5, ty, 1, C_CYAN, bg);
  } else if (idx == 7) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("TOPIK");
    String tp = mqttTopic;
    size_t lim = narrow ? 10 : 14;
    if (tp.length() > lim) tp = ".." + tp.substring(tp.length() - (lim - 2));
    printRight(tp.c_str(), 4 + rw - 5, ty, 1, C_TEXT, bg);
  } else if (idx == 8) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_MINT, bg);
    tft.print("TES REKONEK SRV/WIFI");
  } else if (idx == 9) {
    tft.setTextColor(isApWarn ? ST77XX_WHITE : C_AMBER, bg);
    tft.print(isApWarn ? "YAKIN SETUP AP? OK" : "BUKA SETUP AP WIFI");
  } else {
    tft.setTextColor(sel ? ST77XX_WHITE : C_MUTED, bg);
    tft.print("< KEMBALI");
  }
}

void drawMenuRow(uint8_t idx, int ry, int rw, uint8_t rowH, bool sel, bool isAdj) {
  uint16_t bg = sel ? (isAdj ? C_ADJ_BG : C_CARD_HI) : C_CARD;
  drawBox(4, ry, rw, rowH, bg, sel ? (isAdj ? C_AMBER : C_CYAN) : C_BORDER, sel);
  int ty = ry + (rowH - 7) / 2;
  char rbuf[24];
  tft.setTextSize(1);

  if (activeMode == 1 || activeMode == 3 || activeMode == 5) {
    Dh48Timer* t = getTimerByMode(activeMode);
    if (idx == 0) {
      tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg);
      tft.setCursor(9, ty); tft.print("AKTIF");
      drawSwitch(4 + rw - 21, ty, t->enabled);
    } else if (idx <= t->slotCount) {
      FlipFlopSlot& s = t->slots[idx - 1];
      bool isFull = slotIsFullDay(s);
      tft.setTextColor(s.enabled ? (sel ? ST77XX_WHITE : C_TEXT) : C_SUB, bg);
      tft.setCursor(8, ty);
      if (isFull) tft.print("24 JAM");
      else tft.printf("%02d:%02d-%02d:%02d", s.startMin / 60, s.startMin % 60, s.endMin / 60, s.endMin % 60);
      uint32_t offM = slotGetOffMs(s);
      bool narrow = (rw <= 120) && !isFull;
      if (!s.enabled) snprintf(rbuf, sizeof(rbuf), narrow ? "OFF" : "OFF>");
      else if (offM == 0) snprintf(rbuf, sizeof(rbuf), narrow ? "TERUS" : "TERUS>");
      else {
        char aB[10], bB[10], det[20];
        fmtCompactMs(slotGetOnMs(s), aB, sizeof(aB));
        fmtCompactMs(offM, bB, sizeof(bB));
        snprintf(det, sizeof(det), "%s/%s", aB, bB);
        if (narrow && strlen(det) > 5) {
          size_t k = 0;
          for (size_t j = 0; det[j] && k + 1 < sizeof(rbuf); j++) {
            if (det[j] != 'S') rbuf[k++] = det[j];
          }
          rbuf[k] = '\0';
        } else {
          snprintf(rbuf, sizeof(rbuf), narrow ? "%s" : "%s>", det);
        }
      }
      printRight(rbuf, 4 + rw - 4, ty, 1, s.enabled ? C_CYAN : C_SUB, bg);
    } else if (t->slotCount < MAX_SLOTS && idx == t->slotCount + 1) {
      tft.setTextColor(C_MINT, bg);
      tft.setCursor(9, ty); tft.print("+ TAMBAH SESI");
    } else {
      tft.setTextColor(sel ? ST77XX_WHITE : C_MUTED, bg);
      tft.setCursor(9, ty); tft.print("< KEMBALI");
    }
  } else {
    uint8_t list[8];
    uint8_t n = buildClimateMenu(list);
    uint8_t kind = (idx < n) ? list[idx] : MK_BACK;
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg);
    tft.setCursor(9, ty);
    if (kind == MK_TEMP_EN) { tft.print("SUHU"); drawSwitch(4 + rw - 21, ty, tempCh.enabled); }
    else if (kind == MK_TEMP_ON) { tft.print("SUHU ON"); snprintf(rbuf, sizeof(rbuf), "%.1fC", tempCh.onThreshold); printRight(rbuf, 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else if (kind == MK_TEMP_OFF) { tft.print("SUHU OFF"); snprintf(rbuf, sizeof(rbuf), "%.1fC", tempCh.offThreshold); printRight(rbuf, 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else if (kind == MK_HUM_EN) { tft.print("LEMBAB"); drawSwitch(4 + rw - 21, ty, humCh.enabled); }
    else if (kind == MK_HUM_ON) { tft.print("LEMBAB ON"); snprintf(rbuf, sizeof(rbuf), "%d%%", (int)lroundf(humCh.onThreshold)); printRight(rbuf, 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else if (kind == MK_HUM_OFF) { tft.print("LEMBAB OFF"); snprintf(rbuf, sizeof(rbuf), "%d%%", (int)lroundf(humCh.offThreshold)); printRight(rbuf, 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else if (kind == MK_COLD_EN) { tft.print("AKTIF"); drawSwitch(4 + rw - 21, ty, coldCh.enabled); }
    else if (kind == MK_COLD_ON) { tft.print("BATAS ON"); snprintf(rbuf, sizeof(rbuf), "%.1fC", coldCh.onThreshold); printRight(rbuf, 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else if (kind == MK_COLD_OFF) { tft.print("BATAS OFF"); snprintf(rbuf, sizeof(rbuf), "%.1fC", coldCh.offThreshold); printRight(rbuf, 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else if (kind == MK_COLD_OVR) { tft.print("OUTPUT"); printRight(coldCh.overrideMode == 0 ? "AUTO" : (coldCh.overrideMode == 1 ? "ON" : "OFF"), 4 + rw - 6, ty, 1, sel && isAdj ? C_AMBER : C_CYAN, bg); }
    else { tft.setTextColor(sel ? ST77XX_WHITE : C_MUTED, bg); tft.print("< KEMBALI"); }
  }
}

void drawSlotRow(uint8_t kind, const FlipFlopSlot& s, int ry, int rw, uint8_t rowH, bool sel, bool isEd, bool delConf) {
  bool isDel = (kind == SK_DELETE && sel && delConf);
  bool isVal = (kind >= SK_S_HR && kind <= SK_ON_VAL) || (kind == SK_OFF_UNIT || kind == SK_OFF_VAL);
  uint16_t bg = isDel ? C_DEL_BG : (sel ? (isEd && isVal ? C_ADJ_BG : C_CARD_HI) : C_CARD);
  uint16_t st = isDel ? C_RED : (sel ? (kind == SK_DELETE ? C_RED : (isEd && isVal ? C_AMBER : C_CYAN)) : C_BORDER);
  drawBox(4, ry, rw, rowH, bg, st, sel || isDel);
  int ty = ry + (rowH - 7) / 2;
  char vb[16];
  tft.setTextSize(1);
  tft.setCursor(9, ty);

  if (kind == SK_ENABLED) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("AKTIF");
    drawSwitch(4 + rw - 21, ty, s.enabled);
  } else if (kind == SK_USE_SCHED) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("PAKAI JAM");
    drawSwitch(4 + rw - 21, ty, s.useSchedule);
  } else if (kind == SK_USE_FF) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg); tft.print("JEDA MATI");
    drawSwitch(4 + rw - 21, ty, s.useFlipFlop);
  } else if (kind == SK_DELETE) {
    tft.setTextColor(isDel ? ST77XX_WHITE : C_RED, bg);
    tft.print(isDel ? "YAKIN HAPUS? OK" : "HAPUS JADWAL");
  } else if (kind == SK_BACK) {
    tft.setTextColor(sel ? ST77XX_WHITE : C_MUTED, bg);
    tft.print("< KEMBALI");
  } else {
    tft.setTextColor(sel ? ST77XX_WHITE : C_TEXT, bg);
    uint8_t onU = (s.onUnit <= 3) ? s.onUnit : inferUnitFromMs(slotGetOnMs(s));
    uint8_t offU = (s.offUnit <= 3) ? s.offUnit : (s.offMs > 0 ? inferUnitFromMs(s.offMs) : DU_S);
    if (kind == SK_S_HR) { tft.print("MULAI JAM"); snprintf(vb, sizeof(vb), "%02d", s.startMin / 60); }
    else if (kind == SK_S_MIN) { tft.print("MULAI MNT"); snprintf(vb, sizeof(vb), "%02d", s.startMin % 60); }
    else if (kind == SK_E_HR) { tft.print("AKHIR JAM"); snprintf(vb, sizeof(vb), "%02d", s.endMin / 60); }
    else if (kind == SK_E_MIN) { tft.print("AKHIR MNT"); snprintf(vb, sizeof(vb), "%02d", s.endMin % 60); }
    else if (kind == SK_ON_UNIT) { tft.print("SATUAN ON"); snprintf(vb, sizeof(vb), "%s", unitLcdLabel(onU)); }
    else if (kind == SK_ON_VAL) { tft.print("LAMA ON"); snprintf(vb, sizeof(vb), "%u %s", (unsigned)getUnitVal(slotGetOnMs(s), onU), unitLcdLabel(onU)); }
    else if (kind == SK_OFF_UNIT) { tft.print("SATUAN OFF"); snprintf(vb, sizeof(vb), "%s", unitLcdLabel(offU)); }
    else {
      uint32_t rawOff = (s.offMs > 0) ? s.offMs : ((uint32_t)unitMinVal(offU) * unitFactorMs(offU));
      tft.print("LAMA OFF");
      snprintf(vb, sizeof(vb), "%u %s", (unsigned)getUnitVal(rawOff, offU), unitLcdLabel(offU));
    }
    printRight(vb, 4 + rw - 6, ty, 1, sel && isEd ? C_AMBER : C_CYAN, bg);
  }
}

void drawActionPair(int w, int btnY, int btnH, bool cancelSel, bool saveSel) {
  int btnW = (w - 18) / 2;
  int lx = 6;
  int rx = 12 + btnW;
  int ty = btnY + (btnH - 7) / 2;
  uint16_t cBg = cancelSel ? C_CARD_HI : C_CARD;
  drawBox(lx, btnY, btnW, btnH, cBg, cancelSel ? C_CYAN : C_BORDER, cancelSel);
  printCenter("BATAL", lx + btnW / 2, ty, 1, cancelSel ? ST77XX_WHITE : C_MUTED, cBg);

  uint16_t sBg = saveSel ? C_SAVE_BG : C_CARD;
  drawBox(rx, btnY, btnW, btnH, sBg, saveSel ? C_MINT : C_BORDER, saveSel);
  printCenter("SIMPAN", rx + btnW / 2, ty, 1, saveSel ? ST77XX_WHITE : C_MINT, sBg);
}

void drawLcd(bool uiEvent) {
  DateTime now = getNowSafe();
  int w = tft.width();
  int h = tft.height();
  bool land = (w > h);
  bool full = (uiScreen != prevScreen || activeMode != prevMode || uiLevel != prevLevel || apMode != prevApMode);

  if (full) {
    tft.fillScreen(C_BG);
    prevSec = 255; prevDay = 255; prevRelayMask = 0xFF;
    prevCursor = -1; prevListStart = -1; prevViewAct = -1; prevMenuTotal = -1;
    prevHint = "";
    prevMSlotIdx = -2; prevMOvr = -1; prevMEn = -1; prevMBadge = -1; prevMBigKind = -1;
    prevMSubSec = false;
    prevMRem = 0xFFFFFFFFUL; prevMCyc = 0xFFFFFFFFUL;
    prevMBarPx = -1; prevMBarCol = 0; prevMSlotCnt = 255; prevMEnCnt = 255;
    prevTemp10 = -9999; prevHumI = -9999; prevCold10 = -9999;
    prevColdHistVer = 0xFFFFFFFFUL;
    prevDashClock = ""; prevDashDate = ""; prevDashCity = ""; prevDashWx = "";
    prevDashVal = ""; prevDashBadge = ""; prevDashIdx = -1; prevDashOn = false;
  }

  // 0. LAYAR UTAMA: JAM, TANGGAL, CUACA, STATUS RAINBOW BERGANTIAN, MENU
  if (uiScreen == 3) {
    drawDashboard(now, w, h, land, full);
    prevScreen = uiScreen;
    prevMode = activeMode;
    prevLevel = uiLevel;
    prevCursor = uiCursor;
    prevEditing = uiEditing;
    prevConfirmDel = confirmDelete;
    prevApMode = apMode;
    prevAutoRtc = autoRtcSync;
    return;
  }

  drawStatusBar(now, full);

  // 1. MENU ANDROID 3x2 / 2x3 + < BERANDA
  if (uiScreen == 0) {
    bool dots[6] = { relays[0], relays[1] || relays[2], relays[3], relays[4], relays[5], false };
    bool curMoved = (uiCursor != prevCursor);
    for (int i = 0; i < 6; i++) {
      if (full || (curMoved && (i == uiCursor || i == prevCursor)) || dots[i] != prevHomeDots[i]) {
        drawHomeTile(i, land, uiCursor == i, dots[i]);
        prevHomeDots[i] = dots[i];
      }
    }
    if (full || (curMoved && (uiCursor >= 6 || prevCursor >= 6))) {
      drawHomeBottomBtns(land, uiCursor);
    }
    if (land) {
      char hint[30];
      if (apMode) snprintf(hint, sizeof(hint), "AP: 192.168.4.1");
      else if (mqttClient.connected()) snprintf(hint, sizeof(hint), "EMQX OK %s", WiFi.localIP().toString().c_str());
      else if (WiFi.status() == WL_CONNECTED) snprintf(hint, sizeof(hint), "WIFI OK  SERVER OFF");
      else snprintf(hint, sizeof(hint), "PUTAR GESER  OK MASUK");
      drawHintIfChanged(hint, apMode ? C_CYAN : (mqttClient.connected() ? C_MINT : C_SUB), w, h, full);
    }
  }

  // 1b. KONEKSI WI-FI & SERVER EMQX (11 baris)
  else if (uiScreen == 4) {
    if (full || uiEvent || forceMenuRows) {
      const uint8_t total = 11;
      if (uiCursor < 0) uiCursor = 0;
      if (uiCursor >= (int8_t)total) uiCursor = (int8_t)total - 1;
      uint8_t vis = land ? 4 : 5;
      uint8_t rowH = land ? 20 : 21;
      uint8_t maxStart = total - vis;
      int start = constrain((int)uiCursor - (int)(vis / 2), 0, (int)maxStart);

      if (full) {
        tft.fillRect(0, 14, w, 12, C_HDR);
        tft.setTextSize(1);
        tft.setTextColor(ST77XX_WHITE, C_HDR);
        tft.setCursor(4, 17);
        tft.print("WIFI & SERVER");
      }
      if (full || uiCursor != prevCursor) {
        char cntBuf[10];
        snprintf(cntBuf, sizeof(cntBuf), "%d/%d", uiCursor + 1, total);
        tft.fillRect(w - 38, 15, 36, 10, C_HDR);
        printRight(cntBuf, w - 4, 17, 1, C_MUTED, C_HDR);
      }

      int rw = w - 12;
      bool redrawAll = (full || forceMenuRows || start != prevListStart);
      forceMenuRows = false;
      for (int i = 0; i < (int)vis; i++) {
        uint8_t idx = start + i;
        bool sel = ((int8_t)idx == uiCursor);
        bool wasSel = ((int8_t)idx == prevCursor);
        if (redrawAll || sel || wasSel) {
          drawNetRow(idx, 29 + i * (rowH + 1), rw, rowH, sel);
        }
      }
      int trackH = vis * (rowH + 1) - 2;
      if (redrawAll) {
        tft.fillRect(w - 6, 29, 4, trackH, C_BG);
        tft.fillRect(w - 5, 29, 2, trackH, C_BORDER);
        int th = max(12, (int)(vis * trackH / total));
        int ty = 29 + (int)((long)start * (trackH - th) / maxStart);
        tft.fillRect(w - 5, ty, 2, th, C_CYAN);
      }
      prevListStart = start;
      prevNetSig = buildNetStatusSig();
      const char* hTxt = (uiCursor == 9 && confirmApReset) ? "OK:BUKA AP PUTAR:BATAL"
        : ((uiCursor >= 8) ? "PUTAR:GESER  OK:JALAN" : "PUTAR:GESER  LIHAT INFO");
      drawHintIfChanged(hTxt, (uiCursor == 9 && confirmApReset) ? C_RED : C_SUB, w, h, full);
    }
  }

  // 2. EDITOR JAM & TANGGAL (0..5 field, 6=AUTO HP, 7=BATAL, 8=SIMPAN)
  else if (uiScreen == 2) {
    if (full || uiEvent) {
      int vals[6] = { clkHour, clkMin, clkSec, clkDay, clkMonth, clkYear };
      if (full) {
        tft.fillRect(0, 14, w, 12, C_HDR);
        tft.setTextSize(1);
        tft.setTextColor(ST77XX_WHITE, C_HDR);
        tft.setCursor(4, 17);
        tft.print("ATUR JAM & TGL");
      }
      if (full || uiEditing != prevEditing) {
        tft.fillRect(w - 38, 15, 36, 10, C_HDR);
        printRight(uiEditing ? "UBAH" : "PILIH", w - 4, 17, 1, uiEditing ? C_AMBER : C_CYAN, C_HDR);
      }

      int boxW = 30, boxH = land ? 20 : 22, colonW = 8;
      int tx0 = (w - (boxW * 3 + colonW * 2)) / 2;
      int ty = land ? 29 : 34;
      int tOff = land ? 3 : 4;
      char num[8];
      for (int i = 0; i < 3; i++) {
        int bx = tx0 + i * (boxW + colonW);
        if (full && i < 2) printCenter(":", bx + boxW + colonW / 2, ty + tOff, 2, C_SUB, C_BG);
        bool sel = (uiCursor == i);
        bool wasSel = (prevCursor == i);
        bool valOnly = (!full && sel && wasSel && uiEditing && prevEditing);
        if (!full && !sel && !wasSel) continue;
        uint16_t bg = sel ? (uiEditing ? C_ADJ_BG : C_CARD_HI) : C_TILE;
        if (!valOnly) drawBox(bx, ty, boxW, boxH, bg, sel ? (uiEditing ? C_AMBER : C_CYAN) : C_BORDER, sel);
        snprintf(num, sizeof(num), "%02d", vals[i]);
        printCenter(num, bx + boxW / 2, ty + tOff, 2, sel ? ST77XX_WHITE : C_TEXT, bg);
      }

      int bw[3] = { 24, 24, 36 };
      int slashW = 8;
      int dx0 = (w - (bw[0] + bw[1] + bw[2] + slashW * 2)) / 2;
      int dy = land ? 54 : 65;
      int dH = land ? 15 : 17;
      int dOff = (dH - 7) / 2;
      int cx = dx0;
      for (int i = 0; i < 3; i++) {
        int si = 3 + i;
        if (full && i < 2) printCenter("/", cx + bw[i] + slashW / 2, dy + dOff, 1, C_SUB, C_BG);
        bool sel = (uiCursor == si);
        bool wasSel = (prevCursor == si);
        bool valOnly = (!full && sel && wasSel && uiEditing && prevEditing);
        if (full || sel || wasSel) {
          uint16_t bg = sel ? (uiEditing ? C_ADJ_BG : C_CARD_HI) : C_TILE;
          if (!valOnly) drawBox(cx, dy, bw[i], dH, bg, sel ? (uiEditing ? C_AMBER : C_CYAN) : C_BORDER, sel);
          if (i < 2) snprintf(num, sizeof(num), "%02d", vals[si]);
          else snprintf(num, sizeof(num), "%04d", vals[si]);
          printCenter(num, cx + bw[i] / 2, dy + dOff, 1, sel ? ST77XX_WHITE : C_TEXT, bg);
        }
        cx += bw[i] + slashW;
      }

      if (full || uiCursor == 6 || prevCursor == 6 || autoRtcSync != prevAutoRtc) {
        int autoY = land ? 74 : 91;
        int autoH = land ? 15 : 17;
        bool autoSel = (uiCursor == 6);
        uint16_t abg = autoSel ? C_CARD_HI : C_CARD;
        drawBox(6, autoY, w - 12, autoH, abg, autoSel ? C_CYAN : C_BORDER, autoSel);
        int aty = autoY + (autoH - 7) / 2;
        tft.setTextSize(1);
        tft.setTextColor(autoSel ? ST77XX_WHITE : C_TEXT, abg);
        tft.setCursor(11, aty);
        tft.print("AUTO JAM HP");
        drawSwitch(w - 27, aty, autoRtcSync);
      }

      if (full || uiCursor >= 7 || prevCursor >= 7) {
        drawActionPair(w, land ? 94 : 117, land ? 15 : 17, uiCursor == 7, uiCursor == 8);
      }
      const char* hTxt = uiEditing ? "PUTAR -/+  OK:KUNCI"
        : (uiCursor == 6 ? "PUTAR:GESER OK:ON/OFF"
        : (uiCursor >= 7 ? "PUTAR:GESER  OK:KLIK" : "PUTAR:PILIH  OK:UBAH"));
      drawHintIfChanged(hTxt, C_SUB, w, h, full);
    }
  }

  // 3. LAYAR MODE 1..5
  else {
    static const char* mNames[6] = { "", "TIMER", "SUHU", "LAMPU", "DINGIN", "AIR" };
    if (full) {
      tft.fillRect(0, 14, w, 12, C_HDR);
      char hdr[20];
      if (uiLevel == 0) snprintf(hdr, sizeof(hdr), "M%d %s", activeMode, mNames[activeMode]);
      else if (uiLevel == 3) snprintf(hdr, sizeof(hdr), "SESI %d", editSlotIdx + 1);
      else snprintf(hdr, sizeof(hdr), "MENU %s", mNames[activeMode]);
      tft.setTextSize(1);
      tft.setTextColor(uiLevel == 0 ? ST77XX_WHITE : C_CYAN, C_HDR);
      tft.setCursor(4, 17);
      tft.print(hdr);
    }

    // 3a. Tampilan Utama Mode
    if (uiLevel == 0) {
      if (activeMode == 1 || activeMode == 3 || activeMode == 5) {
        Dh48Timer* t = getTimerByMode(activeMode);
        bool rOn = activeMode == 1 ? relays[0] : (activeMode == 3 ? relays[3] : relays[5]);
        bool hasSlot = (t->activeSlotIdx >= 0 && t->activeSlotIdx < t->slotCount);
        int8_t badgeId = rOn ? 0 : (!t->enabled ? 1 : (hasSlot ? 2 : 3));
        if (full || badgeId != prevMBadge) {
          prevMBadge = badgeId;
          uint16_t bCol = badgeId == 0 ? C_GREEN : (badgeId == 1 ? C_BORDER : (badgeId == 2 ? C_CARD : C_AMBER_DK));
          const char* bTxt = badgeId == 0 ? "ON" : (badgeId == 1 ? "NON" : (badgeId == 2 ? "OFF" : "WAIT"));
          tft.fillRect(w - 30, 15, 27, 10, bCol);
          printCenter(bTxt, w - 16, 17, 1, ST77XX_WHITE, bCol);
        }

        char line[28];
        if (full || t->activeSlotIdx != prevMSlotIdx || (int8_t)t->enabled != prevMEn) {
          if (!t->enabled) snprintf(line, sizeof(line), "STATUS: NONAKTIF");
          else if (hasSlot) {
            FlipFlopSlot& s = t->slots[t->activeSlotIdx];
            if (slotIsFullDay(s)) snprintf(line, sizeof(line), "SESI %d  24 JAM", t->activeSlotIdx + 1);
            else snprintf(line, sizeof(line), "SESI %d  %02d:%02d-%02d:%02d", t->activeSlotIdx + 1,
              s.startMin / 60, s.startMin % 60, s.endMin / 60, s.endMin % 60);
          } else {
            snprintf(line, sizeof(line), t->slotCount == 0 ? "BELUM ADA SESI" : "MENUNGGU JADWAL");
          }
          int sy = land ? 31 : 36;
          tft.fillRect(4, sy, w - 8, 9, C_BG);
          printCenter(line, w / 2, sy, 1, C_MUTED, C_BG);
        }

        bool rChg = (rOn != prevR1);
        uint32_t actOffMs = hasSlot ? slotGetOffMs(t->slots[t->activeSlotIdx]) : 0UL;
        int8_t bigKind = !t->enabled ? 0 : (t->overrideMode != 0 ? (t->overrideMode == 1 ? 1 : 2) : (!hasSlot ? 3 : (actOffMs == 0 ? 4 : 5)));
        bool subSec = (bigKind == 5) && slotIsSubSec(t->slots[t->activeSlotIdx]) && (t->remainingMs < 3600000UL);
        uint32_t remKey = 0;
        if (bigKind == 5) {
          remKey = subSec ? ((t->remainingMs + 99UL) / 100UL) : ((t->remainingMs + 999UL) / 1000UL);
        }
        if (full || bigKind != prevMBigKind || subSec != prevMSubSec || remKey != prevMRem || (bigKind == 5 && (t->activeSlotIdx != prevMSlotIdx || rChg || uiEvent))) {
          int bigY = land ? 44 : 54;
          if (full || bigKind != prevMBigKind || subSec != prevMSubSec) {
            tft.fillRect(4, bigY - 1, w - 8, 17, C_BG);
          }
          if (bigKind == 0) printCenter("NONAKTIF", w / 2, bigY + 3, 1, C_SUB, C_BG);
          else if (bigKind == 1) printCenter("PAKSA ON", w / 2, bigY, land ? 2 : 1, C_MINT, C_BG);
          else if (bigKind == 2) printCenter("PAKSA OFF", w / 2, bigY, land ? 2 : 1, C_RED, C_BG);
          else if (bigKind == 3) printCenter("SIAGA", w / 2, bigY, 2, C_AMBER, C_BG);
          else if (bigKind == 4) printCenter(land ? "NYALA TERUS" : "TERUS", w / 2, bigY + (land ? 3 : 0), land ? 1 : 2, C_MINT, C_BG);
          else if (subSec) {
            snprintf(line, sizeof(line), "%02lu:%02lu.%lu", remKey / 600UL, (remKey % 600UL) / 10UL, remKey % 10UL);
            printCenter(line, w / 2, bigY, 2, rOn ? C_MINT : ST77XX_WHITE, C_BG);
          } else {
            snprintf(line, sizeof(line), "%02lu:%02lu:%02lu", remKey / 3600UL, (remKey % 3600UL) / 60UL, remKey % 60UL);
            printCenter(line, w / 2, bigY, 2, rOn ? C_MINT : ST77XX_WHITE, C_BG);
          }
          prevMBigKind = bigKind;
          prevMSubSec = subSec;
          prevMRem = remKey;
        }

        int barY = land ? 65 : 80;
        int barW = w - 12;
        int16_t fillPx = 0;
        uint16_t barCol = C_EMERALD;
        if (hasSlot && t->enabled && t->overrideMode == 0) {
          FlipFlopSlot& s = t->slots[t->activeSlotIdx];
          if (actOffMs == 0) {
            fillPx = barW;
          } else {
            uint32_t tot = max((uint32_t)100, t->phaseOn ? slotGetOnMs(s) : actOffMs);
            float ratio = constrain((float)t->remainingMs / (float)tot, 0.0f, 1.0f);
            fillPx = (int16_t)(barW * ratio);
            barCol = rOn ? C_EMERALD : C_CYAN;
          }
        }
        if (full || fillPx != prevMBarPx || barCol != prevMBarCol) {
          if (fillPx > 0) tft.fillRect(6, barY, fillPx, 5, barCol);
          if (fillPx < barW) tft.fillRect(6 + fillPx, barY, barW - fillPx, 5, C_BORDER);
          prevMBarPx = fillPx;
          prevMBarCol = barCol;
        }

        if (full || t->activeSlotIdx != prevMSlotIdx || t->cycles != prevMCyc || t->slotCount != prevMSlotCnt) {
          int iy = land ? 75 : 94;
          tft.fillRect(4, iy, w - 8, 9, C_BG);
          if (hasSlot) {
            FlipFlopSlot& s = t->slots[t->activeSlotIdx];
            if (actOffMs == 0) {
              tft.setTextSize(1); tft.setTextColor(C_TEXT, C_BG);
              tft.setCursor(6, iy); tft.print("MODE: NYALA PENUH");
            } else {
              char aBuf[10], bBuf[10];
              fmtCompactMs(slotGetOnMs(s), aBuf, sizeof(aBuf));
              fmtCompactMs(actOffMs, bBuf, sizeof(bBuf));
              snprintf(line, sizeof(line), "ON:%s OFF:%s", aBuf, bBuf);
              tft.setTextSize(1); tft.setTextColor(C_TEXT, C_BG);
              tft.setCursor(6, iy); tft.print(line);
              snprintf(line, sizeof(line), "#%lu", t->cycles);
              printRight(line, w - 6, iy, 1, C_SUB, C_BG);
            }
          } else {
            snprintf(line, sizeof(line), "%d SESI TERSEDIA", t->slotCount);
            printCenter(line, w / 2, iy, 1, C_SUB, C_BG);
          }
          prevMCyc = t->cycles;
        }

        uint8_t enCnt = 0;
        for (uint8_t k = 0; k < t->slotCount; k++) if (t->slots[k].enabled) enCnt++;
        if (full || enCnt != prevMEnCnt || t->slotCount != prevMSlotCnt || rOn != (prevR1)) {
          int subY = land ? 87 : 108;
          snprintf(line, sizeof(line), "%d/%d SESI", enCnt, t->slotCount);
          tft.fillRect(4, subY, w - 8, 9, C_BG);
          tft.setTextSize(1); tft.setTextColor(C_SUB, C_BG);
          tft.setCursor(6, subY); tft.print(line);
          const char* ssrLbl = activeMode == 1 ? "SSR 1" : (activeMode == 3 ? "SSR 4" : "SSR 6");
          printRight(ssrLbl, w - 6, subY, 1, rOn ? C_MINT : C_SUB, C_BG);
          prevMEnCnt = enCnt;
          prevMSlotCnt = t->slotCount;
          prevR1 = rOn;
        }
        prevMSlotIdx = t->activeSlotIdx;
        prevMEn = t->enabled;
        prevMOvr = t->overrideMode;
      }
      else if (activeMode == 2) {
        char buf[16];
        int16_t t10 = (int16_t)lroundf(curTemp * 10.0f);
        int16_t hI = (int16_t)lroundf(curHum);
        bool tBox = (full || relays[1] != prevR1);
        bool hBox = (full || relays[2] != prevR2);
        if (land) {
          if (tBox) {
            drawBox(5, 30, 72, 69, C_CARD, relays[1] ? C_AMBER : C_BORDER);
            tft.setTextSize(1); tft.setTextColor(C_MUTED, C_CARD); tft.setCursor(10, 35); tft.print("SUHU");
            printRight("C", 70, 50, 1, C_AMBER, C_CARD);
            snprintf(buf, sizeof(buf), "%.0f/%.0f", tempCh.onThreshold, tempCh.offThreshold);
            tft.setTextColor(C_SUB, C_CARD); tft.setCursor(10, 71); tft.print(buf);
            tft.setTextColor(relays[1] ? C_MINT : C_SUB, C_CARD); tft.setCursor(10, 85);
            tft.print(!tempCh.enabled ? "MATI" : (relays[1] ? "SSR2 ON" : "SSR2 OFF"));
          }
          if (tBox || t10 != prevTemp10) {
            snprintf(buf, sizeof(buf), "%4.1f", curTemp);
            tft.setTextSize(2); tft.setTextColor(ST77XX_WHITE, C_CARD); tft.setCursor(10, 49); tft.print(buf);
          }
          if (hBox) {
            drawBox(83, 30, 72, 69, C_CARD, relays[2] ? C_CYAN : C_BORDER);
            tft.setTextSize(1); tft.setTextColor(C_MUTED, C_CARD); tft.setCursor(88, 35); tft.print("LEMBAB");
            printRight("%", 148, 50, 1, C_CYAN, C_CARD);
            snprintf(buf, sizeof(buf), "%.0f/%.0f", humCh.onThreshold, humCh.offThreshold);
            tft.setTextColor(C_SUB, C_CARD); tft.setCursor(88, 71); tft.print(buf);
            tft.setTextColor(relays[2] ? C_MINT : C_SUB, C_CARD); tft.setCursor(88, 85);
            tft.print(!humCh.enabled ? "MATI" : (relays[2] ? "SSR3 ON" : "SSR3 OFF"));
          }
          if (hBox || hI != prevHumI) {
            snprintf(buf, sizeof(buf), "%-3d", hI);
            tft.setTextSize(2); tft.setTextColor(ST77XX_WHITE, C_CARD); tft.setCursor(88, 49); tft.print(buf);
          }
        } else {
          if (tBox) {
            drawBox(6, 31, 116, 48, C_CARD, relays[1] ? C_AMBER : C_BORDER);
            tft.setTextSize(1); tft.setTextColor(C_MUTED, C_CARD); tft.setCursor(12, 36); tft.print("SUHU");
            printRight("C", 114, 52, 1, C_AMBER, C_CARD);
          }
          if (tBox || t10 != prevTemp10) {
            snprintf(buf, sizeof(buf), "%4.1f", curTemp);
            tft.setTextSize(2); tft.setTextColor(ST77XX_WHITE, C_CARD); tft.setCursor(12, 50); tft.print(buf);
          }
          if (hBox) {
            drawBox(6, 84, 116, 46, C_CARD, relays[2] ? C_CYAN : C_BORDER);
            tft.setTextSize(1); tft.setTextColor(C_MUTED, C_CARD); tft.setCursor(12, 89); tft.print("LEMBAB");
            printRight(relays[2] ? "ON" : "OFF", 114, 105, 1, relays[2] ? C_MINT : C_SUB, C_CARD);
          }
          if (hBox || hI != prevHumI) {
            snprintf(buf, sizeof(buf), "%-3d%%", hI);
            tft.setTextSize(2); tft.setTextColor(ST77XX_WHITE, C_CARD); tft.setCursor(12, 103); tft.print(buf);
          }
        }
        prevR1 = relays[1]; prevR2 = relays[2];
        prevTemp10 = t10; prevHumI = hI;
      }
      else {
        if (full || relays[4] != prevR4) {
          prevR4 = relays[4];
          tft.fillRect(w - 30, 15, 27, 10, relays[4] ? C_GREEN : C_CARD);
          printCenter(relays[4] ? "ON" : "OFF", w - 16, 17, 1, ST77XX_WHITE, relays[4] ? C_GREEN : C_CARD);
        }
        char buf[24];
        int16_t c10 = (int16_t)lroundf(curCold * 10.0f);
        int vy = land ? 33 : 44;
        if (full || c10 != prevCold10) {
          prevCold10 = c10;
          snprintf(buf, sizeof(buf), "%5.1f", curCold);
          printCenter(buf, w / 2 - 4, vy, 2, C_CYAN, C_BG);
        }
        if (full) {
          tft.setTextSize(1); tft.setTextColor(C_MUTED, C_BG);
          tft.setCursor(w / 2 + 28, vy + 2); tft.print("C");
          snprintf(buf, sizeof(buf), "ON:%.1f  OFF:%.1f", coldCh.onThreshold, coldCh.offThreshold);
          printCenter(buf, w / 2, land ? 53 : 68, 1, C_MUTED, C_BG);
        }
        if (full || coldHistVer != prevColdHistVer) {
          prevColdHistVer = coldHistVer;
          int spX = 8, spY = land ? 66 : 86, spW = w - 16, spH = land ? 32 : 42;
          tft.fillRect(spX, spY, spW, spH, C_BAR);
          tft.drawFastHLine(spX, spY + spH / 2, spW, C_BORDER);
          if (coldHistCount > 1) {
            for (uint8_t i = 0; i < coldHistCount; i++) {
              int px = spX + (int)((long)i * (spW - 3) / (coldHistCount - 1));
              float norm = constrain((coldHist[i] + 10.0f) / 50.0f, 0.0f, 1.0f);
              int py = spY + spH - 3 - (int)(norm * (spH - 5));
              tft.fillRect(px, py, 2, 2, C_CYAN);
            }
          }
        }
      }
      drawViewButtons(w, h, viewAction, full);
      drawRelayBar(w, h, full);
    }

    // 3b. Menu Daftar Android (hanya redraw saat full atau input pengguna)
    else if (uiLevel == 1 || uiLevel == 2) {
      if (full || uiEvent || forceMenuRows) {
        uint8_t total = getMenuCount();
        if (total > 0 && uiCursor >= (int8_t)total) uiCursor = (int8_t)total - 1;
        uint8_t vis = land ? 4 : 5;
        uint8_t rowH = land ? 20 : 21;
        uint8_t maxStart = total > vis ? total - vis : 0;
        int start = constrain((int)uiCursor - (int)(vis / 2), 0, (int)maxStart);
        bool isAdj = (uiLevel == 2);

        if (full || uiCursor != prevCursor || (int8_t)total != prevMenuTotal) {
          char cntBuf[8];
          snprintf(cntBuf, sizeof(cntBuf), "%d/%d", uiCursor + 1, total);
          tft.fillRect(w - 30, 15, 28, 10, C_HDR);
          printRight(cntBuf, w - 4, 17, 1, C_MUTED, C_HDR);
          prevMenuTotal = total;
        }

        int rw = total > vis ? w - 12 : w - 8;
        bool redrawAll = (full || forceMenuRows || start != prevListStart || uiLevel != prevLevel);
        forceMenuRows = false;
        int shown = min((int)vis, (int)total);
        for (int i = 0; i < shown; i++) {
          uint8_t idx = start + i;
          bool sel = ((int8_t)idx == uiCursor);
          bool wasSel = ((int8_t)idx == prevCursor);
          if (redrawAll || sel || wasSel) {
            drawMenuRow(idx, 29 + i * (rowH + 1), rw, rowH, sel, isAdj);
          }
        }
        if (redrawAll && total < vis) {
          int clearY = 29 + shown * (rowH + 1);
          tft.fillRect(0, clearY, w, (h - 12) - clearY, C_BG);
        }
        int trackH = vis * (rowH + 1) - 2;
        if (redrawAll && total > vis) {
          tft.fillRect(w - 6, 29, 4, trackH, C_BG);
          tft.fillRect(w - 5, 29, 2, trackH, C_BORDER);
          int th = max(12, (int)(vis * trackH / total));
          int ty = 29 + (int)((long)start * (trackH - th) / maxStart);
          tft.fillRect(w - 5, ty, 2, th, C_CYAN);
        } else if (redrawAll && total <= vis) {
          tft.fillRect(w - 3, 29, 3, trackH, C_BG);
        }
        prevListStart = start;
        drawHintIfChanged(isAdj ? "PUTAR -/+  OK:SIMPAN" : "PUTAR:GESER OK:PILIH", C_SUB, w, h, full);
      }
    }

    // 3c. Daftar Pengaturan Sesi Terpadu (gulir Android, ms + sakelar ON/OFF)
    else if (uiLevel == 3) {
      if (full || uiEvent || forceMenuRows) {
        Dh48Timer* t = getTimerByMode(activeMode);
        if (editSlotIdx < t->slotCount) {
          FlipFlopSlot& s = t->slots[editSlotIdx];
          uint8_t list[16];
          uint8_t total = buildSlotMenu(s, list);
          if (uiCursor >= (int8_t)total) uiCursor = (int8_t)total - 1;
          uint8_t vis = land ? 4 : 5;
          uint8_t rowH = land ? 20 : 21;
          uint8_t maxStart = total > vis ? total - vis : 0;
          int start = constrain((int)uiCursor - (int)(vis / 2), 0, (int)maxStart);

          if (full || uiCursor != prevCursor || (int8_t)total != prevMenuTotal || uiEditing != prevEditing) {
            tft.fillRect(w - 40, 15, 38, 10, C_HDR);
            if (uiEditing) {
              printRight("UBAH", w - 4, 17, 1, C_AMBER, C_HDR);
            } else {
              char cntBuf[10];
              snprintf(cntBuf, sizeof(cntBuf), "%d/%d", uiCursor + 1, total);
              printRight(cntBuf, w - 4, 17, 1, C_MUTED, C_HDR);
            }
            prevMenuTotal = total;
          }

          int rw = total > vis ? w - 12 : w - 8;
          bool redrawAll = (full || forceMenuRows || start != prevListStart);
          forceMenuRows = false;
          int shown = min((int)vis, (int)total);
          for (int i = 0; i < shown; i++) {
            uint8_t idx = start + i;
            bool sel = ((int8_t)idx == uiCursor);
            bool wasSel = ((int8_t)idx == prevCursor);
            bool delChg = (list[idx] == SK_DELETE && confirmDelete != prevConfirmDel);
            if (redrawAll || sel || wasSel || delChg) {
              drawSlotRow(list[idx], s, 29 + i * (rowH + 1), rw, rowH, sel, uiEditing, confirmDelete);
            }
          }
          if (redrawAll && total < vis) {
            int clearY = 29 + shown * (rowH + 1);
            tft.fillRect(0, clearY, w, (h - 12) - clearY, C_BG);
          }
          int trackH = vis * (rowH + 1) - 2;
          if (redrawAll && total > vis) {
            tft.fillRect(w - 6, 29, 4, trackH, C_BG);
            tft.fillRect(w - 5, 29, 2, trackH, C_BORDER);
            int th = max(12, (int)(vis * trackH / total));
            int ty = 29 + (int)((long)start * (trackH - th) / maxStart);
            tft.fillRect(w - 5, ty, 2, th, C_CYAN);
          }
          prevListStart = start;
          const char* hTxt = uiEditing ? "PUTAR -/+  OK:SIMPAN"
            : (confirmDelete ? "OK:HAPUS PUTAR:BATAL" : "PUTAR:GESER OK:PILIH");
          drawHintIfChanged(hTxt, confirmDelete ? C_RED : C_SUB, w, h, full);
        }
      }
    }
  }

  prevScreen = uiScreen;
  prevMode = activeMode;
  prevLevel = uiLevel;
  prevCursor = uiCursor;
  prevEditing = uiEditing;
  prevConfirmDel = confirmDelete;
  prevApMode = apMode;
  prevAutoRtc = autoRtcSync;
}

// -------------------- Handler Rotary Encoder --------------------
bool isEditingNumber() {
  if (uiScreen == 2) return uiEditing;
  if (uiScreen == 1 && uiLevel == 2) return true;
  if (uiScreen == 1 && uiLevel == 3) return uiEditing;
  return false;
}

void handleRotate(int dir, int accel) {
  int step = dir * (isEditingNumber() ? accel : 1);

  if (uiScreen == 3) {
    dashIdx = (uint8_t)wrapMod(dashIdx, dir, 5);
    lastDashSwapMs = millis();
  } else if (uiScreen == 0) {
    uiCursor = (int8_t)wrapMod(uiCursor, dir, 8);
  } else if (uiScreen == 4) {
    uiCursor = (int8_t)wrapMod(uiCursor, dir, 11);
    confirmApReset = false;
  } else if (uiScreen == 2) {
    if (!uiEditing) {
      uiCursor = (int8_t)wrapMod(uiCursor, dir, 9);
    } else if (uiCursor == 0) { clkHour = (uint8_t)wrapMod(clkHour, step, 24); clkTouched = true; }
    else if (uiCursor == 1) { clkMin = (uint8_t)wrapMod(clkMin, step, 60); clkTouched = true; }
    else if (uiCursor == 2) { clkSec = (uint8_t)wrapMod(clkSec, step, 60); clkTouched = true; }
    else if (uiCursor == 3) {
      uint8_t dm = daysInMonth(clkYear, clkMonth);
      clkDay = (uint8_t)(wrapMod(clkDay - 1, step, dm) + 1);
      clkTouched = true;
    } else if (uiCursor == 4) {
      clkMonth = (uint8_t)(wrapMod(clkMonth - 1, dir, 12) + 1);
      clkDay = min(clkDay, daysInMonth(clkYear, clkMonth));
      clkTouched = true;
    } else if (uiCursor == 5) {
      clkYear = (uint16_t)constrain((int)clkYear + dir, 2024, 2040);
      clkDay = min(clkDay, daysInMonth(clkYear, clkMonth));
      clkTouched = true;
    }
  } else if (uiLevel == 0) {
    viewAction = (dir > 0) ? 1 : 0;
  } else if (uiLevel == 1) {
    uint8_t n = getMenuCount();
    uiCursor = (int8_t)wrapMod(uiCursor, dir, n);
  } else if (uiLevel == 2) {
    uint8_t list[8];
    uint8_t n = buildClimateMenu(list);
    uint8_t kind = (uiCursor >= 0 && uiCursor < (int8_t)n) ? list[uiCursor] : MK_BACK;
    float cStep = dir * (accel >= 5 ? 2.0f : (accel >= 3 ? 1.0f : 0.5f));
    float hStep = dir * (accel >= 5 ? 5.0f : (accel >= 3 ? 2.0f : 1.0f));
    if (kind == MK_TEMP_ON) tempCh.onThreshold = constrain(tempCh.onThreshold + cStep, 0.0f, 60.0f);
    else if (kind == MK_TEMP_OFF) tempCh.offThreshold = constrain(tempCh.offThreshold + cStep, 0.0f, 60.0f);
    else if (kind == MK_HUM_ON) humCh.onThreshold = constrain(humCh.onThreshold + hStep, 10.0f, 95.0f);
    else if (kind == MK_HUM_OFF) humCh.offThreshold = constrain(humCh.offThreshold + hStep, 10.0f, 95.0f);
    else if (kind == MK_COLD_ON) coldCh.onThreshold = constrain(coldCh.onThreshold + cStep, -20.0f, 50.0f);
    else if (kind == MK_COLD_OFF) coldCh.offThreshold = constrain(coldCh.offThreshold + cStep, -20.0f, 50.0f);
    else if (kind == MK_COLD_OVR) coldCh.overrideMode = (uint8_t)wrapMod(coldCh.overrideMode, dir, 3);
    markConfigDirty();
  } else if (uiLevel == 3) {
    Dh48Timer* t = getTimerByMode(activeMode);
    if (editSlotIdx >= t->slotCount) return;
    FlipFlopSlot& s = t->slots[editSlotIdx];
    uint8_t list[16];
    uint8_t total = buildSlotMenu(s, list);
    if (!uiEditing) {
      uiCursor = (int8_t)wrapMod(uiCursor, dir, total);
      confirmDelete = false;
    } else {
      uint8_t kind = (uiCursor >= 0 && uiCursor < (int8_t)total) ? list[uiCursor] : SK_BACK;
      if (kind == SK_S_HR) s.startMin = wrapMod(s.startMin / 60, dir * min(accel, 3), 24) * 60 + (s.startMin % 60);
      else if (kind == SK_S_MIN) s.startMin = (s.startMin / 60) * 60 + wrapMod(s.startMin % 60, step, 60);
      else if (kind == SK_E_HR) s.endMin = wrapMod(s.endMin / 60, dir * min(accel, 3), 24) * 60 + (s.endMin % 60);
      else if (kind == SK_E_MIN) s.endMin = (s.endMin / 60) * 60 + wrapMod(s.endMin % 60, step, 60);
      else if (kind == SK_ON_UNIT) {
        uint8_t curU = (s.onUnit <= 3) ? s.onUnit : inferUnitFromMs(slotGetOnMs(s));
        uint8_t nextU = (uint8_t)wrapMod(curU, dir, 4);
        uint32_t nextMs = convertUnitMs(slotGetOnMs(s), curU, nextU);
        s.onUnit = nextU;
        s.onMs = (nextMs < 100U) ? 100U : nextMs;
      } else if (kind == SK_ON_VAL) {
        uint8_t u = (s.onUnit <= 3) ? s.onUnit : inferUnitFromMs(slotGetOnMs(s));
        int curV = (int)getUnitVal(slotGetOnMs(s), u);
        int delta = (u == DU_MS) ? dir * (accel >= 5 ? 500 : (accel >= 3 ? 200 : 100))
                  : (u == DU_H ? dir : dir * accel);
        int nextV = constrain(curV + delta, (int)unitMinVal(u), (int)unitMaxVal(u));
        uint32_t nextMs = unitValToMs((uint16_t)nextV, u);
        s.onUnit = u;
        s.onMs = (nextMs < 100U) ? 100U : nextMs;
      } else if (kind == SK_OFF_UNIT) {
        uint8_t curU = (s.offUnit <= 3) ? s.offUnit : (s.offMs > 0 ? inferUnitFromMs(s.offMs) : DU_S);
        uint8_t nextU = (uint8_t)wrapMod(curU, dir, 4);
        uint32_t rawOff = (s.offMs > 0) ? s.offMs : ((uint32_t)unitMinVal(curU) * unitFactorMs(curU));
        s.offUnit = nextU;
        s.offMs = convertUnitMs(rawOff, curU, nextU);
      } else if (kind == SK_OFF_VAL) {
        uint8_t u = (s.offUnit <= 3) ? s.offUnit : (s.offMs > 0 ? inferUnitFromMs(s.offMs) : DU_S);
        uint32_t rawOff = (s.offMs > 0) ? s.offMs : ((uint32_t)unitMinVal(u) * unitFactorMs(u));
        int curV = (int)getUnitVal(rawOff, u);
        int delta = (u == DU_MS) ? dir * (accel >= 5 ? 500 : (accel >= 3 ? 200 : 100))
                  : (u == DU_H ? dir : dir * accel);
        int nextV = constrain(curV + delta, (int)unitMinVal(u), (int)unitMaxVal(u));
        s.offUnit = u;
        s.offMs = unitValToMs((uint16_t)nextV, u);
      }
      t->activeSlotIdx = -1;
      markConfigDirty();
    }
  }
  needRedraw = true;
}

void handleClick() {
  if (uiScreen == 3) {
    uiScreen = 0;
    uiCursor = 0;
  } else if (uiScreen == 0) {
    if (uiCursor < 5) {
      activeMode = uiCursor + 1;
      uiScreen = 1;
      uiLevel = 0;
      viewAction = 1;
    } else if (uiCursor == 5) {
      DateTime now = getNowSafe();
      clkYear = now.year(); clkMonth = now.month(); clkDay = now.day();
      clkHour = now.hour(); clkMin = now.minute(); clkSec = now.second();
      clkBackupEpoch = now.unixtime();
      clkTouched = false;
      uiCursor = 0;
      uiEditing = false;
      uiScreen = 2;
    } else if (uiCursor == 6) {
      uiScreen = 3;
      lastDashSwapMs = millis();
    } else {
      uiScreen = 4;
      uiCursor = 0;
      confirmApReset = false;
    }
  } else if (uiScreen == 4) {
    if (uiCursor == 8) {
      confirmApReset = false;
      drawHintIfChanged("MENYAMBUNG ULANG...", C_AMBER, tft.width(), tft.height(), true);
      if (!apMode && savedSsid.length() > 0 && WiFi.status() != WL_CONNECTED) {
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.begin(savedSsid.c_str(), savedPass.c_str());
      }
#if USE_MQTT
      mqttClient.disconnect();
      setupMqttClient();
      lastMqttAttemptMs = 0;
      forceMqttReconnect = true;
#endif
      forceMenuRows = true;
    } else if (uiCursor == 9) {
      if (!confirmApReset) {
        confirmApReset = true;
        forceMenuRows = true;
      } else {
        confirmApReset = false;
        saveWifiCreds("", "");
        showBootInfo("SETUP AP AKTIF", "Restart ke mode AP...", "DesktopPintar-Setup", "192.168.4.1", C_AMBER);
        delay(600);
        ESP.restart();
      }
    } else if (uiCursor == 10) {
      confirmApReset = false;
      uiScreen = 0;
      uiCursor = 7;
    }
  } else if (uiScreen == 2) {
    if (uiCursor <= 5) {
      bool wasEditing = uiEditing;
      uiEditing = !uiEditing;
      if (wasEditing && clkTouched) {
        DateTime dt(clkYear, clkMonth, clkDay, clkHour, clkMin, clkSec);
        if (rtcOk) rtc.adjust(dt);
        saveRtcFallback(dt.unixtime());
      }
    } else if (uiCursor == 6) {
      autoRtcSync = !autoRtcSync;
      saveConfig();
    } else if (uiCursor == 7) {
      if (clkTouched && clkBackupEpoch >= 1704067200UL) {
        DateTime orig(clkBackupEpoch);
        if (rtcOk) rtc.adjust(orig);
        saveRtcFallback(orig.unixtime());
      }
      uiEditing = false;
      uiScreen = 0;
      uiCursor = 5;
    } else {
      if (clkTouched) {
        DateTime dt(clkYear, clkMonth, clkDay, clkHour, clkMin, clkSec);
        if (rtcOk) rtc.adjust(dt);
        saveRtcFallback(dt.unixtime());
        autoRtcSync = false;
        saveConfig();
      }
      uiEditing = false;
      uiScreen = 0;
      uiCursor = 5;
    }
  } else if (uiLevel == 0) {
    if (viewAction == 0) {
      uiScreen = 0;
      uiCursor = activeMode - 1;
    } else {
      uiLevel = 1;
      uiCursor = 0;
    }
  } else if (uiLevel == 1) {
    if (activeMode == 1 || activeMode == 3 || activeMode == 5) {
      Dh48Timer* t = getTimerByMode(activeMode);
      if (uiCursor == 0) {
        t->enabled = !t->enabled;
        markConfigDirty();
      } else if (uiCursor <= t->slotCount) {
        editSlotIdx = uiCursor - 1;
        confirmDelete = false;
        uiEditing = false;
        uiCursor = 0;
        uiLevel = 3;
      } else if (t->slotCount < MAX_SLOTS && uiCursor == t->slotCount + 1) {
        editSlotIdx = t->slotCount;
        t->slots[editSlotIdx] = { true, true, true, 420, 480, 10000UL, 20000UL, DU_S, DU_S };
        t->slotCount++;
        saveConfig();
        confirmDelete = false;
        uiEditing = false;
        uiCursor = 0;
        uiLevel = 3;
      } else {
        uiLevel = 0;
        viewAction = 1;
      }
    } else {
      uint8_t list[8];
      uint8_t n = buildClimateMenu(list);
      uint8_t kind = (uiCursor >= 0 && uiCursor < (int8_t)n) ? list[uiCursor] : MK_BACK;
      if (kind == MK_TEMP_EN) { tempCh.enabled = !tempCh.enabled; forceMenuRows = true; markConfigDirty(); }
      else if (kind == MK_HUM_EN) { humCh.enabled = !humCh.enabled; forceMenuRows = true; markConfigDirty(); }
      else if (kind == MK_COLD_EN) { coldCh.enabled = !coldCh.enabled; forceMenuRows = true; markConfigDirty(); }
      else if (kind == MK_BACK) { uiLevel = 0; viewAction = 1; }
      else { uiLevel = 2; }
    }
  } else if (uiLevel == 2) {
    saveConfig();
    uiLevel = 1;
  } else if (uiLevel == 3) {
    Dh48Timer* t = getTimerByMode(activeMode);
    if (editSlotIdx >= t->slotCount) {
      uiLevel = 1;
      uiCursor = 0;
      needRedraw = true;
      return;
    }
    if (uiEditing) {
      uiEditing = false;
      markConfigDirty();
      needRedraw = true;
      return;
    }
    FlipFlopSlot& s = t->slots[editSlotIdx];
    uint8_t list[16];
    uint8_t total = buildSlotMenu(s, list);
    uint8_t kind = (uiCursor >= 0 && uiCursor < (int8_t)total) ? list[uiCursor] : SK_BACK;
    if (kind == SK_ENABLED) {
      s.enabled = !s.enabled;
      t->activeSlotIdx = -1;
      markConfigDirty();
    } else if (kind == SK_USE_SCHED) {
      s.useSchedule = !s.useSchedule;
      if (s.useSchedule && s.startMin == s.endMin) { s.startMin = 420; s.endMin = 480; }
      t->activeSlotIdx = -1;
      forceMenuRows = true;
      markConfigDirty();
    } else if (kind == SK_USE_FF) {
      s.useFlipFlop = !s.useFlipFlop;
      if (s.useFlipFlop && s.offMs == 0) {
        s.offMs = (s.onMs < 1000U) ? s.onMs : 5000UL;
        s.offUnit = (s.onMs < 1000U) ? s.onUnit : DU_S;
      }
      t->activeSlotIdx = -1;
      forceMenuRows = true;
      markConfigDirty();
    } else if (kind == SK_DELETE) {
      if (!confirmDelete) {
        confirmDelete = true;
      } else {
        for (uint8_t i = editSlotIdx; i + 1 < t->slotCount; i++) {
          t->slots[i] = t->slots[i + 1];
        }
        t->slotCount--;
        t->activeSlotIdx = -1;
        saveConfig();
        confirmDelete = false;
        uiLevel = 1;
        uiCursor = (int8_t)min((int)editSlotIdx + 1, (int)getMenuCount() - 1);
        forceMenuRows = true;
      }
    } else if (kind == SK_BACK) {
      confirmDelete = false;
      uiLevel = 1;
      uiCursor = editSlotIdx + 1;
      forceMenuRows = true;
    } else {
      uiEditing = true;
      confirmDelete = false;
    }
  }
  needRedraw = true;
}

void pollEncoder() {
  int16_t raw = 0;
  portENTER_CRITICAL(&encMux);
  if (encAccum >= ENC_STEPS_PER_CLICK || encAccum <= -ENC_STEPS_PER_CLICK) {
    raw = encAccum / ENC_STEPS_PER_CLICK;
    encAccum -= raw * ENC_STEPS_PER_CLICK;
  }
  portEXIT_CRITICAL(&encMux);

  unsigned long nowMs = millis();
  if (raw != 0) {
    lastUiInputMs = nowMs;
    int dir = raw > 0 ? 1 : -1;
    int clicks = abs(raw);
    unsigned long dt = nowMs - lastStepMs;
    lastStepMs = nowMs;
    int accel = (dt < 45 || clicks >= 3) ? 5 : ((dt < 100 || clicks == 2) ? 3 : 1);
    for (int i = 0; i < clicks; i++) {
      handleRotate(dir, accel);
    }
  }

  bool isrTrig = btnPendingPress;
  if (isrTrig) btnPendingPress = false;
  bool pressed = (digitalRead(ENC_SW) == LOW);
  if ((isrTrig || (pressed && !btnLatched)) && (nowMs - btnLastChangeMs >= 25)) {
    btnLatched = pressed;
    btnLastChangeMs = nowMs;
    lastUiInputMs = nowMs;
    handleClick();
  } else if (!pressed && btnLatched && (nowMs - btnLastChangeMs >= 25)) {
    btnLatched = false;
    btnLastChangeMs = nowMs;
  }
}

// -------------------- WebServer & REST API --------------------
void sendCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type, X-Device-Token");
}

bool checkAuth() {
  if (strlen(DEVICE_TOKEN) == 0) return true;
  if (server.hasHeader("X-Device-Token") && server.header("X-Device-Token") == DEVICE_TOKEN) return true;
  sendCors();
  server.send(401, "application/json", "{\"error\":\"Unauthorized\"}");
  return false;
}

void parseTimerJson(JsonObject obj, Dh48Timer& t) {
  if (obj.isNull()) return;
  if (obj["enabled"].is<bool>()) t.enabled = obj["enabled"];
  if (obj["override"].is<const char*>()) {
    String ov = obj["override"].as<String>();
    t.overrideMode = (ov == "on") ? 1 : (ov == "off" ? 2 : 0);
  }
  if (obj["slots"].is<JsonArray>()) {
    JsonArray arr = obj["slots"].as<JsonArray>();
    uint8_t idx = 0;
    for (JsonObject sObj : arr) {
      if (idx >= MAX_SLOTS) break;
      t.slots[idx].enabled = sObj["enabled"] | true;
      t.slots[idx].startMin = (uint16_t)(sObj["startMin"] | 0) % 1440;
      t.slots[idx].endMin = (uint16_t)(sObj["endMin"] | 0) % 1440;
      if (sObj["useSchedule"].is<bool>()) t.slots[idx].useSchedule = sObj["useSchedule"];
      else t.slots[idx].useSchedule = (t.slots[idx].startMin != t.slots[idx].endMin);
      uint32_t onM = !sObj["onMs"].isNull()
        ? (uint32_t)sObj["onMs"].as<unsigned long>()
        : (uint32_t)(sObj["onSec"] | 10) * 1000UL;
      uint32_t offM = !sObj["offMs"].isNull()
        ? (uint32_t)sObj["offMs"].as<unsigned long>()
        : (uint32_t)(sObj["offSec"] | 0) * 1000UL;
      if (onM > MAX_DUR_MS) onM = MAX_DUR_MS;
      if (offM > MAX_DUR_MS) offM = MAX_DUR_MS;
      uint32_t safeOnM = (onM < 100U) ? 100U : onM;
      t.slots[idx].onMs = safeOnM;
      t.slots[idx].offMs = offM;
      t.slots[idx].onUnit = parseUnitStr(sObj["onUnit"].is<const char*>() ? sObj["onUnit"].as<const char*>() : nullptr, safeOnM);
      t.slots[idx].offUnit = parseUnitStr(sObj["offUnit"].is<const char*>() ? sObj["offUnit"].as<const char*>() : nullptr, offM > 0 ? offM : 1000U);
      if (sObj["useFlipFlop"].is<bool>()) t.slots[idx].useFlipFlop = sObj["useFlipFlop"];
      else t.slots[idx].useFlipFlop = (offM > 0);
      idx++;
    }
    t.slotCount = idx;
    t.activeSlotIdx = -1;
  }
}

void fillTimerJson(JsonObject dst, const Dh48Timer& t) {
  dst["enabled"] = t.enabled;
  dst["override"] = t.overrideMode == 1 ? "on" : (t.overrideMode == 2 ? "off" : "auto");
  JsonArray arr = dst["slots"].to<JsonArray>();
  uint8_t cnt = min((uint8_t)MAX_SLOTS, t.slotCount);
  for (uint8_t i = 0; i < cnt; i++) {
    const FlipFlopSlot& s = t.slots[i];
    JsonObject o = arr.add<JsonObject>();
    o["enabled"] = s.enabled;
    o["useSchedule"] = s.useSchedule;
    o["useFlipFlop"] = s.useFlipFlop;
    o["startMin"] = s.startMin;
    o["endMin"] = s.endMin;
    o["onMs"] = s.onMs;
    o["offMs"] = s.offMs;
    o["onUnit"] = unitCodeStr(s.onUnit);
    o["offUnit"] = unitCodeStr(s.offUnit);
  }
}

String buildConfigJson() {
  JsonDocument doc;
  fillTimerJson(doc["main"].to<JsonObject>(), mainTimer);
  fillTimerJson(doc["lamp"].to<JsonObject>(), lampTimer);
  fillTimerJson(doc["water"].to<JsonObject>(), waterTimer);
  auto fillClim = [](JsonObject o, const ClimateChannel& c) {
    o["enabled"] = c.enabled;
    o["on"] = round(c.onThreshold * 10) / 10.0;
    o["off"] = round(c.offThreshold * 10) / 10.0;
    o["override"] = c.overrideMode == 1 ? "on" : (c.overrideMode == 2 ? "off" : "auto");
  };
  fillClim(doc["temp"].to<JsonObject>(), tempCh);
  fillClim(doc["humidity"].to<JsonObject>(), humCh);
  fillClim(doc["cold"].to<JsonObject>(), coldCh);
  doc["autoRtc"] = autoRtcSync;
  String out;
  serializeJson(doc, out);
  return out;
}

void fillTimerRtJson(JsonObject dst, const Dh48Timer& t, bool rOn) {
  bool hasSlot = (t.activeSlotIdx >= 0 && t.activeSlotIdx < t.slotCount);
  uint32_t onM = hasSlot ? slotGetOnMs(t.slots[t.activeSlotIdx]) : 0U;
  uint32_t offM = hasSlot ? slotGetOffMs(t.slots[t.activeSlotIdx]) : 0U;
  const char* st = !t.enabled ? "off"
    : (t.overrideMode == 1 ? "fon"
    : (t.overrideMode == 2 ? "foff"
    : (!hasSlot ? "wait"
    : (offM == 0 ? "steady" : (t.phaseOn ? "on" : "pause")))));
  dst["on"] = rOn;
  dst["st"] = st;
  dst["en"] = t.enabled;
  dst["ov"] = t.overrideMode == 1 ? "on" : (t.overrideMode == 2 ? "off" : "auto");
  dst["rem"] = t.remainingMs;
  dst["onMs"] = onM;
  dst["offMs"] = offM;
  dst["sub"] = hasSlot && slotIsSubSec(t.slots[t.activeSlotIdx]);
  dst["cyc"] = t.cycles;
  dst["idx"] = hasSlot ? t.activeSlotIdx : -1;
}

String buildStatusJson() {
  DateTime now = getNowSafe();
  JsonDocument doc;
  char tBuf[12], dBuf[16];
  snprintf(tBuf, sizeof(tBuf), "%02d:%02d:%02d", now.hour(), now.minute(), now.second());
  snprintf(dBuf, sizeof(dBuf), "%04d-%02d-%02d", now.year(), now.month(), now.day());
  doc["rtc"] = tBuf;
  doc["date"] = dBuf;
  doc["epoch"] = now.unixtime();
  doc["rtcOk"] = rtcOk;
  doc["autoRtc"] = autoRtcSync;
  doc["ip"] = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  doc["temp"] = round(curTemp * 10) / 10.0;
  doc["hum"] = round(curHum);
  doc["cold"] = round(curCold * 10) / 10.0;
  JsonObject r = doc["relays"].to<JsonObject>();
  r["timer"] = relays[0];
  r["temp"] = relays[1];
  r["humidity"] = relays[2];
  r["lamp"] = relays[3];
  r["cold"] = relays[4];
  r["water"] = relays[5];
  JsonObject rt = doc["rt"].to<JsonObject>();
  fillTimerRtJson(rt["m1"].to<JsonObject>(), mainTimer, relays[0]);
  fillTimerRtJson(rt["m3"].to<JsonObject>(), lampTimer, relays[3]);
  fillTimerRtJson(rt["m5"].to<JsonObject>(), waterTimer, relays[5]);
  JsonObject wx = doc["wx"].to<JsonObject>();
  wx["ok"] = wxValid;
  wx["city"] = wxCity;
  wx["lat"] = round(wxLat * 10000.0) / 10000.0;
  wx["lon"] = round(wxLon * 10000.0) / 10000.0;
  wx["auto"] = wxAuto;
  wx["temp"] = round(wxTemp * 10.0) / 10.0;
  wx["hum"] = wxHum;
  wx["code"] = wxCode;
  wx["day"] = wxIsDay;
  String out;
  serializeJson(doc, out);
  return out;
}

bool applyConfigJson(const String& body) {
  JsonDocument doc;
  if (deserializeJson(doc, body)) return false;
  parseTimerJson(doc["main"].as<JsonObject>(), mainTimer);
  parseTimerJson(doc["lamp"].as<JsonObject>(), lampTimer);
  parseTimerJson(doc["water"].as<JsonObject>(), waterTimer);

  auto parseClim = [](JsonObject o, ClimateChannel& c) {
    if (o.isNull()) return;
    if (o["enabled"].is<bool>()) c.enabled = o["enabled"];
    if (o["on"].is<float>()) c.onThreshold = o["on"];
    if (o["off"].is<float>()) c.offThreshold = o["off"];
    if (o["override"].is<const char*>()) {
      String ov = o["override"].as<String>();
      c.overrideMode = (ov == "on") ? 1 : (ov == "off" ? 2 : 0);
    }
  };
  parseClim(doc["temp"].as<JsonObject>(), tempCh);
  parseClim(doc["humidity"].as<JsonObject>(), humCh);
  parseClim(doc["cold"].as<JsonObject>(), coldCh);
  if (doc["autoRtc"].is<bool>()) autoRtcSync = doc["autoRtc"];

  saveConfig();
  forceMenuRows = true;
  needRedraw = true;
  return true;
}

bool applyRtcObject(JsonObject doc) {
  if (doc.isNull()) return false;
  bool changed = false;
  if (doc["year"].is<int>()) {
    int y = constrain((int)(doc["year"] | 2026), 2024, 2040);
    int mo = constrain((int)(doc["month"] | 1), 1, 12);
    int d = constrain((int)(doc["day"] | 1), 1, (int)daysInMonth((uint16_t)y, (uint8_t)mo));
    int h = constrain((int)(doc["hour"] | 0), 0, 23);
    int mi = constrain((int)(doc["minute"] | 0), 0, 59);
    int s = constrain((int)(doc["second"] | 0), 0, 59);
    DateTime dt(y, mo, d, h, mi, s);
    if (rtcOk) rtc.adjust(dt);
    saveRtcFallback(dt.unixtime());
    changed = true;
  }
  else if (doc["epoch"].is<unsigned long>() || doc["epoch"].is<long>()) {
    uint32_t ep = doc["epoch"].as<uint32_t>();
    if (ep >= 1704067200UL) {
      DateTime dt(ep);
      if (rtcOk) rtc.adjust(dt);
      saveRtcFallback(dt.unixtime());
      changed = true;
    }
  }
  if (doc["autoRtc"].is<bool>()) {
    autoRtcSync = doc["autoRtc"];
    saveConfig();
    changed = true;
  }
  if (changed) needRedraw = true;
  return changed;
}

bool applyRtcJson(const String& body) {
  JsonDocument doc;
  if (deserializeJson(doc, body)) return false;
  return applyRtcObject(doc.as<JsonObject>());
}

void handleStatus() {
  if (!checkAuth()) return;
  sendCors();
  server.send(200, "application/json", buildStatusJson());
}

void handleConfigGet() {
  if (!checkAuth()) return;
  sendCors();
  server.send(200, "application/json", buildConfigJson());
}

void handleConfig() {
  if (!checkAuth()) return;
  sendCors();
  if (!applyConfigJson(server.arg("plain"))) {
    server.send(400, "application/json", "{\"error\":\"JSON tidak valid\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleRtcSet() {
  if (!checkAuth()) return;
  sendCors();
  if (!applyRtcJson(server.arg("plain"))) {
    server.send(400, "application/json", "{\"error\":\"JSON tidak valid\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

bool applyWeatherObject(JsonObject doc) {
  if (doc.isNull()) return false;
  bool changed = false;
  bool wantFetch = false;
  if (doc["auto"].is<bool>() && doc["auto"].as<bool>() && !doc["lat"].is<float>() && !doc["lon"].is<float>()) {
    wxAuto = true;
    wxHasLoc = false;
    wxCity = "";
    wxLat = 0.0f;
    wxLon = 0.0f;
    wxFetchedOnce = false;
    saveWeatherLoc();
    changed = true;
    wantFetch = true;
  } else if (doc["lat"].is<float>() && doc["lon"].is<float>()) {
    float la = doc["lat"].as<float>();
    float lo = doc["lon"].as<float>();
    if (isfinite(la) && isfinite(lo) && la >= -90.0f && la <= 90.0f && lo >= -180.0f && lo <= 180.0f) {
      wxLat = la;
      wxLon = lo;
      wxHasLoc = (la != 0.0f || lo != 0.0f);
      if (doc["city"].is<const char*>()) {
        wxCity = sanitizeCityAscii(String(doc["city"].as<const char*>()));
      }
      if (doc["auto"].is<bool>()) wxAuto = doc["auto"].as<bool>();
      saveWeatherLoc();
      changed = true;
      wantFetch = true;
    }
  }
  if (doc["temp"].is<float>() && doc["code"].is<int>()) {
    wxTemp = doc["temp"].as<float>();
    wxHum = (uint8_t)constrain((int)lroundf(doc["hum"] | 0.0f), 0, 100);
    wxCode = (uint8_t)constrain((int)(doc["code"] | 0), 0, 99);
    wxIsDay = doc["isDay"].is<bool>() ? doc["isDay"].as<bool>() : true;
    wxValid = true;
    wxLastOk = true;
    wxFetchedOnce = true;
    lastWxMs = millis();
    wantFetch = false;
    changed = true;
  }
  if (changed && uiScreen == 3) needRedraw = true;
  if (wantFetch) {
    lastWxMs = 0;
    wxFetchedOnce = false;
  }
  return changed;
}

void handleWeatherSet() {
  if (!checkAuth()) return;
  sendCors();
  JsonDocument doc;
  if (deserializeJson(doc, server.arg("plain")) || !applyWeatherObject(doc.as<JsonObject>())) {
    server.send(400, "application/json", "{\"error\":\"JSON tidak valid\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

// -------------------- Setup Wi-Fi dari HP (AP + Scan) --------------------
void loadWifiCreds() {
  String defSig = String(DEFAULT_WIFI_SSID) + "|" + String(DEFAULT_WIFI_PASS);
  prefs.begin("ks_wifi", false);
  String prevDef = prefs.getString("def_sig", "");
  if (strlen(DEFAULT_WIFI_SSID) > 0 && prevDef != defSig) {
    prefs.putString("ssid", DEFAULT_WIFI_SSID);
    prefs.putString("pass", DEFAULT_WIFI_PASS);
    prefs.putString("def_sig", defSig);
  }
  savedSsid = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  savedPass = prefs.getString("pass", DEFAULT_WIFI_PASS);
  prefs.end();
}

void saveWifiCreds(const String& ssid, const String& pass) {
  prefs.begin("ks_wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  savedSsid = ssid;
  savedPass = pass;
}

void showBootInfo(const char* title, const char* l1, const char* l2, const char* l3, uint16_t color) {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, tft.width(), 16, C_BLUE);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(6, 4);
  tft.print(title);
  tft.setTextColor(color);
  tft.setCursor(6, 28);
  tft.print(l1);
  tft.setTextColor(C_TEXT);
  tft.setCursor(6, 44);
  tft.print(l2);
  tft.setTextColor(C_CYAN);
  tft.setCursor(6, 60);
  tft.print(l3);
}

void startSetupPortal() {
  apMode = true;
  WiFi.disconnect(true, false);
  delay(100);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  dnsServer.start(53, "*", WiFi.softAPIP());
  showBootInfo("SETUP WIFI HP", "WiFi: DesktopPintar-Setup", "Sandi: 12345678", "Buka: 192.168.4.1", C_AMBER);
  Serial.println("Mode setup Wi-Fi aktif. Sambung ke DesktopPintar-Setup (12345678), buka http://192.168.4.1");
  delay(3500);
}

void connectWifiOrPortal(bool forcePortal) {
  loadWifiCreds();
  if (forcePortal || savedSsid.length() == 0) {
    startSetupPortal();
    return;
  }
  apMode = false;
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(savedSsid.c_str(), savedPass.c_str());
  showBootInfo("SAMBUNG WIFI", savedSsid.c_str(), "Menunggu IP...", "Tunggu maks 12 dtk", C_CYAN);

  unsigned long startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < 12000) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    MDNS.begin("desktoppintar");
    String ipStr = WiFi.localIP().toString();
    showBootInfo("WIFI TERHUBUNG", savedSsid.c_str(), ipStr.c_str(), "desktoppintar.local", C_GREEN);
    Serial.print("Wi-Fi terhubung! IP: ");
    Serial.println(ipStr);
    delay(2500);
  } else {
    startSetupPortal();
  }
}

void handleWifiScan() {
  if (!apMode && !checkAuth()) return;
  sendCors();
  int n = WiFi.scanNetworks();
  JsonDocument doc;
  JsonArray arr = doc["networks"].to<JsonArray>();
  for (int i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) continue;
    JsonObject o = arr.add<JsonObject>();
    o["ssid"] = ssid;
    o["rssi"] = WiFi.RSSI(i);
    o["secure"] = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
  }
  WiFi.scanDelete();
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleWifiSave() {
  if (!apMode && !checkAuth()) return;
  sendCors();
  JsonDocument doc;
  if (deserializeJson(doc, server.arg("plain"))) {
    server.send(400, "application/json", "{\"error\":\"JSON tidak valid\"}");
    return;
  }
  String ssid = doc["ssid"] | "";
  String pass = doc["pass"] | "";
  ssid.trim();
  if (ssid.length() == 0) {
    server.send(400, "application/json", "{\"error\":\"Nama Wi-Fi kosong\"}");
    return;
  }
  if (doc["rtc"].is<JsonObject>()) {
    applyRtcObject(doc["rtc"].as<JsonObject>());
  }
  if (doc["wx"].is<JsonObject>()) {
    applyWeatherObject(doc["wx"].as<JsonObject>());
  }
  saveWifiCreds(ssid, pass);
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"Tersimpan. ESP32 restart dan menyambung ke Wi-Fi...\"}");
  pendingRestartMs = millis() + 1200;
}

void handleWifiReset() {
  if (!apMode && !checkAuth()) return;
  sendCors();
  saveWifiCreds("", "");
  server.send(200, "application/json", "{\"ok\":true}");
  pendingRestartMs = millis() + 800;
}

#if USE_MQTT
String sanitizeMqttHost(String h) {
  h.trim();
  int schemePos = h.indexOf("://");
  if (schemePos >= 0) h = h.substring(schemePos + 3);
  int slashPos = h.indexOf("/");
  if (slashPos >= 0) h = h.substring(0, slashPos);
  int colonPos = h.indexOf(":");
  if (colonPos >= 0) h = h.substring(0, colonPos);
  h.trim();
  return h;
}

void loadMqttCreds() {
  String defHost = sanitizeMqttHost(String(DEFAULT_MQTT_HOST));
  String defSig = defHost + "|" + String(DEFAULT_MQTT_PORT) + "|" + String(DEFAULT_MQTT_TLS ? 1 : 0) + "|" + String(DEFAULT_MQTT_USER) + "|" + String(DEFAULT_MQTT_PASS) + "|" + String(DEFAULT_MQTT_TOPIC);
  prefs.begin("ks_mqtt", false);
  String prevDef = prefs.getString("def_sig", "");
  if (defHost.length() > 0 && prevDef != defSig) {
    prefs.putString("host", defHost);
    prefs.putUShort("port", DEFAULT_MQTT_PORT);
    prefs.putBool("tls", DEFAULT_MQTT_TLS);
    prefs.putString("user", DEFAULT_MQTT_USER);
    prefs.putString("pass", DEFAULT_MQTT_PASS);
    prefs.putString("topic", DEFAULT_MQTT_TOPIC);
    prefs.putString("def_sig", defSig);
  }
  mqttHost = sanitizeMqttHost(prefs.getString("host", defHost));
  mqttPort = prefs.getUShort("port", DEFAULT_MQTT_PORT);
  mqttUseTls = prefs.getBool("tls", DEFAULT_MQTT_TLS);
  mqttUser = prefs.getString("user", DEFAULT_MQTT_USER);
  mqttPass = prefs.getString("pass", DEFAULT_MQTT_PASS);
  mqttTopic = prefs.getString("topic", DEFAULT_MQTT_TOPIC);
  prefs.end();
  mqttUser.trim();
  mqttTopic.trim();
  while (mqttTopic.startsWith("/")) mqttTopic.remove(0, 1);
  while (mqttTopic.endsWith("/")) mqttTopic.remove(mqttTopic.length() - 1);
  if (mqttTopic.length() == 0) mqttTopic = "desktoppintar/alat1";
}

void saveMqttCreds(const String& host, uint16_t port, bool tls, const String& user, const String& pass, const String& topic) {
  prefs.begin("ks_mqtt", false);
  prefs.putString("host", host);
  prefs.putUShort("port", port);
  prefs.putBool("tls", tls);
  prefs.putString("user", user);
  prefs.putString("pass", pass);
  prefs.putString("topic", topic);
  prefs.end();
  loadMqttCreds();
}

void mqttPublishStatus() {
  if (!mqttClient.connected()) return;
  String payload = buildStatusJson();
  mqttClient.publish((mqttTopic + "/status").c_str(), payload.c_str(), true);
  for (int i = 0; i < 6; i++) lastPubRelays[i] = relays[i];
  lastMqttPubMs = millis();
}

void mqttPublishConfig() {
  if (!mqttClient.connected()) return;
  String payload = buildConfigJson();
  mqttClient.publish((mqttTopic + "/config/state").c_str(), payload.c_str(), true);
  lastPubCfgRev = cfgRev;
}

uint8_t parseOverrideStr(const String& ov) {
  if (ov == "on" || ov == "ON") return 1;
  if (ov == "off" || ov == "OFF") return 2;
  return 0;
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String tStr(topic);
  String body;
  body.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) body += (char)payload[i];

  Serial.printf("MQTT RX [%s] (%u B)\n", tStr.c_str(), length);
  if (tStr == mqttTopic + "/config") {
    if (applyConfigJson(body)) {
      DateTime nowCfg = getNowSafe();
      uint16_t cfgMin = nowCfg.hour() * 60 + nowCfg.minute();
      relays[0] = updateDh48(mainTimer, 0, cfgMin);
      relays[1] = updateClimate(tempCh, curTemp);
      relays[2] = updateClimate(humCh, curHum);
      relays[3] = updateDh48(lampTimer, 0, cfgMin);
      relays[4] = updateClimate(coldCh, curCold);
      relays[5] = updateDh48(waterTimer, 0, cfgMin);
      writeRelays();
      needRedraw = true;
      mqttPublishConfig();
      mqttPublishStatus();
    }
    return;
  }
  if (tStr == mqttTopic + "/rtc") {
    if (applyRtcJson(body)) { mqttPublishConfig(); mqttPublishStatus(); }
    return;
  }
  if (tStr == mqttTopic + "/weather") {
    JsonDocument wdoc;
    if (!deserializeJson(wdoc, body) && applyWeatherObject(wdoc.as<JsonObject>())) {
      mqttPublishStatus();
    }
    return;
  }
  if (tStr == mqttTopic + "/cmd") {
    JsonDocument doc;
    if (deserializeJson(doc, body)) return;
    String action = doc["action"] | "";
    if (action == "status") { mqttPublishStatus(); return; }
    if (action == "config") { mqttPublishConfig(); return; }
    if (action == "wifi_reset") { saveWifiCreds("", ""); pendingRestartMs = millis() + 800; return; }

    String mode = doc["mode"] | "";
    bool hasEn = doc["enabled"].is<bool>();
    bool enVal = doc["enabled"] | true;
    bool hasOv = doc["override"].is<const char*>();
    uint8_t ovVal = hasOv ? parseOverrideStr(doc["override"].as<String>()) : 0;

    auto updTimer = [&](Dh48Timer& t) {
      if (hasEn) {
        t.enabled = enVal;
        if (!hasOv && enVal && t.overrideMode == 2) t.overrideMode = 0;
        if (!hasOv && !enVal && t.overrideMode == 1) t.overrideMode = 0;
      }
      if (hasOv) {
        t.overrideMode = ovVal;
        if (!hasEn && ovVal == 1) t.enabled = true;
      }
    };
    auto updClim = [&](ClimateChannel& c) {
      if (hasEn) {
        c.enabled = enVal;
        if (!hasOv && enVal && c.overrideMode == 2) c.overrideMode = 0;
        if (!hasOv && !enVal && c.overrideMode == 1) c.overrideMode = 0;
      }
      if (hasOv) {
        c.overrideMode = ovVal;
        if (!hasEn && ovVal == 1) c.enabled = true;
      }
    };

    if (mode == "main" || mode == "timer" || mode == "m1") updTimer(mainTimer);
    else if (mode == "lamp" || mode == "m3") updTimer(lampTimer);
    else if (mode == "water" || mode == "air" || mode == "m5") updTimer(waterTimer);
    else if (mode == "temp" || mode == "suhu") updClim(tempCh);
    else if (mode == "humidity" || mode == "hum") updClim(humCh);
    else if (mode == "cold" || mode == "dingin" || mode == "m4") updClim(coldCh);
    saveConfig();
    DateTime nowCmd = getNowSafe();
    uint16_t cmdMin = nowCmd.hour() * 60 + nowCmd.minute();
    relays[0] = updateDh48(mainTimer, 0, cmdMin);
    relays[1] = updateClimate(tempCh, curTemp);
    relays[2] = updateClimate(humCh, curHum);
    relays[3] = updateDh48(lampTimer, 0, cmdMin);
    relays[4] = updateClimate(coldCh, curCold);
    relays[5] = updateDh48(waterTimer, 0, cmdMin);
    writeRelays();
    Serial.printf("CMD mode=%s en=%d ov=%d mask=0x%02X\n", mode.c_str(), hasEn ? (int)enVal : -1, hasOv ? (int)ovVal : -1, getRelayMask());
    needRedraw = true;
    mqttPublishConfig();
    mqttPublishStatus();
  }
}

void setupMqttClient() {
  loadMqttCreds();
  if (mqttUseTls) {
    // Catatan: setInsecure() dipakai agar mudah di semua broker TLS (HiveMQ/EMQX Cloud).
    // Untuk keamanan ekstra, ganti dengan mqttTlsClient.setCACert(ROOT_CA_PEM).
    mqttTlsClient.setInsecure();
    mqttTlsClient.setTimeout(3);
    mqttClient.setClient(mqttTlsClient);
  } else {
    mqttClient.setClient(mqttPlainClient);
  }
  mqttClient.setBufferSize(4096);
  mqttClient.setCallback(mqttCallback);
  if (mqttHost.length() > 0) {
    mqttClient.setServer(mqttHost.c_str(), mqttPort);
  }
}

void pollMqtt() {
  if (mqttHost.length() == 0 || WiFi.status() != WL_CONNECTED) return;
  if (!mqttClient.connected()) {
    unsigned long nowMs = millis();
    if (!forceMqttReconnect && (nowMs - lastUiInputMs < 3500UL)) return;
    if (!forceMqttReconnect && (nowMs - lastMqttAttemptMs < 8000UL)) return;
    forceMqttReconnect = false;
    lastMqttAttemptMs = nowMs;
    String clientId = "desktoppintar-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    String willTopic = mqttTopic + "/online";
    bool ok = (mqttUser.length() > 0)
      ? mqttClient.connect(clientId.c_str(), mqttUser.c_str(), mqttPass.c_str(), willTopic.c_str(), 1, true, "offline")
      : mqttClient.connect(clientId.c_str(), willTopic.c_str(), 1, true, "offline");
    if (ok) {
      Serial.println("MQTT terhubung!");
      mqttClient.publish(willTopic.c_str(), "online", true);
      mqttClient.subscribe((mqttTopic + "/cmd").c_str(), 1);
      mqttClient.subscribe((mqttTopic + "/config").c_str(), 1);
      mqttClient.subscribe((mqttTopic + "/rtc").c_str(), 1);
      mqttClient.subscribe((mqttTopic + "/weather").c_str(), 1);
      mqttPublishConfig();
      mqttPublishStatus();
    } else {
      Serial.printf("MQTT gagal konek ke %s:%u (user=%s, state=%d)\n", mqttHost.c_str(), mqttPort, mqttUser.c_str(), mqttClient.state());
    }
    return;
  }
  mqttClient.loop();
  bool changed = false;
  for (int i = 0; i < 6; i++) {
    if (relays[i] != lastPubRelays[i]) { changed = true; break; }
  }
  if (lastPubCfgRev != cfgRev) {
    mqttPublishConfig();
  }
  if (changed || ((millis() - lastUiInputMs >= 2000UL) && (millis() - lastMqttPubMs >= 5000UL))) {
    mqttPublishStatus();
  }
}

void handleMqttGet() {
  if (!apMode && !checkAuth()) return;
  sendCors();
  JsonDocument doc;
  doc["host"] = mqttHost;
  doc["port"] = mqttPort;
  doc["tls"] = mqttUseTls;
  doc["user"] = mqttUser;
  doc["topic"] = mqttTopic;
  doc["connected"] = mqttClient.connected();
  doc["state"] = mqttClient.state();
  doc["hasPass"] = (mqttPass.length() > 0);
  doc["heap"] = ESP.getFreeHeap();
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleMqttSave() {
  if (!apMode && !checkAuth()) return;
  sendCors();
  JsonDocument doc;
  if (deserializeJson(doc, server.arg("plain"))) {
    server.send(400, "application/json", "{\"error\":\"JSON tidak valid\"}");
    return;
  }
  String host = doc["host"] | "";
  uint16_t port = doc["port"] | 8883;
  bool tls = doc["tls"] | true;
  String user = doc["user"] | "";
  String pass = doc["pass"].is<const char*>() ? doc["pass"].as<String>() : mqttPass;
  String topic = doc["topic"] | "desktoppintar/alat1";
  host = sanitizeMqttHost(host); user.trim(); topic.trim();
  while (topic.startsWith("/")) topic.remove(0, 1);
  while (topic.endsWith("/")) topic.remove(topic.length() - 1);
  if (topic.length() == 0) topic = "desktoppintar/alat1";
  if (topic.endsWith("/")) topic.remove(topic.length() - 1);
  saveMqttCreds(host, port, tls, user, pass, topic);
  server.send(200, "application/json", "{\"ok\":true}");
  pendingRestartMs = millis() + 1000;
}
#endif

const char WIFI_HTML[] PROGMEM = R"rawliteral(
<!doctype html><html lang="id"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Wi-Fi &amp; MQTT · Desktop Pintar</title>
<style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:#070C12;color:#F1F5F9;min-height:100vh}
.top{position:sticky;top:0;z-index:20;background:#0B1320;border-bottom:1px solid #1E293B;padding:10px 14px;display:flex;align-items:center;justify-content:space-between;gap:10px}
.brand{font-weight:700;font-size:15px;letter-spacing:.2px;color:#F8FAFC}
.sub{font-size:12px;color:#94A3B8;margin-top:2px}
.wrap{max-width:520px;margin:0 auto;padding:14px}
.card{background:#0E1722;border:1px solid #1E293B;border-radius:14px;padding:14px;margin-bottom:12px}
.hd{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:10px}
.hd b{font-size:14px;color:#F8FAFC}
label{display:block;font-size:12px;color:#94A3B8;margin:8px 0 4px}
input[type=text],input[type=password],input[type=number],input:not([type]){width:100%;height:42px;padding:0 12px;background:#070C12;color:#F8FAFC;border:1px solid #1E293B;border-radius:10px;font-size:14px;outline:none}
input:focus{border-color:#38BDF8}
.chk{display:flex;align-items:center;gap:8px;margin:12px 0;font-size:13px;color:#E2E8F0;cursor:pointer}
.chk input{width:18px;height:18px;accent-color:#38BDF8}
button,a.btn{display:inline-flex;align-items:center;justify-content:center;gap:6px;height:40px;padding:0 14px;border:1px solid transparent;border-radius:10px;font-size:13px;font-weight:600;cursor:pointer;text-decoration:none;color:#F8FAFC;background:#1E293B}
button.pri{background:#0284C7;border-color:#38BDF8;width:100%;height:44px;margin-top:10px}
button.sec{background:#132030;border-color:#1E293B;width:100%;height:42px;margin-top:8px}
button.dan{background:#2A1215;border-color:#7F1D1D;color:#FCA5A5;width:100%;height:40px}
button.sm,a.sm{height:34px;padding:0 11px;font-size:12px}
.net{display:flex;justify-content:space-between;align-items:center;padding:10px 8px;border-top:1px solid #1E293B;cursor:pointer;border-radius:8px}
.net:first-child{border-top:0}
.net:hover{background:#132A40}
.muted{font-size:12px;color:#94A3B8}
.ok{font-size:12px;color:#34D399;font-weight:600}
.err{font-size:12px;color:#F87171;font-weight:600}
.msg{margin:10px 0 0;min-height:16px}
.ov{position:fixed;inset:0;background:rgba(2,6,12,.82);display:none;align-items:center;justify-content:center;padding:16px;z-index:50}
.ov.show{display:flex}
.box{background:#0E1722;border:1px solid #1E293B;border-radius:14px;padding:16px;width:100%;max-width:340px}
</style></head><body>
<div class="top">
  <div><div class="brand">Desktop Pintar · Jaringan</div><div class="sub" id="ipst">Atur Wi-Fi &amp; MQTT ESP32</div></div>
  <a class="btn sm" href="/app">&lt; Kontrol</a>
</div>
<div class="wrap">
  <div class="card">
    <div class="hd"><b>Wi-Fi di Sekitar</b><button class="sm" onclick="scan()">Cari Wi-Fi</button></div>
    <div id="list" class="muted">Klik Cari Wi-Fi untuk memindai...</div>
  </div>
  <div class="card">
    <div class="hd"><b>Sambungkan Wi-Fi</b></div>
    <label for="ssid">Nama Wi-Fi (SSID)</label>
    <input id="ssid" type="text" placeholder="Pilih dari daftar atau ketik">
    <label for="pass">Password Wi-Fi</label>
    <input id="pass" type="password" placeholder="Kosongkan jika tanpa sandi">
    <button class="pri" onclick="save()">Simpan &amp; Sambungkan</button>
    <p id="msg" class="muted msg">Jam HP ikut dikirim otomatis saat menyimpan Wi-Fi.</p>
  </div>
  <div class="card">
    <div class="hd"><b>MQTT (Akses Luar Rumah)</b></div>
    <p class="muted" id="mst" style="margin:0 0 8px">Opsional. Kosongkan Broker jika hanya dipakai lokal.</p>
    <label for="mhost">Broker Host</label>
    <input id="mhost" type="text" placeholder="xxxx.s1.eu.hivemq.cloud">
    <label for="mport">Port</label>
    <input id="mport" type="number" value="8883">
    <label class="chk"><input id="mtls" type="checkbox" checked> Gunakan TLS/SSL (8883)</label>
    <label for="muser">Username</label>
    <input id="muser" type="text" placeholder="Opsional">
    <label for="mpass">Password</label>
    <input id="mpass" type="password" placeholder="Kosongkan jika tidak berubah">
    <label for="mtop">Prefix Topik</label>
    <input id="mtop" type="text" placeholder="desktoppintar/alat1">
    <button class="sec" onclick="saveMqtt()">Simpan Pengaturan MQTT</button>
    <p id="mmsg" class="muted msg"></p>
  </div>
  <div class="card">
    <div class="hd"><b>Reset Wi-Fi</b><span class="muted">Kembali ke mode setup</span></div>
    <button class="dan" id="rstBtn" onclick="resetWifi()">Hapus Wi-Fi Tersimpan</button>
  </div>
</div>
<div class="ov" id="authOv"><div class="box">
  <b style="font-size:15px">Token Perangkat</b>
  <p class="muted" style="margin:6px 0 10px">Masukkan token ESP32 untuk melanjutkan.</p>
  <input id="tokIn" type="password" placeholder="X-Device-Token">
  <button class="pri" onclick="saveTok()">Simpan Token</button>
</div></div>
<script>
var rstStep=0,rstTm=0,retryFn=null;
function $(id){return document.getElementById(id);}
function hdrs(json){
  var h={};
  if(json)h['Content-Type']='application/json';
  var t=localStorage.getItem('ks_tok')||'';
  if(t)h['X-Device-Token']=t;
  return h;
}
function askTok(fn){retryFn=fn;$('authOv').className='ov show';$('tokIn').focus();}
function saveTok(){
  localStorage.setItem('ks_tok',$('tokIn').value.trim());
  $('authOv').className='ov';
  var f=retryFn;retryFn=null;
  if(f)f();
}
function nowRtc(){
  var d=new Date();
  return {year:d.getFullYear(),month:d.getMonth()+1,day:d.getDate(),hour:d.getHours(),minute:d.getMinutes(),second:d.getSeconds()};
}
function localEpoch(d){
  return Math.floor(Date.UTC(d.getFullYear(),d.getMonth(),d.getDate(),d.getHours(),d.getMinutes(),d.getSeconds())/1000);
}
async function syncIfAuto(){
  try{
    var r=await fetch('/api/status',{headers:hdrs(false)});
    if(!r.ok)return;
    var j=await r.json();
    if(j.ip)$('ipst').textContent='IP: '+j.ip+' · Jam '+j.rtc;
    if(j.autoRtc&&typeof j.epoch==='number'&&Math.abs(localEpoch(new Date())-j.epoch)>=3){
      var p=nowRtc();p.autoRtc=true;
      await fetch('/api/rtc',{method:'POST',headers:hdrs(true),body:JSON.stringify(p)});
    }
  }catch(e){}
}
async function scan(){
  var el=$('list');el.className='muted';el.textContent='Memindai jaringan...';
  try{
    var r=await fetch('/api/wifi/scan',{headers:hdrs(false)});
    if(r.status===401){askTok(scan);return;}
    var j=await r.json();
    el.textContent='';
    if(!j.networks||!j.networks.length){el.textContent='Tidak ada Wi-Fi terdeteksi.';return;}
    var seen={};
    j.networks.sort(function(a,b){return b.rssi-a.rssi;});
    for(var i=0;i<j.networks.length;i++){
      var n=j.networks[i];
      if(seen[n.ssid])continue;
      seen[n.ssid]=1;
      (function(net){
        var d=document.createElement('div');d.className='net';
        var s=document.createElement('span');s.textContent=net.ssid;
        var sig=document.createElement('span');sig.className='muted';
        sig.textContent=(net.secure?'Terkunci · ':'Terbuka · ')+net.rssi+' dBm';
        d.appendChild(s);d.appendChild(sig);
        d.onclick=function(){$('ssid').value=net.ssid;$('pass').focus();};
        el.appendChild(d);
      })(n);
    }
  }catch(e){el.textContent='Gagal memindai Wi-Fi.';}
}
async function save(){
  var ssid=$('ssid').value.trim(),pass=$('pass').value,msg=$('msg');
  if(!ssid){msg.className='err msg';msg.textContent='Pilih atau isi nama Wi-Fi dulu.';return;}
  msg.className='muted msg';msg.textContent='Menyimpan & menyamakan jam...';
  try{
    var r=await fetch('/api/wifi/save',{method:'POST',headers:hdrs(true),body:JSON.stringify({ssid:ssid,pass:pass,rtc:nowRtc()})});
    if(r.status===401){askTok(save);return;}
    var j=await r.json();
    msg.className=(j.ok?'ok':'err')+' msg';
    msg.textContent=j.ok?'Tersimpan! ESP32 restart. Sambungkan HP kembali ke Wi-Fi rumah lalu lihat IP di layar LCD (atau buka desktoppintar.local).':(j.error||'Gagal menyimpan.');
  }catch(e){msg.className='err msg';msg.textContent='Gagal terhubung ke ESP32.';}
}
async function loadMqtt(){
  try{
    var r=await fetch('/api/mqtt',{headers:hdrs(false)});
    if(!r.ok)return;
    var j=await r.json();
    $('mhost').value=j.host||'';
    $('mport').value=j.port||8883;
    $('mtls').checked=!!j.tls;
    $('muser').value=j.user||'';
    $('mtop').value=j.topic||'desktoppintar/alat1';
    $('mst').textContent=j.connected?'Status MQTT: Terhubung':'Status MQTT: Belum terhubung';
  }catch(e){}
}
async function saveMqtt(){
  var body={
    host:$('mhost').value.trim(),
    port:Number($('mport').value)||8883,
    tls:$('mtls').checked,
    user:$('muser').value.trim(),
    topic:$('mtop').value.trim()
  };
  var p=$('mpass').value;if(p)body.pass=p;
  var m=$('mmsg');m.className='muted msg';m.textContent='Menyimpan MQTT...';
  try{
    var r=await fetch('/api/mqtt/save',{method:'POST',headers:hdrs(true),body:JSON.stringify(body)});
    if(r.status===401){askTok(saveMqtt);return;}
    var j=await r.json();
    m.className=(j.ok?'ok':'err')+' msg';
    m.textContent=j.ok?'Pengaturan MQTT tersimpan. ESP32 restart...':'Gagal menyimpan MQTT.';
  }catch(e){m.className='err msg';m.textContent='Gagal menyimpan MQTT.';}
}
async function resetWifi(){
  var b=$('rstBtn');
  if(!rstStep){
    rstStep=1;b.textContent='Tap lagi untuk hapus Wi-Fi';
    clearTimeout(rstTm);
    rstTm=setTimeout(function(){rstStep=0;b.textContent='Hapus Wi-Fi Tersimpan';},4000);
    return;
  }
  rstStep=0;b.textContent='Menghapus...';
  try{
    var r=await fetch('/api/wifi/reset',{method:'POST',headers:hdrs(false)});
    if(r.status===401){askTok(resetWifi);return;}
    b.textContent='Wi-Fi dihapus. ESP32 restart...';
  }catch(e){b.textContent='Hapus Wi-Fi Tersimpan';}
}
syncIfAuto();scan();loadMqtt();
</script></body></html>
)rawliteral";

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html><html lang="id"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Desktop Pintar ESP32</title>
<style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:#070C12;color:#F1F5F9;min-height:100vh;-webkit-tap-highlight-color:transparent}
.tn{font-variant-numeric:tabular-nums}
.top{position:sticky;top:0;z-index:20;background:#0B1320;border-bottom:1px solid #1E293B;padding:8px 14px;display:flex;align-items:center;justify-content:space-between;gap:10px}
.clkbtn{background:none;border:0;padding:4px 6px;margin:-4px -6px;border-radius:10px;text-align:left;cursor:pointer;color:inherit;display:flex;align-items:baseline;gap:10px;flex-wrap:wrap}
.clkbtn:hover{background:#132030}
.clkval{font-size:20px;font-weight:800;letter-spacing:.4px;color:#F8FAFC}
.clkdt{font-size:12px;color:#94A3B8}
.topr{display:flex;align-items:center;gap:8px}
.ipchip{font-size:11px;color:#64748B;display:none}
a.wbtn,button{font-family:inherit;border:1px solid #1E293B;background:#132030;color:#F1F5F9;border-radius:10px;font-size:13px;font-weight:600;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;justify-content:center;gap:6px;height:36px;padding:0 12px}
button:hover,a.wbtn:hover{background:#192B40}
button.pri{background:#0284C7;border-color:#38BDF8;color:#F8FAFC}
button.pri:hover{background:#0369A1}
button.em{background:#065F46;border-color:#10B981;color:#ECFDF5}
button.dan{background:#2A1215;border-color:#7F1D1D;color:#FCA5A5}
button.dan.arm{background:#991B1B;border-color:#F87171;color:#FFF}
button.full{width:100%;height:44px}
button.ghost{background:transparent;border-color:transparent;color:#94A3B8;padding:0 8px}
button.ghost:hover{background:#132030;color:#F8FAFC}
.wrap{max-width:1100px;margin:0 auto;padding:12px}
.hide{display:none!important}
.card{background:#0E1722;border:1px solid #1E293B;border-radius:14px;padding:14px;margin-bottom:12px}
.card.dim{opacity:.58}
.lbl{font-size:11px;font-weight:700;letter-spacing:.6px;text-transform:uppercase;color:#64748B;margin-bottom:8px;display:flex;justify-content:space-between;align-items:center}
.tiles{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.tile{position:relative;background:#0B1219;border:1px solid #1E293B;border-radius:14px;padding:12px 6px 10px;height:auto;flex-direction:column;gap:6px;text-align:center}
.tile:hover{background:#101C2A}
.tile.act{background:#132A40;border-color:#38BDF8}
.tdot{position:absolute;top:8px;right:8px;width:7px;height:7px;border-radius:50%;background:#334155}
.tdot.on{background:#10B981}
.tdot.au{background:#A78BFA}
.tico{width:36px;height:36px;border-radius:10px;display:flex;align-items:center;justify-content:center}
.tico svg{width:20px;height:20px}
.t-cy .tico{background:rgba(56,189,248,.14);color:#38BDF8}
.t-am .tico{background:rgba(251,191,36,.14);color:#FBBF24}
.t-yl .tico{background:rgba(253,224,71,.14);color:#FDE047}
.t-sk .tico{background:rgba(96,165,250,.14);color:#60A5FA}
.t-em .tico{background:rgba(52,211,153,.14);color:#34D399}
.t-vi .tico{background:rgba(196,181,253,.14);color:#C4B5FD}
.tname{font-size:11px;font-weight:700;letter-spacing:.4px;color:#E2E8F0}
.tsub{font-size:11px;color:#94A3B8;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;max-width:100%}
.ssrgrid{display:grid;grid-template-columns:repeat(2,1fr);gap:6px}
.ssr{display:flex;align-items:center;justify-content:space-between;background:#0B1219;border:1px solid #172231;border-radius:9px;padding:7px 10px;font-size:12px}
.ssrl{display:flex;align-items:center;gap:7px;color:#CBD5E1}
.dot{width:7px;height:7px;border-radius:50%;background:#334155;flex-shrink:0}
.dot.on{background:#10B981}
.son{color:#34D399;font-weight:700;font-size:11px}
.soff{color:#64748B;font-weight:600;font-size:11px}
.vhdr{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:12px}
.vhl{display:flex;align-items:center;gap:8px;min-width:0}
.vtitle{font-size:17px;font-weight:800;color:#F8FAFC;line-height:1.15}
.vsub{font-size:12px;color:#64748B}
.sw{position:relative;width:46px;height:26px;border-radius:13px;background:#1E293B;border:1px solid #334155;padding:0;flex-shrink:0}
.sw::after{content:'';position:absolute;top:2px;left:2px;width:20px;height:20px;border-radius:50%;background:#94A3B8;transition:transform .16s}
.sw.on{background:#059669;border-color:#10B981}
.sw.on::after{transform:translateX(20px);background:#FFF}
.lcd{background:#05090F;border:1px solid #1E293B;border-radius:14px;padding:14px 16px;margin-bottom:12px}
.lcdtop{display:flex;justify-content:space-between;align-items:center;font-size:11px;font-weight:700;letter-spacing:.5px;text-transform:uppercase;color:#94A3B8}
.lcdst.on{color:#34D399}
.lcdst.pa{color:#FBBF24}
.lcdst.fo{color:#38BDF8}
.lcdst.of{color:#64748B}
.lcdnum{font-size:40px;font-weight:800;letter-spacing:1px;line-height:1.15;margin:8px 0 10px;text-align:center;color:#F8FAFC}
.lcdnum.on{color:#34D399}
.lcdnum.pa{color:#FBBF24}
.lcdnum.of{color:#475569}
.bar{height:5px;background:#132030;border-radius:3px;overflow:hidden}
.barf{height:100%;width:0;background:#38BDF8;transition:width .12s linear}
.barf.on{background:#10B981}
.barf.pa{background:#F59E0B}
.lcdbot{display:flex;justify-content:space-between;margin-top:10px;font-size:12px;color:#94A3B8}
.lcdbot b{color:#E2E8F0}
.seg{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;background:#070C12;border:1px solid #1E293B;border-radius:11px;padding:4px;margin-bottom:12px}
.seg button{background:transparent;border-color:transparent;color:#94A3B8;height:34px;font-size:12px;border-radius:8px}
.seg button.act{background:#132A40;border-color:#38BDF8;color:#F8FAFC}
.seg button.act.g{background:#064E3B;border-color:#10B981;color:#ECFDF5}
.seg button.act.r{background:#450A0A;border-color:#F87171;color:#FEE2E2}
.slot{background:#0E1722;border:1px solid #1E293B;border-radius:14px;margin-bottom:10px;overflow:hidden}
.slhd{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:12px 14px;cursor:pointer}
.slhd:hover{background:#121E2C}
.slinfo{min-width:0}
.slt{font-size:14px;font-weight:700;color:#F8FAFC}
.sls{font-size:12px;color:#94A3B8;margin-top:2px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.slbd{padding:0 14px 14px;border-top:1px solid #172231}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:11px 0}
.rowb{border-bottom:1px solid #172231}
.rtit{font-size:13px;font-weight:600;color:#E2E8F0}
.rsub{font-size:11px;color:#64748B;margin-top:1px}
.g2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}
.field label{display:block;font-size:11px;color:#94A3B8;margin-bottom:4px}
input[type=time],input[type=date],input[type=number],input[type=password],input[type=text]{width:100%;height:42px;padding:0 10px;background:#070C12;color:#F8FAFC;border:1px solid #1E293B;border-radius:10px;font-size:14px;outline:none;color-scheme:dark}
input:focus{border-color:#38BDF8}
.opt{background:#0B1219;border:1px solid #1E293B;border-radius:12px;padding:11px;margin-top:10px}
.opthd{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:9px}
.optt{font-size:12px;font-weight:700;color:#34D399}
.optt.am{color:#FBBF24}
.units{display:grid;grid-template-columns:repeat(4,1fr);gap:5px;margin-bottom:8px}
.units button{height:34px;font-size:12px;padding:0 4px;background:#070C12;border-color:#1E293B;color:#94A3B8;border-radius:8px}
.units button.act{background:#064E3B;border-color:#10B981;color:#ECFDF5}
.units button.act.am{background:#451A03;border-color:#F59E0B;color:#FEF3C7}
.stp{display:flex;align-items:center;gap:8px}
.stp button{width:44px;height:42px;padding:0;font-size:18px;font-weight:700;flex-shrink:0}
.stp input{text-align:center;font-size:16px;font-weight:700}
.stpu{font-size:12px;color:#94A3B8;min-width:30px;text-align:right}
.pre{display:flex;flex-wrap:wrap;gap:6px;margin-top:11px}
.pre button{height:30px;padding:0 9px;font-size:11px;background:#070C12;color:#CBD5E1;border-color:#1E293B;border-radius:7px}
.pre button:hover{border-color:#38BDF8;color:#F8FAFC}
.slft{margin-top:12px;padding-top:10px;border-top:1px solid #172231;display:flex;justify-content:flex-end}
.slft button{height:34px;font-size:12px;padding:0 12px}
.sensgrid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}
.sens{background:#05090F;border:1px solid #1E293B;border-radius:14px;padding:12px 14px}
.sensv{font-size:28px;font-weight:800;margin:4px 0;color:#F8FAFC}
.sensv.am{color:#FBBF24}
.sensv.cy{color:#38BDF8}
.sensv.sk{color:#60A5FA}
.cstep{display:flex;align-items:center;gap:6px}
.cstep button{width:38px;height:38px;padding:0;font-size:17px}
.cstep .cv{min-width:66px;text-align:center;font-size:15px;font-weight:700;color:#F8FAFC}
.toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%) translateY(20px);background:#0F172A;border:1px solid #334155;color:#F8FAFC;padding:9px 15px;border-radius:10px;font-size:12px;font-weight:600;opacity:0;pointer-events:none;transition:opacity .18s,transform .18s;z-index:40;white-space:nowrap}
.toast.show{opacity:1;transform:translateX(-50%) translateY(0)}
.toast.ok{border-color:#10B981;color:#A7F3D0}
.ov{position:fixed;inset:0;background:rgba(2,6,12,.82);display:none;align-items:center;justify-content:center;padding:16px;z-index:50}
.ov.show{display:flex}
.box{background:#0E1722;border:1px solid #1E293B;border-radius:14px;padding:16px;width:100%;max-width:340px}
.rbstrip{position:relative;overflow:hidden}
.rbstrip::before{content:'';position:absolute;inset:0;width:200%;background:linear-gradient(90deg,#38BDF8,#34D399,#FDE047,#FB923C,#F472B6,#A78BFA,#38BDF8,#34D399,#FDE047,#FB923C,#F472B6,#A78BFA,#38BDF8);animation:ksrb 10s linear infinite;will-change:transform}
.rbframe{position:relative;overflow:hidden;padding:1.5px;border-radius:13px}
.rbframe::before{content:'';position:absolute;inset:0;width:200%;opacity:.82;background:linear-gradient(90deg,#38BDF8,#34D399,#FDE047,#FB923C,#F472B6,#A78BFA,#38BDF8,#34D399,#FDE047,#FB923C,#F472B6,#A78BFA,#38BDF8);animation:ksrb 12s linear infinite;will-change:transform}
.rbin{position:relative;z-index:2;background:#0B121C;border-radius:11.5px;padding:12px}
.rbtxt{background-image:linear-gradient(90deg,#7DD3FC,#6EE7B7,#FEF08A,#FDBA74,#F9A8D4,#C4B5FD,#7DD3FC);background-size:200% 100%;-webkit-background-clip:text;background-clip:text;color:transparent;animation:ksrbbg 10s linear infinite}
@keyframes ksrb{from{transform:translate3d(0,0,0)}to{transform:translate3d(-50%,0,0)}}
@keyframes ksrbbg{from{background-position:0 50%}to{background-position:200% 50%}}
.dash{background:#070C12;border:1px solid #1E293B;border-radius:16px;overflow:hidden}
.dashb{padding:16px}
.dtop{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:16px;flex-wrap:wrap}
.locbtn{background:#0D1520;border:1px solid #1E293B;color:#F1F5F9;height:36px;padding:0 11px;border-radius:10px;font-size:12px;font-weight:600;max-width:100%}
.locbtn span{overflow:hidden;text-overflow:ellipsis;white-space:nowrap;max-width:155px}
.locbtn b{color:#38BDF8;font-weight:600}
.dhero{display:flex;align-items:center;justify-content:space-between;gap:14px;flex-wrap:wrap;margin-bottom:16px}
.dclk{font-size:44px;font-weight:800;letter-spacing:-.5px;line-height:1;color:#F8FAFC}
.ddt{font-size:13px;color:#94A3B8;margin-top:6px}
.dwx{display:flex;align-items:center;gap:10px;cursor:pointer;padding:6px 10px;margin:-6px -10px;border-radius:12px;background:transparent;border:0;height:auto;text-align:left}
.dwx:hover{background:rgba(255,255,255,.04)}
.dwxv{font-size:26px;font-weight:800;color:#F8FAFC;line-height:1.1}
.dwxl{font-size:12px;color:#7DD3FC;font-weight:600}
.dwxh{font-size:11px;color:#64748B}
.dwxico{width:34px;height:34px;color:#FDE047;flex-shrink:0;display:flex;align-items:center;justify-content:center}
.dspot{display:flex;align-items:center;gap:4px}
.dspot button.nav{width:34px;height:40px;padding:0;background:transparent;border-color:transparent;color:#94A3B8;font-size:18px;flex-shrink:0}
.dspot button.nav:hover{background:rgba(255,255,255,.05);color:#FFF}
.dmid{flex:1;min-width:0;text-align:left;background:transparent;border:0;height:auto;padding:4px 6px;display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.dmid:hover{background:rgba(255,255,255,.03)}
.dval{font-size:24px;font-weight:800;color:#F8FAFC}
.dst{font-size:11px;font-weight:800;letter-spacing:.5px;text-transform:uppercase}
.dst.on{color:#34D399}.dst.pa{color:#FBBF24}.dst.of{color:#64748B}
.dtabs{display:grid;grid-template-columns:repeat(5,1fr);gap:4px;margin-top:10px;padding-top:10px;border-top:1px solid #172231}
.dtab{position:relative;height:32px;padding:0 2px;background:transparent;border-color:transparent;font-size:11px;color:#94A3B8;border-radius:7px;gap:4px}
.dtab.act{background:rgba(255,255,255,.06);color:#FFF}
.dtab .dot{width:5px;height:5px}
.dtab .ul{position:absolute;left:5px;right:5px;bottom:0;height:2px;border-radius:2px}
.menubtn{width:100%;height:48px;margin-top:14px;font-size:14px;font-weight:700;letter-spacing:.4px}
.locres{margin-top:8px;max-height:190px;overflow-y:auto;display:flex;flex-direction:column;gap:6px}
.locitem{justify-content:space-between;height:auto;padding:9px 10px;text-align:left;background:#0B1219;width:100%}
@media(prefers-reduced-motion:reduce){.rbstrip::before,.rbframe::before,.rbtxt{animation:none!important}}
@media(min-width:840px){
  .ipchip{display:inline}
  .wrap{display:grid;grid-template-columns:336px 1fr;gap:16px;align-items:start;padding:16px}
  .side{position:sticky;top:64px}
  .backbtn{display:none!important}
}
</style></head><body>
<div class="top">
  <button class="clkbtn" onclick="go('clock')" title="Atur Jam &amp; Tanggal">
    <span class="clkval tn" id="tClk">--:--:--</span>
    <span class="clkdt tn" id="tDt">----</span>
  </button>
  <div class="topr">
    <span class="ipchip tn" id="tIp"></span>
    <a class="wbtn" href="/wifi">Wi-Fi</a>
  </div>
</div>
<div class="wrap">
  <div class="side" id="side">
    <div class="card" style="padding:11px">
      <div class="lbl"><span>Menu LCD</span><button class="ghost" style="height:26px;font-size:11px;padding:0 8px" onclick="go('dash')">&lt; Beranda</button></div>
      <div class="tiles">
        <button class="tile t-cy" id="tl-main" onclick="go('main')">
          <span class="tdot" id="td-main"></span>
          <span class="tico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><line x1="10" y1="2" x2="14" y2="2"/><line x1="12" y1="14" x2="15" y2="11"/><circle cx="12" cy="14" r="8"/></svg></span>
          <span class="tname">TIMER</span>
          <span class="tsub tn" id="ts-main">--</span>
        </button>
        <button class="tile t-am" id="tl-climate" onclick="go('climate')">
          <span class="tdot" id="td-climate"></span>
          <span class="tico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M14 14.76V3.5a2.5 2.5 0 0 0-5 0v11.26a4.5 4.5 0 1 0 5 0z"/></svg></span>
          <span class="tname">SUHU</span>
          <span class="tsub tn" id="ts-climate">--</span>
        </button>
        <button class="tile t-yl" id="tl-lamp" onclick="go('lamp')">
          <span class="tdot" id="td-lamp"></span>
          <span class="tico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M9 18h6"/><path d="M10 22h4"/><path d="M12 2a7 7 0 0 0-4 12.7V17h8v-2.3A7 7 0 0 0 12 2z"/></svg></span>
          <span class="tname">LAMPU</span>
          <span class="tsub tn" id="ts-lamp">--</span>
        </button>
        <button class="tile t-sk" id="tl-cold" onclick="go('cold')">
          <span class="tdot" id="td-cold"></span>
          <span class="tico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><line x1="12" y1="2" x2="12" y2="22"/><line x1="2" y1="12" x2="22" y2="12"/><line x1="4.9" y1="4.9" x2="19.1" y2="19.1"/><line x1="19.1" y1="4.9" x2="4.9" y2="19.1"/></svg></span>
          <span class="tname">DINGIN</span>
          <span class="tsub tn" id="ts-cold">--</span>
        </button>
        <button class="tile t-em" id="tl-water" onclick="go('water')">
          <span class="tdot" id="td-water"></span>
          <span class="tico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 2.7l5.7 5.7a8 8 0 1 1-11.4 0z"/></svg></span>
          <span class="tname">AIR</span>
          <span class="tsub tn" id="ts-water">--</span>
        </button>
        <button class="tile t-vi" id="tl-clock" onclick="go('clock')">
          <span class="tdot" id="td-clock"></span>
          <span class="tico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="10"/><polyline points="12 6 12 12 16 14"/></svg></span>
          <span class="tname">JAM</span>
          <span class="tsub tn" id="ts-clock">--</span>
        </button>
      </div>
    </div>
    <div class="card" style="padding:11px">
      <div class="lbl"><span>Output Relay (SSR)</span><span id="rtcBadge"></span></div>
      <div class="ssrgrid">
        <div class="ssr"><span class="ssrl"><span class="dot" id="rd-timer"></span>S1 Timer</span><span class="soff" id="rt-timer">OFF</span></div>
        <div class="ssr"><span class="ssrl"><span class="dot" id="rd-temp"></span>S2 Suhu</span><span class="soff" id="rt-temp">OFF</span></div>
        <div class="ssr"><span class="ssrl"><span class="dot" id="rd-humidity"></span>S3 Lembab</span><span class="soff" id="rt-humidity">OFF</span></div>
        <div class="ssr"><span class="ssrl"><span class="dot" id="rd-lamp"></span>S4 Lampu</span><span class="soff" id="rt-lamp">OFF</span></div>
        <div class="ssr"><span class="ssrl"><span class="dot" id="rd-cold"></span>S5 Dingin</span><span class="soff" id="rt-cold">OFF</span></div>
        <div class="ssr"><span class="ssrl"><span class="dot" id="rd-water"></span>S6 Air</span><span class="soff" id="rt-water">OFF</span></div>
      </div>
    </div>
  </div>
  <div class="main" id="main"></div>
</div>
<div class="toast" id="toast"></div>
<div class="ov" id="authOv"><div class="box">
  <b style="font-size:15px">Token Perangkat</b>
  <p style="font-size:12px;color:#94A3B8;margin:6px 0 10px">Masukkan token ESP32 untuk membuka kontrol.</p>
  <input id="tokIn" type="password" placeholder="X-Device-Token">
  <button class="pri full" style="margin-top:10px" onclick="saveTok()">Simpan Token</button>
</div></div>
<div class="ov" id="locOv" onclick="if(event.target===this)closeLoc()"><div class="box" style="max-width:380px">
  <div style="display:flex;align-items:center;justify-content:space-between;margin-bottom:8px">
    <b style="font-size:15px">Lokasi Cuaca</b>
    <button class="ghost" style="height:30px;padding:0 8px" onclick="closeLoc()">Tutup</button>
  </div>
  <div class="g2" style="margin-bottom:8px">
    <button class="pri" style="font-size:12px" onclick="useGps()">GPS HP</button>
    <button style="font-size:12px" onclick="useEspAuto()">Auto ESP32</button>
  </div>
  <input id="locIn" type="text" placeholder="Cari nama kota (mis. Bandung)..." oninput="onLocInput()">
  <div id="locMsg" style="font-size:11px;color:#94A3B8;margin-top:6px"></div>
  <div class="locres" id="locRes"></div>
</div></div>
<script>
var UNITS={
  h:{l:'Jam',s:'jam',min:1,max:24,step:1,f:3600000},
  m:{l:'Menit',s:'mnt',min:1,max:99,step:1,f:60000},
  s:{l:'Detik',s:'dtk',min:1,max:99,step:1,f:1000},
  ms:{l:'ms',s:'ms',min:100,max:9900,step:100,f:1}
};
var UKEYS=['h','m','s','ms'];
var TMETA={
  main:{title:'Timer Utama',ssr:'SSR1',rt:'m1'},
  lamp:{title:'Lampu',ssr:'SSR4',rt:'m3'},
  water:{title:'Air',ssr:'SSR6',rt:'m5'}
};
var DAYS=['Minggu','Senin','Selasa','Rabu','Kamis','Jumat','Sabtu'];
var MONTHS=['Januari','Februari','Maret','April','Mei','Juni','Juli','Agustus','September','Oktober','November','Desember'];
var view='dash';
var dashIdx=0,dashManAt=0,locTm=0,locList=[];
var POP_CITIES=[
  {n:'Jakarta',r:'DKI Jakarta',la:-6.2088,lo:106.8456},
  {n:'Bandung',r:'Jawa Barat',la:-6.9175,lo:107.6191},
  {n:'Surabaya',r:'Jawa Timur',la:-7.2575,lo:112.7521},
  {n:'Yogyakarta',r:'DI Yogyakarta',la:-7.7956,lo:110.3695},
  {n:'Semarang',r:'Jawa Tengah',la:-6.9667,lo:110.4167},
  {n:'Medan',r:'Sumatera Utara',la:3.5952,lo:98.6722},
  {n:'Makassar',r:'Sulawesi Selatan',la:-5.1477,lo:119.4327},
  {n:'Denpasar',r:'Bali',la:-8.6705,lo:115.2126}
];
var WX_SVG={
  sun:'<svg viewBox="0 0 24 24" width="32" height="32" fill="none" stroke="#FBBF24" stroke-width="2" stroke-linecap="round"><circle cx="12" cy="12" r="4"/><line x1="12" y1="2" x2="12" y2="5"/><line x1="12" y1="19" x2="12" y2="22"/><line x1="4.9" y1="4.9" x2="7" y2="7"/><line x1="17" y1="17" x2="19.1" y2="19.1"/><line x1="2" y1="12" x2="5" y2="12"/><line x1="19" y1="12" x2="22" y2="12"/><line x1="4.9" y1="19.1" x2="7" y2="17"/><line x1="17" y1="7" x2="19.1" y2="4.9"/></svg>',
  moon:'<svg viewBox="0 0 24 24" width="30" height="30" fill="none" stroke="#C7D2FE" stroke-width="2" stroke-linecap="round"><path d="M21 12.8A9 9 0 1 1 11.2 3 7 7 0 0 0 21 12.8z"/></svg>',
  cloud:'<svg viewBox="0 0 24 24" width="32" height="32" fill="none" stroke="#CBD5E1" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M18 10h-1.3A8 8 0 1 0 9 20h9a5 5 0 0 0 0-10z"/></svg>',
  rain:'<svg viewBox="0 0 24 24" width="32" height="32" fill="none" stroke="#38BDF8" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path stroke="#CBD5E1" d="M16 13V13a4 4 0 0 0 0-8h-1a6 6 0 1 0-11 2"/><line x1="8" y1="16" x2="8" y2="20"/><line x1="12" y1="17" x2="12" y2="21"/><line x1="16" y1="16" x2="16" y2="20"/></svg>',
  storm:'<svg viewBox="0 0 24 24" width="32" height="32" fill="none" stroke="#FDE047" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path stroke="#94A3B8" d="M19 16.9A5 5 0 0 0 18 7h-1.3A8 8 0 1 0 4 15.2"/><polyline points="13 11 9 17 15 17 11 23"/></svg>'
};
function wxInfo(code,day){
  if(code===0)return {l:'Cerah',i:day?'sun':'moon'};
  if(code===1||code===2)return {l:'Cerah berawan',i:day?'sun':'cloud'};
  if(code===3)return {l:'Mendung',i:'cloud'};
  if(code===45||code===48)return {l:'Berkabut',i:'cloud'};
  if(code>=51&&code<=57)return {l:'Gerimis',i:'rain'};
  if((code>=61&&code<=67)||(code>=80&&code<=82))return {l:'Hujan',i:'rain'};
  if(code>=95)return {l:'Hujan petir',i:'storm'};
  return {l:'Berawan',i:'cloud'};
}
var openSlot=0,delKey='',delTm=0,toastTm=0,saveTm=0,pendingPatch=null;
var st=null,stAt=0,cfg=null,lastAuto=0,needAuth=false;
var clkDraftD='',clkDraftT='';
function $(id){return document.getElementById(id);}
function p2(n){n=Math.floor(Math.max(0,n));return n<10?'0'+n:''+n;}
function clamp(v,a,b){return v<a?a:(v>b?b:v);}
function hdrs(json){
  var h={};
  if(json)h['Content-Type']='application/json';
  var t=localStorage.getItem('ks_tok')||'';
  if(t)h['X-Device-Token']=t;
  return h;
}
function toast(txt,ok){
  var el=$('toast');el.textContent=txt;
  el.className='toast show'+(ok?' ok':'');
  clearTimeout(toastTm);
  toastTm=setTimeout(function(){el.className='toast';},2200);
}
function on401(){
  if(needAuth)return;
  needAuth=true;
  $('authOv').className='ov show';
  $('tokIn').focus();
}
function saveTok(){
  localStorage.setItem('ks_tok',$('tokIn').value.trim());
  $('authOv').className='ov';
  needAuth=false;
  loadCfg();poll();
}
function inferUnit(ms){
  if(ms<1000||ms%1000!==0)return 'ms';
  if(ms>=3600000&&ms%3600000===0)return 'h';
  if(ms>=60000&&ms%60000===0)return 'm';
  if(ms>99000)return 'm';
  return 's';
}
function getUnit(u,ms){return UNITS[u]?u:inferUnit(ms);}
function toUnitVal(ms,u){
  var m=UNITS[u];
  var v=Math.round(ms/m.f);
  if(u==='ms')v=Math.round(v/100)*100;
  return clamp(v,m.min,m.max);
}
function fromUnitVal(v,u){
  var m=UNITS[u];
  var n=Number(v);
  if(isNaN(n))n=m.min;
  n=u==='ms'?Math.round(n/100)*100:Math.round(n);
  return clamp(n,m.min,m.max)*m.f;
}
function fmtDur(ms,u){
  u=getUnit(u,ms);
  return toUnitVal(ms,u)+' '+UNITS[u].s;
}
function fmtCd(ms,sub){
  ms=Math.max(0,ms||0);
  if(sub){
    var ts=Math.floor(ms/1000),d=Math.floor((ms%1000)/100);
    return p2(Math.floor(ts/60))+':'+p2(ts%60)+'.'+d;
  }
  var s=Math.ceil(ms/1000);
  var h=Math.floor(s/3600),m=Math.floor((s%3600)/60),sc=s%60;
  return h>0?(p2(h)+':'+p2(m)+':'+p2(sc)):(p2(m)+':'+p2(sc));
}
function minToStr(m){m=((m%1440)+1440)%1440;return p2(Math.floor(m/60))+':'+p2(m%60);}
function strToMin(s){var p=(s||'00:00').split(':');return clamp(parseInt(p[0],10)||0,0,23)*60+clamp(parseInt(p[1],10)||0,0,59);}
function localEpoch(d){
  return Math.floor(Date.UTC(d.getFullYear(),d.getMonth(),d.getDate(),d.getHours(),d.getMinutes(),d.getSeconds())/1000);
}
function nowRtc(){
  var d=new Date();
  return {year:d.getFullYear(),month:d.getMonth()+1,day:d.getDate(),hour:d.getHours(),minute:d.getMinutes(),second:d.getSeconds()};
}
function fmtDateShort(iso){
  if(!iso)return '----';
  var p=iso.split('-');
  return p.length===3?(p[2]+'/'+p[1]+'/'+p[0]):iso;
}
function fmtDateLong(iso){
  if(!iso)return '----';
  var p=iso.split('-');
  if(p.length!==3)return iso;
  var y=parseInt(p[0],10),mo=parseInt(p[1],10)-1,da=parseInt(p[2],10);
  var dt=new Date(y,mo,da);
  return DAYS[dt.getDay()]+', '+da+' '+MONTHS[mo]+' '+y;
}
function isDesk(){return window.innerWidth>=840;}
function activeView(){return (isDesk()&&view==='home')?'dash':view;}
function go(v){
  view=v;openSlot=0;delKey='';
  if(v==='clock'&&st){clkDraftD=st.date||'';clkDraftT=st.rtc||'';}
  renderShell();
  renderMain();
  updateLive();
  window.scrollTo(0,0);
}
function renderShell(){
  var av=activeView(),desk=isDesk();
  $('side').className=(desk||av==='home')?'side':'side hide';
  $('main').className=(desk||av!=='home')?'main':'main hide';
  var ids=['main','climate','lamp','cold','water','clock'];
  var cls={main:'t-cy',climate:'t-am',lamp:'t-yl',cold:'t-sk',water:'t-em',clock:'t-vi'};
  for(var i=0;i<ids.length;i++){
    var k=ids[i];
    $('tl-'+k).className='tile '+cls[k]+((desk&&av===k)?' act':'');
  }
}
window.addEventListener('resize',function(){
  var wasHome=view==='home';
  renderShell();
  if(isDesk()&&wasHome&&!$('main').innerHTML)renderMain();
});
function queueSave(key,val,delay){
  if(!pendingPatch)pendingPatch={};
  pendingPatch[key]=val;
  clearTimeout(saveTm);
  saveTm=setTimeout(flushSave,delay||0);
}
async function flushSave(){
  var body=pendingPatch;pendingPatch=null;
  if(!body)return;
  try{
    var r=await fetch('/api/config',{method:'POST',headers:hdrs(true),body:JSON.stringify(body)});
    if(r.status===401){on401();return;}
    if(!r.ok){toast('Gagal menyimpan',false);return;}
    toast('Tersimpan otomatis',true);
    poll();
  }catch(e){toast('Koneksi terputus',false);}
}
async function postRtc(payload,msg){
  try{
    var r=await fetch('/api/rtc',{method:'POST',headers:hdrs(true),body:JSON.stringify(payload)});
    if(r.status===401){on401();return;}
    if(!r.ok){toast('Gagal atur jam',false);return;}
    if(msg)toast(msg,true);
    poll();
  }catch(e){toast('Gagal kirim jam',false);}
}
async function loadCfg(){
  try{
    var r=await fetch('/api/config',{headers:hdrs(false)});
    if(r.status===401){on401();return;}
    if(!r.ok)return;
    cfg=await r.json();
    if(activeView()!=='home')renderMain();
  }catch(e){}
}
async function poll(){
  try{
    var r=await fetch('/api/status',{headers:hdrs(false)});
    if(r.status===401){on401();return;}
    if(!r.ok)return;
    st=await r.json();
    stAt=Date.now();
    if(cfg&&typeof st.autoRtc==='boolean')cfg.autoRtc=st.autoRtc;
    if(activeView()==='clock'&&st.autoRtc){
      var cd=$('ckD'),ct=$('ckT');
      if(cd&&document.activeElement!==cd)cd.value=st.date||'';
      if(ct&&document.activeElement!==ct)ct.value=st.rtc||'';
    }
    checkAutoSync();
    updateLive();
  }catch(e){}
}
function checkAutoSync(){
  if(!st||!st.autoRtc||typeof st.epoch!=='number')return;
  if(Date.now()-lastAuto<15000)return;
  if(Math.abs(localEpoch(new Date())-st.epoch)<3)return;
  lastAuto=Date.now();
  var p=nowRtc();p.autoRtc=true;
  postRtc(p,'Jam disamakan dengan HP');
}
document.addEventListener('visibilitychange',function(){
  if(!document.hidden){poll();checkAutoSync();}
});
function interpRem(rt){
  if(!rt)return 0;
  if(rt.st!=='on'&&rt.st!=='pause')return 0;
  var el=Math.max(0,Date.now()-stAt);
  return Math.max(0,(rt.rem||0)-el);
}
function tileTimerText(rt){
  if(!rt)return '--';
  if(rt.st==='off')return 'Mati';
  if(rt.st==='fon')return 'Paksa ON';
  if(rt.st==='foff')return 'Paksa OFF';
  if(rt.st==='wait')return 'Siaga';
  if(rt.st==='steady')return 'Nyala';
  return (rt.st==='on'?'ON ':'OFF ')+fmtCd(interpRem(rt),rt.sub);
}
function setRelay(k,on){
  $('rd-'+k).className='dot'+(on?' on':'');
  var t=$('rt-'+k);t.className=on?'son':'soff';t.textContent=on?'ON':'OFF';
}
function updateLive(){
  if(!st)return;
  $('tClk').textContent=st.rtc||'--:--:--';
  $('tDt').textContent=fmtDateShort(st.date)+(st.autoRtc?' · Auto HP':'');
  $('tIp').textContent=st.ip||'';
  $('rtcBadge').textContent=st.rtcOk?'RTC OK':'RTC Cadangan';
  var r=st.relays||{};
  setRelay('timer',!!r.timer);
  setRelay('temp',!!r.temp);
  setRelay('humidity',!!r.humidity);
  setRelay('lamp',!!r.lamp);
  setRelay('cold',!!r.cold);
  setRelay('water',!!r.water);
  var rts=st.rt||{};
  $('td-main').className='tdot'+(r.timer?' on':'');
  $('ts-main').textContent=tileTimerText(rts.m1);
  $('td-climate').className='tdot'+((r.temp||r.humidity)?' on':'');
  $('ts-climate').textContent=Number(st.temp||0).toFixed(1)+' C';
  $('td-lamp').className='tdot'+(r.lamp?' on':'');
  $('ts-lamp').textContent=tileTimerText(rts.m3);
  $('td-cold').className='tdot'+(r.cold?' on':'');
  $('ts-cold').textContent=Number(st.cold||0).toFixed(1)+' C';
  $('td-water').className='tdot'+(r.water?' on':'');
  $('ts-water').textContent=tileTimerText(rts.m5);
  $('td-clock').className='tdot'+(st.autoRtc?' au':'');
  $('ts-clock').textContent=st.autoRtc?'Auto HP':'Manual';
  var av=activeView();
  if(av==='dash'){updateDash();}
  else if(TMETA[av]){
    var rt=rts[TMETA[av].rt];
    var se=$('lcdSt'),ne=$('lcdNum'),be=$('lcdBar'),ce=$('lcdCyc'),t1=$('lcdT1'),t2=$('lcdT2');
    if(rt&&se&&ne){
      var label='NONAKTIF',cls='of',txt='--:--',pct=0;
      if(rt.st==='on'){label='NYALA (ON)';cls='on';var rm=interpRem(rt);txt=fmtCd(rm,rt.sub);pct=rt.onMs>0?clamp((1-rm/rt.onMs)*100,0,100):0;}
      else if(rt.st==='pause'){label='JEDA MATI (OFF)';cls='pa';var rm2=interpRem(rt);txt=fmtCd(rm2,rt.sub);pct=rt.offMs>0?clamp((1-rm2/rt.offMs)*100,0,100):0;}
      else if(rt.st==='steady'){label='NYALA TERUS';cls='on';txt='ON';pct=100;}
      else if(rt.st==='wait'){label='MENUNGGU JADWAL';cls='of';txt='SIAGA';pct=0;}
      else if(rt.st==='fon'){label='PAKSA ON';cls='fo';txt='ON';pct=100;}
      else if(rt.st==='foff'){label='PAKSA OFF';cls='of';txt='OFF';pct=0;}
      se.className='lcdst '+cls;se.textContent=label;
      ne.className='lcdnum tn '+(cls==='fo'?'on':cls);ne.textContent=txt;
      be.className='barf'+(cls==='on'||cls==='fo'?' on':(cls==='pa'?' pa':''));
      be.style.width=pct.toFixed(1)+'%';
      ce.textContent='Siklus: '+(rt.cyc||0);
      t1.textContent=rt.onMs>0?fmtDur(rt.onMs,null):'--';
      t2.textContent=rt.offMs>0?fmtDur(rt.offMs,null):'Terus';
    }
  }else if(av==='climate'){
    var sv=$('clT'),hv=$('clH'),sr=$('clTr'),hr=$('clHr');
    if(sv)sv.textContent=Number(st.temp||0).toFixed(1)+' C';
    if(hv)hv.textContent=Math.round(Number(st.hum||0))+' %';
    if(sr){sr.className=r.temp?'son':'soff';sr.textContent=r.temp?'ON':'OFF';}
    if(hr){hr.className=r.humidity?'son':'soff';hr.textContent=r.humidity?'ON':'OFF';}
  }else if(av==='cold'){
    var cv=$('coV'),cr=$('coR');
    if(cv)cv.textContent=Number(st.cold||0).toFixed(1)+' C';
    if(cr){cr.className=r.cold?'son':'soff';cr.textContent=r.cold?'ON':'OFF';}
  }else if(av==='clock'){
    var bv=$('ckBig'),bd=$('ckLong'),bs=$('ckStat');
    if(bv)bv.textContent=st.rtc||'--:--:--';
    if(bd)bd.textContent=fmtDateLong(st.date);
    if(bs)bs.textContent=(st.autoRtc?'Sinkron otomatis sesuai HP':'Mode manual')+' · '+(st.rtcOk?'RTC OK':'Cadangan');
  }
}
function swHtml(on,act){
  return '<button type="button" class="sw'+(on?' on':'')+'" aria-pressed="'+(on?'true':'false')+'" onclick="'+act+'"></button>';
}
function durBox(k,i,side,ms,unit,enabled){
  var isOff=side==='off';
  var u=getUnit(unit,ms>0?ms:1000);
  var m=UNITS[u];
  var val=toUnitVal(ms>0?ms:1000,u);
  var ac=isOff?' am':'';
  var h='<div class="opt"><div class="opthd"><span class="optt'+ac+'">'+(isOff?'2 · Relay Mati (OFF)':'1 · Relay Nyala (ON)')+'</span>';
  if(isOff)h+='<span style="display:flex;align-items:center;gap:6px;font-size:11px;color:#94A3B8">Jeda Mati '+swHtml(enabled,'togFf(&quot;'+k+'&quot;,'+i+')')+'</span>';
  h+='</div>';
  if(isOff&&!enabled){
    h+='<div class="rsub">Relay nyala terus tanpa jeda mati.</div></div>';
    return h;
  }
  h+='<div class="units">';
  for(var j=0;j<UKEYS.length;j++){
    var uk=UKEYS[j];
    h+='<button type="button" class="'+(uk===u?'act'+ac:'')+'" onclick="setUnit(&quot;'+k+'&quot;,'+i+',&quot;'+side+'&quot;,&quot;'+uk+'&quot;)">'+UNITS[uk].l+'</button>';
  }
  h+='</div><div class="stp">';
  h+='<button type="button" onclick="stepDur(&quot;'+k+'&quot;,'+i+',&quot;'+side+'&quot;,-1)">-</button>';
  h+='<input type="number" inputmode="numeric" class="tn" id="du-'+side+'-'+i+'" min="'+m.min+'" max="'+m.max+'" step="'+m.step+'" value="'+val+'" oninput="inpDur(&quot;'+k+'&quot;,'+i+',&quot;'+side+'&quot;,this)" onblur="blurDur(&quot;'+k+'&quot;,'+i+',&quot;'+side+'&quot;,this)">';
  h+='<button type="button" onclick="stepDur(&quot;'+k+'&quot;,'+i+',&quot;'+side+'&quot;,1)">+</button>';
  h+='<span class="stpu">'+m.s+'</span></div></div>';
  return h;
}
function slotSum(s){
  var sch=s.useSchedule?(minToStr(s.startMin)+'-'+minToStr(s.endMin)):'24 jam';
  var onT='ON '+fmtDur(s.onMs,s.onUnit);
  var offT=(s.useFlipFlop&&s.offMs>0)?('OFF '+fmtDur(s.offMs,s.offUnit)):'Terus';
  return sch+' · '+onT+' / '+offT;
}
function renderTimer(k){
  var t=cfg[k],meta=TMETA[k];
  var h='<div class="vhdr"><div class="vhl"><button class="ghost backbtn" onclick="go(&quot;home&quot;)">&lt; Menu</button><div><div class="vtitle">'+meta.title+'</div><div class="vsub">'+meta.ssr+' · DH48S-S</div></div></div>'+swHtml(t.enabled,'togT(&quot;'+k+'&quot;)')+'</div>';
  h+='<div class="lcd"><div class="lcdtop"><span class="lcdst of" id="lcdSt">--</span><span class="tn" id="lcdCyc">Siklus: 0</span></div>';
  h+='<div class="lcdnum tn of" id="lcdNum">--:--</div>';
  h+='<div class="bar"><div class="barf" id="lcdBar"></div></div>';
  h+='<div class="lcdbot"><span>T1 ON: <b class="tn" id="lcdT1">--</b></span><span>T2 OFF: <b class="tn" id="lcdT2">--</b></span></div></div>';
  if(t.enabled){
    h+='<div class="seg">';
    h+='<button class="'+(t.override==='auto'?'act':'')+'" onclick="setOv(&quot;'+k+'&quot;,&quot;auto&quot;)">Otomatis</button>';
    h+='<button class="'+(t.override==='on'?'act g':'')+'" onclick="setOv(&quot;'+k+'&quot;,&quot;on&quot;)">Paksa ON</button>';
    h+='<button class="'+(t.override==='off'?'act r':'')+'" onclick="setOv(&quot;'+k+'&quot;,&quot;off&quot;)">Paksa OFF</button>';
    h+='</div>';
  }
  var slots=t.slots||[];
  for(var i=0;i<slots.length;i++){
    var s=slots[i],op=openSlot===i,dk=k+':'+i;
    h+='<div class="slot"><div class="slhd" onclick="openSlot='+(op?-1:i)+';delKey=&quot;&quot;;renderMain()">';
    h+='<div class="slinfo"><div class="slt">Sesi '+(i+1)+'</div><div class="sls tn" id="ss-'+i+'">'+slotSum(s)+'</div></div>';
    h+='<div onclick="event.stopPropagation()">'+swHtml(s.enabled,'togS(&quot;'+k+'&quot;,'+i+')')+'</div></div>';
    if(op){
      h+='<div class="slbd">';
      h+='<div class="row'+(s.useSchedule?'':' rowb')+'"><div><div class="rtit">Pakai Jadwal Jam</div><div class="rsub">Aktif hanya pada jam tertentu</div></div>'+swHtml(s.useSchedule,'togSch(&quot;'+k+'&quot;,'+i+')')+'</div>';
      if(s.useSchedule){
        h+='<div class="g2"><div class="field"><label>Mulai</label><input type="time" value="'+minToStr(s.startMin)+'" onchange="setTm(&quot;'+k+'&quot;,'+i+',0,this.value)"></div>';
        h+='<div class="field"><label>Sampai</label><input type="time" value="'+minToStr(s.endMin)+'" onchange="setTm(&quot;'+k+'&quot;,'+i+',1,this.value)"></div></div>';
      }
      h+=durBox(k,i,'on',s.onMs,s.onUnit,true);
      h+=durBox(k,i,'off',s.offMs,s.offUnit,s.useFlipFlop);
      h+='<div class="pre">';
      h+='<button onclick="preset(&quot;'+k+'&quot;,'+i+',500,500,&quot;ms&quot;,&quot;ms&quot;,1)">0,5d / 0,5d</button>';
      h+='<button onclick="preset(&quot;'+k+'&quot;,'+i+',5000,5000,&quot;s&quot;,&quot;s&quot;,1)">5d / 5d</button>';
      h+='<button onclick="preset(&quot;'+k+'&quot;,'+i+',10000,20000,&quot;s&quot;,&quot;s&quot;,1)">10d / 20d</button>';
      h+='<button onclick="preset(&quot;'+k+'&quot;,'+i+',300000,900000,&quot;m&quot;,&quot;m&quot;,1)">5m / 15m</button>';
      h+='<button onclick="preset(&quot;'+k+'&quot;,'+i+',60000,0,&quot;m&quot;,&quot;s&quot;,0)">Terus</button>';
      h+='</div>';
      h+='<div class="slft"><button class="dan'+(delKey===dk?' arm':'')+'" onclick="delS(&quot;'+k+'&quot;,'+i+')">'+(delKey===dk?'Tap lagi untuk hapus':'Hapus Jadwal')+'</button></div>';
      h+='</div>';
    }
    h+='</div>';
  }
  if(slots.length<6)h+='<button class="full" onclick="addS(&quot;'+k+'&quot;)">+ Tambah Sesi ('+slots.length+'/6)</button>';
  return h;
}
function renderClimate(){
  var tc=cfg.temp,hc=cfg.humidity;
  var h='<div class="vhdr"><div class="vhl"><button class="ghost backbtn" onclick="go(&quot;home&quot;)">&lt; Menu</button><div><div class="vtitle">Suhu &amp; Kelembaban</div><div class="vsub">SSR2 Suhu · SSR3 Lembab</div></div></div></div>';
  h+='<div class="sensgrid">';
  h+='<div class="sens"><div class="lbl"><span>Suhu</span><span id="clTr" class="soff">OFF</span></div><div class="sensv am tn" id="clT">-- C</div><div class="rsub">SSR2</div></div>';
  h+='<div class="sens"><div class="lbl"><span>Kelembaban</span><span id="clHr" class="soff">OFF</span></div><div class="sensv cy tn" id="clH">-- %</div><div class="rsub">SSR3</div></div>';
  h+='</div>';
  h+='<div class="card"><div class="row'+(tc.enabled?' rowb':'')+'" style="padding-top:0"><div><div class="rtit">Kontrol Suhu</div><div class="rsub">Nyalakan relay saat melewati batas</div></div>'+swHtml(tc.enabled,'togC(&quot;temp&quot;)')+'</div>';
  if(tc.enabled){
    h+='<div class="row rowb"><span class="rtit">Suhu ON</span><div class="cstep"><button onclick="stepC(&quot;temp&quot;,&quot;on&quot;,-0.5)">-</button><span class="cv tn">'+Number(tc.on).toFixed(1)+' C</span><button onclick="stepC(&quot;temp&quot;,&quot;on&quot;,0.5)">+</button></div></div>';
    h+='<div class="row" style="padding-bottom:0"><span class="rtit">Suhu OFF</span><div class="cstep"><button onclick="stepC(&quot;temp&quot;,&quot;off&quot;,-0.5)">-</button><span class="cv tn">'+Number(tc.off).toFixed(1)+' C</span><button onclick="stepC(&quot;temp&quot;,&quot;off&quot;,0.5)">+</button></div></div>';
  }
  h+='</div>';
  h+='<div class="card"><div class="row'+(hc.enabled?' rowb':'')+'" style="padding-top:0"><div><div class="rtit">Kontrol Kelembaban</div><div class="rsub">Nyalakan relay sesuai batas %RH</div></div>'+swHtml(hc.enabled,'togC(&quot;humidity&quot;)')+'</div>';
  if(hc.enabled){
    h+='<div class="row rowb"><span class="rtit">Lembab ON</span><div class="cstep"><button onclick="stepC(&quot;humidity&quot;,&quot;on&quot;,-1)">-</button><span class="cv tn">'+Math.round(hc.on)+' %</span><button onclick="stepC(&quot;humidity&quot;,&quot;on&quot;,1)">+</button></div></div>';
    h+='<div class="row" style="padding-bottom:0"><span class="rtit">Lembab OFF</span><div class="cstep"><button onclick="stepC(&quot;humidity&quot;,&quot;off&quot;,-1)">-</button><span class="cv tn">'+Math.round(hc.off)+' %</span><button onclick="stepC(&quot;humidity&quot;,&quot;off&quot;,1)">+</button></div></div>';
  }
  h+='</div>';
  return h;
}
function renderCold(){
  var c=cfg.cold;
  var h='<div class="vhdr"><div class="vhl"><button class="ghost backbtn" onclick="go(&quot;home&quot;)">&lt; Menu</button><div><div class="vtitle">Suhu Dingin</div><div class="vsub">DS18B20 · SSR5</div></div></div>'+swHtml(c.enabled,'togC(&quot;cold&quot;)')+'</div>';
  h+='<div class="sens" style="margin-bottom:12px"><div class="lbl"><span>Suhu DS18B20</span><span id="coR" class="soff">OFF</span></div><div class="sensv sk tn" style="font-size:36px" id="coV">-- C</div></div>';
  if(c.enabled){
    h+='<div class="card">';
    h+='<div class="row rowb" style="padding-top:0"><span class="rtit">Batas ON</span><div class="cstep"><button onclick="stepC(&quot;cold&quot;,&quot;on&quot;,-0.5)">-</button><span class="cv tn">'+Number(c.on).toFixed(1)+' C</span><button onclick="stepC(&quot;cold&quot;,&quot;on&quot;,0.5)">+</button></div></div>';
    h+='<div class="row rowb"><span class="rtit">Batas OFF</span><div class="cstep"><button onclick="stepC(&quot;cold&quot;,&quot;off&quot;,-0.5)">-</button><span class="cv tn">'+Number(c.off).toFixed(1)+' C</span><button onclick="stepC(&quot;cold&quot;,&quot;off&quot;,0.5)">+</button></div></div>';
    h+='<div style="padding-top:11px"><div class="rsub" style="margin-bottom:6px">Mode Output SSR5</div><div class="seg" style="margin-bottom:0">';
    h+='<button class="'+(c.override==='auto'?'act':'')+'" onclick="setCOv(&quot;auto&quot;)">Otomatis</button>';
    h+='<button class="'+(c.override==='on'?'act g':'')+'" onclick="setCOv(&quot;on&quot;)">Paksa ON</button>';
    h+='<button class="'+(c.override==='off'?'act r':'')+'" onclick="setCOv(&quot;off&quot;)">Paksa OFF</button>';
    h+='</div></div></div>';
  }
  return h;
}
function renderClock(){
  var au=st?!!st.autoRtc:(cfg?!!cfg.autoRtc:true);
  var dv=clkDraftD||(st?st.date:'');
  var tv=clkDraftT||(st?st.rtc:'');
  var h='<div class="vhdr"><div class="vhl"><button class="ghost backbtn" onclick="go(&quot;home&quot;)">&lt; Menu</button><div><div class="vtitle">Jam &amp; Tanggal</div><div class="vsub">RTC DS3231 ESP32</div></div></div></div>';
  h+='<div class="lcd"><div class="lcdtop"><span id="ckStat">--</span></div>';
  h+='<div class="lcdnum tn" id="ckBig" style="font-size:38px">--:--:--</div>';
  h+='<div style="text-align:center;font-size:13px;color:#94A3B8" id="ckLong">----</div></div>';
  h+='<div class="card"><div class="row" style="padding-top:0"><div><div class="rtit">Jam otomatis sesuai HP</div><div class="rsub">Samakan jam ESP32 saat dibuka dari HP</div></div>'+swHtml(au,'togAuto()')+'</div>';
  h+='<button class="pri full" onclick="syncNow()">Sinkron Sekarang</button></div>';
  h+='<div class="card'+(au?' dim':'')+'"><div class="lbl"><span>Atur Jam Manual</span></div>';
  if(au)h+='<div class="rsub" style="margin-bottom:8px">Menyimpan jam manual akan mematikan mode otomatis.</div>';
  h+='<div class="g2"><div class="field"><label>Tanggal</label><input id="ckD" type="date" value="'+dv+'" onchange="clkDraftD=this.value"></div>';
  h+='<div class="field"><label>Waktu</label><input id="ckT" type="time" step="1" value="'+tv+'" onchange="clkDraftT=this.value"></div></div>';
  h+='<button class="full" onclick="saveManClk()">Simpan Jam Manual</button></div>';
  h+='<div class="card"><a class="wbtn" style="width:100%;height:42px" href="/wifi">Pengaturan Wi-Fi &amp; MQTT</a></div>';
  return h;
}
var DCH=[
  {v:'main',s:'Timer',t:'Timer Utama',o:'SSR1'},
  {v:'climate',s:'Suhu',t:'Suhu & Lembab',o:'SSR2-3'},
  {v:'lamp',s:'Lampu',t:'Timer Lampu',o:'SSR4'},
  {v:'cold',s:'Dingin',t:'Sensor Dingin',o:'SSR5'},
  {v:'water',s:'Air',t:'Timer Air',o:'SSR6'}
];
function dashTimerInfo(rt){
  if(!rt)return {val:'--',st:'OFF',c:'of',on:false};
  if(rt.st==='off')return {val:'Nonaktif',st:'OFF',c:'of',on:false};
  if(rt.st==='fon')return {val:'Paksa ON',st:'ON',c:'on',on:true};
  if(rt.st==='foff')return {val:'Paksa OFF',st:'OFF',c:'of',on:false};
  if(rt.st==='wait')return {val:'Siaga',st:'SIAGA',c:'pa',on:false};
  if(rt.st==='steady')return {val:'Nyala terus',st:'ON',c:'on',on:true};
  if(rt.st==='on')return {val:fmtCd(interpRem(rt),rt.sub),st:'ON',c:'on',on:true};
  return {val:fmtCd(interpRem(rt),rt.sub),st:'OFF',c:'of',on:false};
}
function pickDash(i){
  dashManAt=Date.now();
  dashIdx=((i%5)+5)%5;
  if(st)updateDash();
}
function renderDash(){
  var h='<div class="dash"><div class="rbstrip" style="height:2.5px"></div><div class="dashb">';
  h+='<div class="dtop"><button class="locbtn" onclick="openLoc()"><span id="dCity">Pilih lokasi</span><b>Ubah</b></button>';
  h+='<button style="height:36px;font-size:12px" onclick="go(&quot;clock&quot;)">Atur Jam</button></div>';
  h+='<div class="dhero"><div><div class="dclk tn" id="dClk">--:--:--</div><div class="ddt" id="dDt">----</div></div>';
  h+='<button class="dwx" onclick="openLoc()"><span class="dwxico" id="dWxIco">'+WX_SVG.cloud+'</span>';
  h+='<div><div class="dwxv tn" id="dWxT">-- C</div><div class="dwxl" id="dWxL">Ketuk pilih lokasi</div><div class="dwxh tn" id="dWxH"></div></div></button></div>';
  h+='<div class="rbframe"><div class="rbin">';
  h+='<div class="dspot"><button class="nav" aria-label="Sebelumnya" onclick="pickDash(dashIdx-1)">&lsaquo;</button>';
  h+='<button class="dmid" id="dMid" onclick="go(DCH[dashIdx].v)"><div><div class="rbtxt" style="font-size:15px;font-weight:800" id="dName">Timer Utama</div><div class="rsub" id="dSsr">SSR1</div></div>';
  h+='<div style="display:flex;align-items:baseline;gap:8px;margin-left:auto"><span class="dval tn" id="dVal">--</span><span class="dst of" id="dSt">OFF</span></div></button>';
  h+='<button class="nav" aria-label="Berikutnya" onclick="pickDash(dashIdx+1)">&rsaquo;</button></div>';
  h+='<div class="dtabs">';
  for(var i=0;i<5;i++){
    h+='<button class="dtab'+(i===0?' act':'')+'" id="dTab-'+i+'" onclick="pickDash('+i+')"><span class="dot" id="dDot-'+i+'"></span>'+DCH[i].s+'<span class="ul'+(i===0?' rbstrip':'')+'" id="dUl-'+i+'"></span></button>';
  }
  h+='</div></div></div>';
  h+='<button class="pri menubtn backbtn" onclick="go(&quot;home&quot;)">MENU &middot; Timer &middot; Suhu &middot; Lampu &middot; Air</button>';
  h+='</div></div>';
  return h;
}
function updateDash(){
  if(!st||!$('dClk'))return;
  $('dClk').textContent=st.rtc||'--:--:--';
  $('dDt').textContent=fmtDateLong(st.date)+(st.autoRtc?' · Auto HP':'');
  var wx=st.wx||{};
  $('dCity').textContent=wx.city?wx.city:'Pilih lokasi';
  if(wx.ok){
    var wi=wxInfo(Number(wx.code||0),wx.day!==false);
    $('dWxIco').innerHTML=WX_SVG[wi.i]||WX_SVG.cloud;
    $('dWxT').textContent=Math.round(Number(wx.temp||0))+' C';
    $('dWxL').textContent=wi.l;
    $('dWxH').textContent='Kelembaban '+Math.round(Number(wx.hum||0))+'%';
  }else{
    $('dWxIco').innerHTML=WX_SVG.cloud;
    $('dWxT').textContent='-- C';
    $('dWxL').textContent=wx.city?'Memuat cuaca...':'Ketuk pilih lokasi';
    $('dWxH').textContent='';
  }
  var r=st.relays||{},rts=st.rt||{};
  var items=[
    dashTimerInfo(rts.m1),
    {val:Number(st.temp||0).toFixed(1)+' C · '+Math.round(Number(st.hum||0))+'%',st:(r.temp||r.humidity)?'ON':'OK',c:(r.temp||r.humidity)?'on':'pa',on:!!(r.temp||r.humidity)},
    dashTimerInfo(rts.m3),
    {val:Number(st.cold||0).toFixed(1)+' C',st:r.cold?'ON':'OFF',c:r.cold?'on':'of',on:!!r.cold},
    dashTimerInfo(rts.m5)
  ];
  var cur=items[dashIdx],meta=DCH[dashIdx];
  $('dName').textContent=meta.t;
  $('dSsr').textContent=meta.o;
  $('dVal').textContent=cur.val;
  var se=$('dSt');se.textContent=cur.st;se.className='dst '+cur.c;
  for(var i=0;i<5;i++){
    var act=i===dashIdx;
    $('dTab-'+i).className='dtab'+(act?' act':'');
    $('dDot-'+i).className='dot'+(items[i].on?' on':'');
    $('dUl-'+i).className='ul'+(act?' rbstrip':'');
  }
}
function openLoc(){
  $('locIn').value='';
  $('locMsg').textContent='Pilih kota populer atau ketik nama kota Anda.';
  renderLocList(POP_CITIES);
  $('locOv').className='ov show';
}
function closeLoc(){$('locOv').className='ov';}
function renderLocList(arr){
  locList=arr||[];
  var box=$('locRes');
  while(box.firstChild)box.removeChild(box.firstChild);
  for(var i=0;i<locList.length;i++){
    (function(item){
      var b=document.createElement('button');
      b.type='button';
      b.className='locitem';
      var s1=document.createElement('span');
      s1.style.fontWeight='600';
      s1.textContent=item.n;
      var s2=document.createElement('span');
      s2.style.fontSize='11px';
      s2.style.color='#94A3B8';
      s2.textContent=item.r||'';
      b.appendChild(s1);
      b.appendChild(s2);
      b.onclick=function(){sendWeather({city:item.n,lat:item.la,lon:item.lo,auto:false},'Lokasi disimpan: '+item.n);};
      box.appendChild(b);
    })(locList[i]);
  }
}
function onLocInput(){
  var q=$('locIn').value.trim();
  clearTimeout(locTm);
  if(q.length<2){$('locMsg').textContent='Kota populer Indonesia:';renderLocList(POP_CITIES);return;}
  $('locMsg').textContent='Mencari kota...';
  locTm=setTimeout(function(){searchCity(q);},350);
}
async function searchCity(q){
  try{
    var r=await fetch('https://geocoding-api.open-meteo.com/v1/search?name='+encodeURIComponent(q)+'&count=6&language=id&format=json');
    if(!r.ok){$('locMsg').textContent='Gagal mencari (periksa internet HP).';return;}
    var d=await r.json();
    var res=d&&d.results?d.results:[];
    if(!res.length){$('locMsg').textContent='Kota tidak ditemukan.';renderLocList([]);return;}
    var out=[];
    for(var i=0;i<res.length;i++){
      var it=res[i];
      out.push({n:String(it.name||q),r:[it.admin1,it.country].filter(Boolean).join(', '),la:Number(it.latitude||0),lo:Number(it.longitude||0)});
    }
    $('locMsg').textContent='Ketuk kota untuk memilih:';
    renderLocList(out);
  }catch(e){$('locMsg').textContent='Butuh internet di HP untuk mencari kota.';}
}
function useGps(){
  if(!navigator.geolocation){$('locMsg').textContent='GPS butuh HTTPS. Gunakan Auto ESP32 atau pilih kota.';return;}
  $('locMsg').textContent='Membaca lokasi GPS...';
  navigator.geolocation.getCurrentPosition(function(pos){
    sendWeather({city:'Lokasi GPS',lat:pos.coords.latitude,lon:pos.coords.longitude,auto:true},'Lokasi GPS dikirim ke ESP32');
  },function(){
    $('locMsg').textContent='Izin GPS ditolak atau tidak tersedia di HTTP. Pakai Auto ESP32 atau pilih kota.';
  },{timeout:8000});
}
function useEspAuto(){
  sendWeather({auto:true},'ESP32 akan mendeteksi lokasi otomatis');
}
async function sendWeather(payload,msg){
  try{
    var r=await fetch('/api/weather',{method:'POST',headers:hdrs(true),body:JSON.stringify(payload)});
    if(r.status===401){on401();return;}
    if(!r.ok){toast('Gagal simpan lokasi',false);return;}
    closeLoc();
    toast(msg||'Lokasi tersimpan',true);
    poll();
    setTimeout(poll,3000);
  }catch(e){toast('Gagal kirim lokasi',false);}
}
function renderMain(){
  var av=activeView(),el=$('main');
  if(av==='home'){el.innerHTML='';return;}
  if(av==='dash'){el.innerHTML=renderDash();updateLive();return;}
  if(av==='clock'){el.innerHTML=renderClock();updateLive();return;}
  if(!cfg){el.innerHTML='<div class="card" style="text-align:center;color:#94A3B8">Memuat pengaturan...</div>';return;}
  if(TMETA[av])el.innerHTML=renderTimer(av);
  else if(av==='climate')el.innerHTML=renderClimate();
  else if(av==='cold')el.innerHTML=renderCold();
  updateLive();
}
function saveT(k,delay){queueSave(k,cfg[k],delay||0);}
function togT(k){cfg[k].enabled=!cfg[k].enabled;renderMain();saveT(k,0);}
function setOv(k,ov){cfg[k].override=ov;renderMain();saveT(k,0);}
function togS(k,i){cfg[k].slots[i].enabled=!cfg[k].slots[i].enabled;renderMain();saveT(k,0);}
function togSch(k,i){cfg[k].slots[i].useSchedule=!cfg[k].slots[i].useSchedule;renderMain();saveT(k,0);}
function setTm(k,i,end,v){
  if(end)cfg[k].slots[i].endMin=strToMin(v);
  else cfg[k].slots[i].startMin=strToMin(v);
  var se=$('ss-'+i);if(se)se.textContent=slotSum(cfg[k].slots[i]);
  saveT(k,0);
}
function togFf(k,i){
  var s=cfg[k].slots[i];
  s.useFlipFlop=!s.useFlipFlop;
  if(s.useFlipFlop&&(!s.offMs||s.offMs<100)){s.offMs=5000;s.offUnit='s';}
  if(!s.useFlipFlop)s.offMs=0;
  renderMain();saveT(k,0);
}
function setUnit(k,i,side,u){
  var s=cfg[k].slots[i];
  var cur=side==='on'?s.onMs:(s.offMs||1000);
  var next=fromUnitVal(Math.round(cur/UNITS[u].f),u);
  if(side==='on'){s.onUnit=u;s.onMs=next;}
  else{s.offUnit=u;s.offMs=next;s.useFlipFlop=true;}
  renderMain();saveT(k,0);
}
function stepDur(k,i,side,dir){
  var s=cfg[k].slots[i];
  var cur=side==='on'?s.onMs:(s.offMs||1000);
  var u=getUnit(side==='on'?s.onUnit:s.offUnit,cur);
  var m=UNITS[u];
  var nv=clamp(toUnitVal(cur,u)+dir*m.step,m.min,m.max);
  var ms=nv*m.f;
  if(side==='on'){s.onUnit=u;s.onMs=ms;}
  else{s.offUnit=u;s.offMs=ms;s.useFlipFlop=true;}
  var inp=$('du-'+side+'-'+i);if(inp)inp.value=nv;
  var se=$('ss-'+i);if(se)se.textContent=slotSum(s);
  saveT(k,180);
}
function inpDur(k,i,side,el){
  var raw=el.value;if(raw==='')return;
  var n=Number(raw);if(isNaN(n))return;
  var s=cfg[k].slots[i];
  var cur=side==='on'?s.onMs:(s.offMs||1000);
  var u=getUnit(side==='on'?s.onUnit:s.offUnit,cur);
  var m=UNITS[u];
  if(n<m.min)return;
  var ms=fromUnitVal(n,u);
  if(side==='on'){s.onUnit=u;s.onMs=ms;}
  else{s.offUnit=u;s.offMs=ms;s.useFlipFlop=true;}
  var se=$('ss-'+i);if(se)se.textContent=slotSum(s);
  saveT(k,350);
}
function blurDur(k,i,side,el){
  var s=cfg[k].slots[i];
  var cur=side==='on'?s.onMs:(s.offMs||1000);
  var u=getUnit(side==='on'?s.onUnit:s.offUnit,cur);
  var ms=fromUnitVal(el.value,u);
  var nv=toUnitVal(ms,u);
  el.value=nv;
  if(side==='on'){s.onUnit=u;s.onMs=ms;}
  else{s.offUnit=u;s.offMs=ms;s.useFlipFlop=true;}
  var se=$('ss-'+i);if(se)se.textContent=slotSum(s);
  saveT(k,0);
}
function preset(k,i,onMs,offMs,onU,offU,ff){
  var s=cfg[k].slots[i];
  s.onMs=onMs;s.offMs=offMs;s.onUnit=onU;s.offUnit=offU;s.useFlipFlop=!!ff;
  renderMain();saveT(k,0);
}
function addS(k){
  var a=cfg[k].slots;if(a.length>=6)return;
  a.push({enabled:true,useSchedule:false,useFlipFlop:true,startMin:360,endMin:1080,onMs:5000,offMs:5000,onUnit:'s',offUnit:'s'});
  openSlot=a.length-1;renderMain();saveT(k,0);
}
function delS(k,i){
  var dk=k+':'+i;
  if(delKey!==dk){
    delKey=dk;renderMain();
    clearTimeout(delTm);
    delTm=setTimeout(function(){delKey='';renderMain();},4000);
    return;
  }
  delKey='';
  cfg[k].slots.splice(i,1);
  if(openSlot>=cfg[k].slots.length)openSlot=cfg[k].slots.length-1;
  renderMain();saveT(k,0);
}
function togC(k){cfg[k].enabled=!cfg[k].enabled;renderMain();queueSave(k,cfg[k],0);}
function stepC(k,f,d){
  var c=cfg[k];
  var v=Math.round((Number(c[f])+d)*10)/10;
  c[f]=k==='humidity'?clamp(v,0,100):clamp(v,-20,100);
  renderMain();queueSave(k,c,180);
}
function setCOv(ov){cfg.cold.override=ov;renderMain();queueSave('cold',cfg.cold,0);}
function togAuto(){
  var cur=st?!!st.autoRtc:(cfg?!!cfg.autoRtc:true);
  var next=!cur;
  if(st)st.autoRtc=next;
  if(cfg)cfg.autoRtc=next;
  renderMain();
  if(next){
    lastAuto=Date.now();
    var p=nowRtc();p.autoRtc=true;
    postRtc(p,'Jam disamakan dengan HP');
  }else{
    postRtc({autoRtc:false},'Mode jam manual');
  }
}
function syncNow(){
  lastAuto=Date.now();
  var p=nowRtc();
  if(st)p.autoRtc=!!st.autoRtc;
  postRtc(p,'Jam disamakan dengan HP');
}
function saveManClk(){
  var dv=$('ckD').value,tv=$('ckT').value;
  if(!dv||!tv){toast('Isi tanggal dan waktu dulu',false);return;}
  var dp=dv.split('-'),tp=tv.split(':');
  if(st)st.autoRtc=false;
  if(cfg)cfg.autoRtc=false;
  renderMain();
  postRtc({
    year:parseInt(dp[0],10),month:parseInt(dp[1],10),day:parseInt(dp[2],10),
    hour:parseInt(tp[0],10),minute:parseInt(tp[1],10),second:parseInt(tp[2]||'0',10),
    autoRtc:false
  },'Jam manual tersimpan');
}
renderShell();renderMain();loadCfg();poll();
setInterval(poll,1500);
setInterval(function(){if(st)updateLive();},120);
setInterval(function(){
  if(activeView()!=='dash')return;
  if(Date.now()-dashManAt<4000)return;
  dashIdx=(dashIdx+1)%5;
  if(st)updateDash();
},3200);
</script></body></html>
)rawliteral";

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  loadRtcFallback();
  rtcOk = rtc.begin();
  if (rtcOk && rtc.lostPower()) {
    if (rtcFallbackEpoch >= 1704067200UL) rtc.adjust(DateTime(rtcFallbackEpoch));
    else rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    saveRtcFallback(rtc.now().unixtime());
  }

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encPrevAB = ((uint8_t)digitalRead(ENC_CLK) << 1) | (uint8_t)digitalRead(ENC_DT);
  bool forceWifiSetup = (digitalRead(ENC_SW) == LOW);

#if USE_74HC595
  pinMode(SR_DATA, OUTPUT); pinMode(SR_CLK, OUTPUT); pinMode(SR_LATCH, OUTPUT);
#else
  for (uint8_t i = 0; i < 6; i++) pinMode(SSR_PINS[i], OUTPUT);
#endif

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  // Jika warna LCD tertukar (merah/biru) atau ada bintik di pinggir,
  // ganti INITR_BLACKTAB menjadi INITR_GREENTAB atau INITR_REDTAB.
  tft.initR(INITR_BLACKTAB);
  tft.setSPISpeed(27000000);
  tft.setRotation(TFT_ROTATION);
  tft.setTextWrap(false);

  dht.begin();
  coldSensor.begin();
  coldSensor.setResolution(10);
  coldSensor.setWaitForConversion(false);
  coldSensor.requestTemperatures();
  coldReqPending = true;
  lastColdReqMs = millis();
  loadConfig();
  loadWeatherLoc();
  DateTime bootNow = getNowSafe();
  uint16_t bootMin = bootNow.hour() * 60 + bootNow.minute();
  relays[0] = updateDh48(mainTimer, 0, bootMin);
  relays[1] = updateClimate(tempCh, curTemp);
  relays[2] = updateClimate(humCh, curHum);
  relays[3] = updateDh48(lampTimer, 0, bootMin);
  relays[4] = updateClimate(coldCh, curCold);
  relays[5] = updateDh48(waterTimer, 0, bootMin);
  writeRelays(true);

  connectWifiOrPortal(forceWifiSetup);

  const char* hdrs[] = { "X-Device-Token" };
  server.collectHeaders(hdrs, 1);
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", apMode ? WIFI_HTML : INDEX_HTML);
  });
  server.on("/app", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/wifi", HTTP_GET, []() { server.send_P(200, "text/html", WIFI_HTML); });
  server.on("/api/status", HTTP_OPTIONS, []() { sendCors(); server.send(204); });
  server.on("/api/config", HTTP_OPTIONS, []() { sendCors(); server.send(204); });
  server.on("/api/rtc", HTTP_OPTIONS, []() { sendCors(); server.send(204); });
  server.on("/api/weather", HTTP_OPTIONS, []() { sendCors(); server.send(204); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/config", HTTP_GET, handleConfigGet);
  server.on("/api/config", HTTP_POST, handleConfig);
  server.on("/api/rtc", HTTP_POST, handleRtcSet);
  server.on("/api/weather", HTTP_POST, handleWeatherSet);
  server.on("/api/wifi/scan", HTTP_GET, handleWifiScan);
  server.on("/api/wifi/save", HTTP_POST, handleWifiSave);
  server.on("/api/wifi/reset", HTTP_POST, handleWifiReset);
#if USE_MQTT
  server.on("/api/mqtt", HTTP_GET, handleMqttGet);
  server.on("/api/mqtt/save", HTTP_POST, handleMqttSave);
  setupMqttClient();
#endif
  server.onNotFound([]() {
    if (apMode) {
      server.sendHeader("Location", "http://192.168.4.1/wifi", true);
      server.send(302, "text/plain", "");
    } else {
      server.send(404, "text/plain", "Tidak ditemukan");
    }
  });
  server.begin();

  attachInterrupt(digitalPinToInterrupt(ENC_CLK), isrEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT), isrEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_SW), isrButton, FALLING);
  btnLatched = (digitalRead(ENC_SW) == LOW);
  btnLastChangeMs = millis();
  lastTickMs = millis();
  lastDashSwapMs = millis();
  lastRainbowMs = millis();
  drawLcd(true);
}

void loop() {
  if (apMode) dnsServer.processNextRequest();
  server.handleClient();
  if (pendingRestartMs > 0 && millis() >= pendingRestartMs) {
    ESP.restart();
  }
#if USE_MQTT
  pollMqtt();
#endif
  pollEncoder();
  pollWeather(false);

  unsigned long nowMs = millis();
  if ((nowMs - lastUiInputMs >= 2500UL) && (nowMs - lastSensorMs >= 4000UL)) {
    lastSensorMs = nowMs;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) curTemp = t;
    if (!isnan(h)) curHum = h;
    coldSensor.requestTemperatures();
    coldReqPending = true;
    lastColdReqMs = nowMs;
  }
  if (coldReqPending && (nowMs - lastColdReqMs >= 250)) {
    coldReqPending = false;
    float c = coldSensor.getTempCByIndex(0);
    if (c > -55.0f && c < 125.0f) {
      curCold = c;
      if (coldHistCount < 36) {
        coldHist[coldHistCount++] = c;
      } else {
        for (int i = 1; i < 36; i++) coldHist[i - 1] = coldHist[i];
        coldHist[35] = c;
      }
      coldHistVer++;
    }
  }

  // Simpan otomatis jika pengguna diam 1 detik saat sedang mengubah angka
  if (cfgDirty && (nowMs - cfgDirtyAt >= 1000UL) && (nowMs - lastUiInputMs >= 1000UL)) {
    saveConfig();
  }
  // Cadangkan jam RTC ke NVS tiap 10 menit (jaga-jaga jika baterai CR2032 habis)
  if (rtcOk && (nowMs - lastRtcBackupMs >= 600000UL)) {
    lastRtcBackupMs = nowMs;
    saveRtcFallback(getNowSafe().unixtime());
  }

  // Baca RTC DS3231 maksimal tiap 100ms agar bus I2C tidak terbebani
  static unsigned long lastRtcPollMs = 0;
  static uint16_t cachedNowMin = 0;
  static uint8_t cachedSec = 255;
  static bool rtcPolled = false;
  bool secChanged = false;
  bool subSecChanged = false;
  if (!rtcPolled || (nowMs - lastRtcPollMs >= 100UL)) {
    lastRtcPollMs = nowMs;
    rtcPolled = true;
    DateTime now = getNowSafe();
    cachedNowMin = now.hour() * 60 + now.minute();
    if (now.second() != cachedSec) {
      cachedSec = now.second();
      secChanged = (cachedSec != prevSec);
    }
    if (uiScreen == 1 && uiLevel == 0 && (activeMode == 1 || activeMode == 3 || activeMode == 5)) {
      Dh48Timer* mt = getTimerByMode(activeMode);
      if (mt->enabled && mt->overrideMode == 0 && mt->activeSlotIdx >= 0 && mt->activeSlotIdx < mt->slotCount) {
        FlipFlopSlot& msSlot = mt->slots[mt->activeSlotIdx];
        if (slotGetOffMs(msSlot) > 0 && slotIsSubSec(msSlot) && mt->remainingMs < 3600000UL) {
          uint32_t curTenth = (mt->remainingMs + 99UL) / 100UL;
          if (curTenth != prevMRem) subSecChanged = true;
        }
      }
    } else if (uiScreen == 3) {
      uint8_t ci = dashIdx % 5;
      if (ci == 0 || ci == 2 || ci == 4) {
        Dh48Timer* mt = (ci == 0) ? &mainTimer : ((ci == 2) ? &lampTimer : &waterTimer);
        if (mt->enabled && mt->overrideMode == 0 && mt->activeSlotIdx >= 0 && mt->activeSlotIdx < mt->slotCount) {
          FlipFlopSlot& msSlot = mt->slots[mt->activeSlotIdx];
          if (slotGetOffMs(msSlot) > 0 && slotIsSubSec(msSlot) && mt->remainingMs < 3600000UL) {
            subSecChanged = true;
          }
        }
      }
    }
  }

  // Tick timer presisi 10ms (mendukung 100ms / 500ms setengah detik)
  if (nowMs - lastTickMs >= 10UL) {
    uint32_t dtMs = (uint32_t)(nowMs - lastTickMs);
    lastTickMs = nowMs;
    relays[0] = updateDh48(mainTimer, dtMs, cachedNowMin);
    relays[1] = updateClimate(tempCh, curTemp);
    relays[2] = updateClimate(humCh, curHum);
    relays[3] = updateDh48(lampTimer, dtMs, cachedNowMin);
    relays[4] = updateClimate(coldCh, curCold);
    relays[5] = updateDh48(waterTimer, dtMs, cachedNowMin);
    writeRelays();
  }

  if (uiScreen == 3 && (nowMs - lastDashSwapMs >= 3200UL)) {
    lastDashSwapMs = nowMs;
    dashIdx = (uint8_t)((dashIdx + 1) % 5);
    needRedraw = true;
  }

  if (uiScreen == 4) {
    String nSig = buildNetStatusSig();
    if (nSig != prevNetSig) forceMenuRows = true;
  }
  uint8_t curMask = getRelayMask();
  bool relayChanged = (curMask != prevLoopRelayMask);
  if (needRedraw || relayChanged || secChanged || subSecChanged || forceMenuRows) {
    bool ev = needRedraw;
    needRedraw = false;
    prevLoopRelayMask = curMask;
    drawLcd(ev);
  }

  if (uiScreen == 3 && (nowMs - lastRainbowMs >= 75UL)) {
    lastRainbowMs = nowMs;
    rainbowPhase = (uint8_t)(rainbowPhase + 3);
    int w = tft.width();
    int h = tft.height();
    drawDashboardRainbow(w, h, w > h, rainbowPhase);
  }
}
