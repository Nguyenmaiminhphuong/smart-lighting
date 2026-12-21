/*
  SMART CLASSROOM LIGHT v2 - ESP32 + PIR (HC-SR501) + LD2410 + Relay + Nut nhan + Blynk (goi Free)

  Chuc nang:
  1) Tu dong bat den khi PIR hoac LD2410 phat hien co nguoi; tat sau OFF_DELAY giay khong con nguoi.
  2) Dashboard Blynk gon (8 datastream, tiet kiem tin nhan) + web dashboard cuc bo day du.
  3) Mat WiFi/Blynk van chay binh thuong (logic cam bien chay trong task rieng).
  4) Nut nhan vat ly (GPIO26 - GND): nhan NGAN = dao trang thai den (thu cong), GIU >= 1.5 giay = ve TU DONG.
  5) Che do thu cong tu het han: nut 30 phut | dashboard/web 60 phut | dashboard/web + mat Blynk 5 phut.
  6) Thong ke trong ngay (luu qua lan khoi dong lai): gio den bat, gio co nguoi, gio lang phi.
  7) Hieu chinh radar: tam xa (Blynk V12 va web), do nhay (chi web).
  8) Suc khoe thiet bi: uptime, WiFi RSSI, so lan khoi dong, ly do khoi dong lan truoc.
  9) Canh bao (Event Blynk): after_hours, light_too_long, radar_error, pir_stuck.

  DATASTREAM BLYNK (xem BLYNK_SETUP.md):
    V0  Dieu khien     Integer 0-2   0 = Tu dong, 1 = Bat (thu cong), 2 = Tat (thu cong)   [hai chieu]
    V2  Trang thai     Integer 0-3   0 = Trong-den tat, 1 = Trong-den bat, 2 = Co nguoi-den tat, 3 = Co nguoi-den bat
    V4  Thoi gian tre  Integer 5-1800 (giay)                                              [hai chieu]
    V6  Cam bien       Integer 0-3   0 = Khong, 1 = Chi PIR, 2 = Chi radar, 3 = Ca hai    (tat bang PUSH_SENSOR_SOURCE)
    V8  Nguon dieu khien Integer 0-2 0 = Tu dong, 1 = Nut vat ly, 2 = App Blynk / dashboard (ca web cuc bo)
    V9  Gio den bat hom nay        Double
    V12 Tam xa radar   Integer 1-8 (gate ~0.75 m)                                          [hai chieu]
    V13 Gio co nguoi hom nay       Double
    V14 Gio lang phi hom nay       Double  (den bat, phong trong, DA QUA thoi gian tre)
    V16 Suc khoe thiet bi          String

  Thay doi so voi ban 1:
    - Thong tin bi mat (token, WiFi, PIN) gom o dau file, de dien
    - Gop V1/V3/V5/V7/V11 -> V0 (3 trang thai) + V2 (4 trang thai); V6 gop PIR + radar; V8 = nguon dieu khien. 10 datastream.
    - Thong ke gui 15 phut/lan, suc khoe 6 gio/lan -> ~150-300 tin nhan/ngay/phong.
    - Khi ket noi lai Blynk: thiet bi la nguon su that (khong keo V0 cu tu cloud ve).
    - Doi che do qua ham co khoa (khong con race giua 2 core).
    - Web: PIN gui qua header X-Pin (khong nam tren URL), sai 5 lan khoa 1 phut.
    - "Lang phi" chi tinh phan vuot qua thoi gian tre.

  Thu vien (Library Manager): Blynk (Volodymyr Shymanskyy), ld2410 (ncmreynolds)

  Day noi (khong doi):
    PIR OUT      -> GPIO27        | PIR VCC -> 5V (VIN), GND -> GND
    LD2410 TX    -> GPIO16 (RX2)  | LD2410 RX <- GPIO17 (TX2)
    LD2410 VCC   -> 5V (VIN), GND -> GND
    Relay IN     -> GPIO23        | Relay VCC -> 5V, GND -> GND
    Nut nhan     -> mot chan GPIO26, chan cheo goc -> GND
*/

// =====================================================================
// ====== THONG TIN CAN DIEN (BI MAT - khong chia se file sau khi dien) ======
// =====================================================================
// Blynk: lay tu Blynk.Console -> Devices -> chon thiet bi -> Device Info

// =====================================================================

#define BLYNK_PRINT Serial
#define BLYNK_TEMPLATE_ID   "TMPL6N8UqTVXE"
#define BLYNK_TEMPLATE_NAME "Smart Classroom Light"
#define BLYNK_AUTH_TOKEN    "BZ4BS2RCK_AK7Luduj7_F8dZC3kO8C9D"   // token cu da bi lo -> tao token moi

// WiFi (chi WiFi 2.4 GHz)
#define SECRET_WIFI_SSID    "Kang Haerin"
#define SECRET_WIFI_PASS    "minh2222"

// PIN web dashboard cuc bo. Teacher: bat/tat den. Admin: them thoi gian tre + radar.
// Nen dung 6 chu so tro len. Nhap sai 5 lan -> khoa 1 phut.
#define SECRET_TEACHER_PIN  "246810"
#define SECRET_ADMIN_PIN    "135792"
// =====================================================
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <ld2410.h>
#include <Preferences.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <esp_system.h>
#include <time.h>
#include <math.h>

// ====== WIFI / TEN PHONG ======
const char WIFI_SSID[] = SECRET_WIFI_SSID;
const char WIFI_PASS[] = SECRET_WIFI_PASS;
const char ROOM_NAME[] = "Phong A101";   // moi phong: doi ROOM_NAME + BLYNK_AUTH_TOKEN

// ====== WEB DASHBOARD CUC BO ======
const bool ENABLE_WEB_DASHBOARD = true;
const char WEB_HOSTNAME[]    = "classroom-light";   // http://classroom-light.local/
const char WEB_TEACHER_PIN[] = SECRET_TEACHER_PIN;
const char WEB_ADMIN_PIN[]   = SECRET_ADMIN_PIN;
const uint8_t  PIN_MAX_FAILS = 5;
const uint32_t PIN_LOCK_MS   = 60UL * 1000UL;

// ====== CHAN KET NOI ======
const int PIN_PIR      = 27;
const int PIN_RELAY    = 23;
const int PIN_BUTTON   = 26;
const int PIN_RADAR_RX = 16;   // ESP32 RX <- LD2410 TX
const int PIN_RADAR_TX = 17;   // ESP32 TX -> LD2410 RX
const bool RELAY_ACTIVE_LOW = true;

// ====== THAM SO HOAT DONG ======
const uint32_t PIR_WARMUP_MS    = 30000;
const uint32_t DEFAULT_OFF_SEC  = 20;     // DEMO: 20 giay. Ban that: 600-900 (10-15 phut)
const uint32_t OFFLINE_REVERT_MS = 5UL * 60UL * 1000UL;
const uint32_t DASHBOARD_MANUAL_TIMEOUT_MS = 60UL * 60UL * 1000UL;  // 0 = khong het han
const uint32_t BUTTON_MANUAL_TIMEOUT_MS = 30UL * 60UL * 1000UL;
const uint32_t LONG_PRESS_MS = 1500;
const int OPEN_HOUR  = 6;
const int CLOSE_HOUR = 21;
const long GMT_OFFSET_SEC = 7 * 3600;

// ====== THONG KE ======
const float LAMP_POWER_W = 40.0f;         // chi dung tren web dashboard (kWh uoc tinh)
const uint32_t ENTRY_GAP_MS  = 60UL * 1000UL;
const uint32_t STATS_SAVE_MS = 5UL * 60UL * 1000UL;

// ====== NGAN SACH TIN NHAN BLYNK (goi Free: 100.000 tin/thang cho CA tai khoan) ======
const uint32_t STATS_PUSH_MS      = 30UL * 1000UL;      // V9/V13/V14. DEMO: dat 30000 de thay so chay
const uint32_t HEALTH_PUSH_MS     = 6UL * 60UL * 60UL * 1000UL; // V16 (ngoai ra gui khi ket noi lai / radar doi trang thai)
const uint32_t V2_MIN_INTERVAL_MS = 3000;                        // V2 toi da 1 tin / 3 giay (van luon gui gia tri moi nhat)
const bool     PUSH_SENSOR_SOURCE = true;                        // V6: cam bien nao dang phat hien. false = tat de tiet kiem tin nhan
const uint32_t V6_MIN_INTERVAL_MS = 5000;                        // V6 toi da 1 tin / 5 giay (PIR bat/tat nhieu hon radar)

// ====== TUY CHON THU VIEN LD2410 ======
#define RADAR_CALIBRATION 1
#define LD2410_GATE_SENS_MODE 0   // 0 = chi dat tam xa | 1 = setGateSensitivityThreshold | 2 = setGateSensitivity

// ====== CANH BAO ======
const uint32_t LIGHT_TOO_LONG_MS = 3UL * 60UL * 60UL * 1000UL;  // DEMO: 60000
const uint32_t RADAR_LOST_MS     = 60UL * 1000UL;
const uint32_t PIR_STUCK_MS      = 30UL * 60UL * 1000UL;

// ====== TRANG THAI DUNG CHUNG ======
// Che do (gManualMode, gManualCmd, gButtonManual, *StartMs) CHI doi qua modeSetAuto()/modeSetManual()
// hoac trong vung khoa gModeMux, vi duoc ghi tu 3 task tren 2 core.
portMUX_TYPE gModeMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool     gManualMode   = false;
volatile bool     gManualCmd    = false;
volatile bool     gButtonManual = false;
// Nguon cua che do thu cong (cung la gia tri V8)
enum : uint8_t { SRC_AUTO = 0, SRC_BUTTON = 1, SRC_APP = 2 };   // web cuc bo cung tinh la SRC_APP
volatile uint8_t  gManualSrc = SRC_AUTO;
const char *SRC_NAME[] = {"AUTO", "MANUAL (button)", "MANUAL (dashboard)"};
volatile uint32_t gDashManualStartMs   = 0;
volatile uint32_t gButtonManualStartMs = 0;

volatile bool     gPir        = false;
volatile bool     gRadar      = false;
volatile bool     gPresence   = false;
volatile bool     gLight      = false;
volatile uint32_t gOffDelaySec = DEFAULT_OFF_SEC;
volatile uint32_t gRemainSec  = 0;
volatile bool     gPushDelay  = false;   // web vua doi thoi gian tre -> day len V4
volatile bool     gForcePush  = true;    // gui lai toan bo sau khi ket noi
int      gLastV0 = -1;                   // gia tri V0 dashboard dang hien (chi dung trong loop task)
uint32_t lastBlynkOkMs = 0;

// Thong ke trong ngay
volatile uint32_t gLightOnSec  = 0;
volatile uint32_t gSwitchOns   = 0;
volatile uint32_t gOccupiedSec = 0;
volatile uint32_t gWasteSec    = 0;
volatile uint32_t gEntries     = 0;
volatile bool     gResetStatsReq = false;

// Hieu chinh radar
volatile uint8_t  gCfgRange = 8;
volatile uint8_t  gCfgSens  = 50;
volatile bool     gRadarCfgReq = false;
volatile uint32_t gRadarCfgReqMs = 0;
volatile uint8_t  gCfgRangeNow = 8;
volatile uint8_t  gCfgSensNow  = 50;

// Co canh bao
volatile bool gEvtLightTooLong = false;
volatile bool gEvtRadarLost    = false;
volatile bool gEvtPirStuck     = false;
volatile bool gRadarOkNow      = false;

// Suc khoe
uint32_t bootCount = 0;
const char *bootReason = "";

ld2410 radar;
BlynkTimer timer;
Preferences prefs;
int statsDayKey = 0;
int savedDayKey = -1;
uint32_t savedVals[5] = {0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF};

// ---------------------------------------------------------------
// DOI CHE DO (an toan giua cac task)
// ---------------------------------------------------------------
void modeSetAuto() {
  portENTER_CRITICAL(&gModeMux);
  gManualMode = false;
  gButtonManual = false;
  gManualSrc = SRC_AUTO;
  portEXIT_CRITICAL(&gModeMux);
}

// src: SRC_BUTTON hoac SRC_APP
void modeSetManual(bool on, uint8_t src) {
  bool byButton = (src == SRC_BUTTON);
  portENTER_CRITICAL(&gModeMux);
  uint32_t n = millis();
  gManualCmd = on;
  gButtonManual = byButton;
  gManualSrc = src;
  if (byButton) gButtonManualStartMs = n;
  else          gDashManualStartMs = n;
  gManualMode = true;            // dat CUOI cung, sau khi moc thoi gian da dung
  portEXIT_CRITICAL(&gModeMux);
}

// Gia tri V0: 0 = Tu dong, 1 = Bat (thu cong), 2 = Tat (thu cong)
int currentV0() {
  portENTER_CRITICAL(&gModeMux);
  int v = !gManualMode ? 0 : (gManualCmd ? 1 : 2);
  portEXIT_CRITICAL(&gModeMux);
  return v;
}

// ---------------------------------------------------------------
void setRelay(bool on) {
  bool level = RELAY_ACTIVE_LOW ? !on : on;
  digitalWrite(PIN_RELAY, level ? HIGH : LOW);
}

const char *resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_SW:        return "software reset";
    case ESP_RST_PANIC:     return "program error (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return "watchdog (hang)";
    case ESP_RST_BROWNOUT:  return "brownout (power dip)";
    case ESP_RST_EXT:       return "EN button / external reset";
    default:                return "other";
  }
}

// ---------------------------------------------------------------
// THONG KE: luu / doc NVS
// ---------------------------------------------------------------
void loadStats() {
  prefs.begin("stats", false);
  gLightOnSec  = prefs.getUInt("sec", 0);
  gSwitchOns   = prefs.getUInt("on", 0);
  gOccupiedSec = prefs.getUInt("occ", 0);
  gWasteSec    = prefs.getUInt("waste", 0);
  gEntries     = prefs.getUInt("ent", 0);
  statsDayKey  = prefs.getInt("day", 0);
  bootCount    = prefs.getUInt("boots", 0) + 1;
  prefs.putUInt("boots", bootCount);
  prefs.end();
  savedVals[0] = gLightOnSec;
  savedVals[1] = gSwitchOns;
  savedVals[2] = gOccupiedSec;
  savedVals[3] = gWasteSec;
  savedVals[4] = gEntries;
  savedDayKey = statsDayKey;
}

void saveStats() {
  uint32_t v[5] = {gLightOnSec, gSwitchOns, gOccupiedSec, gWasteSec, gEntries};
  bool changed = (statsDayKey != savedDayKey);
  for (int i = 0; i < 5; i++) if (v[i] != savedVals[i]) changed = true;
  if (!changed) return;
  prefs.begin("stats", false);
  prefs.putUInt("sec", v[0]);
  prefs.putUInt("on", v[1]);
  prefs.putUInt("occ", v[2]);
  prefs.putUInt("waste", v[3]);
  prefs.putUInt("ent", v[4]);
  prefs.putInt("day", statsDayKey);
  prefs.end();
  for (int i = 0; i < 5; i++) savedVals[i] = v[i];
  savedDayKey = statsDayKey;
}

void checkStatsDay() {
  struct tm t;
  if (!getLocalTime(&t, 0)) return;
  int key = (t.tm_year + 1900) * 1000 + t.tm_yday;
  if (key != statsDayKey) {
    statsDayKey = key;
    gResetStatsReq = true;
  }
}

bool setGateSens(uint8_t g, uint8_t m, uint8_t st) {
#if LD2410_GATE_SENS_MODE == 1
  return radar.setGateSensitivityThreshold(g, m, st);
#elif LD2410_GATE_SENS_MODE == 2
  return radar.setGateSensitivity(g, m, st);
#else
  (void)g; (void)m; (void)st;
  return false;
#endif
}

// ---------------------------------------------------------------
// HIEU CHINH RADAR
// ---------------------------------------------------------------
#if RADAR_CALIBRATION
void applyRadarConfig() {
  uint8_t range = gCfgRange;
  uint8_t sens = gCfgSens;
  uint8_t thr = 100 - sens;
  Serial.printf("Hieu chinh radar: tam xa gate %u, do nhay %u%% (nguong %u)\n", range, sens, thr);

  bool ok = radar.setMaxValues(range, range, 5);
#if LD2410_GATE_SENS_MODE != 0
  for (uint8_t g = 0; g <= 8; g++) {
    bool r = setGateSens(g, thr, thr);
    if (g >= 2 && !r) ok = false;
  }
#else
  Serial.println("Do nhay: bo qua (LD2410_GATE_SENS_MODE = 0), chi dat tam xa");
#endif
  radar.requestRestart();
  vTaskDelay(pdMS_TO_TICKS(1500));

  if (ok) {
    gCfgRangeNow = range;
#if LD2410_GATE_SENS_MODE != 0
    gCfgSensNow = sens;
#endif
    Serial.println("Hieu chinh radar: OK");
  } else {
    Serial.println("Hieu chinh radar: THAT BAI mot phan, thu lai hoac bam EN");
  }
}
#endif

// ---------------------------------------------------------------
// TASK DIEU KHIEN: chay doc lap, KHONG phu thuoc WiFi/Blynk
// ---------------------------------------------------------------
void controlTask(void *pv) {
  (void)pv;
  const uint32_t startMs = millis();
  uint32_t lastSeen = startMs;
  uint32_t lastPresenceMs = startMs - ENTRY_GAP_MS;
  uint32_t lastTickMs = startMs;
  uint32_t accLight = 0, accOcc = 0, accWaste = 0;
  bool light = false;
  bool prevLight = false;
  bool prevPresence = false;
  bool btnPrev = false;
  uint32_t btnPressMs = 0;

  bool tooLongSent = false;
  bool radarEverOk = false;
  bool radarLostSent = false;
  uint32_t radarOkMs = startMs;
  bool pirStuckSent = false;
  uint32_t pirHighSince = 0;

  for (;;) {
    radar.read();
    uint32_t now = millis();
    uint32_t dt = now - lastTickMs;
    lastTickMs = now;

    if (gResetStatsReq) {
      gLightOnSec = 0; gSwitchOns = 0; gOccupiedSec = 0; gWasteSec = 0; gEntries = 0;
      accLight = 0; accOcc = 0; accWaste = 0;
      gResetStatsReq = false;
    }

    bool pir = (digitalRead(PIN_PIR) == HIGH);
    if (now - startMs < PIR_WARMUP_MS) pir = false;

    bool radarOk = radar.isConnected();
    bool rad = radarOk && radar.presenceDetected();
    gRadarOkNow = radarOk;

#if RADAR_CALIBRATION
    if (gRadarCfgReq && radarOk && (now - gRadarCfgReqMs >= 1500)) {
      gRadarCfgReq = false;
      applyRadarConfig();
      lastTickMs = millis();
      continue;
    }
#endif

    bool presence = pir || rad;
    uint32_t prevPresenceMs = lastPresenceMs;
    if (presence) {
      lastSeen = now;
      lastPresenceMs = now;
    }
    if (presence && !prevPresence && (now - prevPresenceMs >= ENTRY_GAP_MS)) {
      gEntries = gEntries + 1;
    }
    prevPresence = presence;

    // ---- NUT NHAN ----
    bool btn = (digitalRead(PIN_BUTTON) == LOW);
    if (btn && !btnPrev) btnPressMs = now;
    if (!btn && btnPrev) {
      uint32_t held = now - btnPressMs;
      if (held >= LONG_PRESS_MS)  modeSetAuto();
      else if (held >= 40)        modeSetManual(!light, SRC_BUTTON);
    }
    btnPrev = btn;

    // Het han che do nut + chup trang thai che do (trong vung khoa)
    portENTER_CRITICAL(&gModeMux);
    if (gManualMode && gButtonManual && (millis() - gButtonManualStartMs >= BUTTON_MANUAL_TIMEOUT_MS)) {
      gManualMode = false;
      gButtonManual = false;
      gManualSrc = SRC_AUTO;
    }
    bool manual = gManualMode;
    bool manualCmd = gManualCmd;
    portEXIT_CRITICAL(&gModeMux);

    if (manual) {
      light = manualCmd;
      lastSeen = now;
      gRemainSec = 0;
    } else {
      if (presence) {
        light = true;
        gRemainSec = 0;
      } else if (light) {
        uint32_t limit = gOffDelaySec * 1000UL;
        uint32_t elapsed = now - lastSeen;
        if (elapsed >= limit) {
          light = false;
          gRemainSec = 0;
        } else {
          gRemainSec = (limit - elapsed) / 1000UL;
        }
      } else {
        gRemainSec = 0;
      }
    }

    // ---- THONG KE ----
    if (light && !prevLight) gSwitchOns = gSwitchOns + 1;
    if (light) {
      accLight += dt;
      if (accLight >= 1000) { gLightOnSec = gLightOnSec + accLight / 1000; accLight %= 1000; }
    }
    if (presence) {
      accOcc += dt;
      if (accOcc >= 1000) { gOccupiedSec = gOccupiedSec + accOcc / 1000; accOcc %= 1000; }
    }
    // Lang phi: den bat, phong trong, VA da qua thoi gian tre (phan cho tat co y thi khong tinh)
    if (light && !presence && (now - lastPresenceMs >= gOffDelaySec * 1000UL)) {
      accWaste += dt;
      if (accWaste >= 1000) { gWasteSec = gWasteSec + accWaste / 1000; accWaste %= 1000; }
    }
    prevLight = light;

    // ---- CANH BAO ----
    if (light && !presence && (now - lastPresenceMs >= LIGHT_TOO_LONG_MS)) {
      if (!tooLongSent) { gEvtLightTooLong = true; tooLongSent = true; }
    } else if (!light || presence) {
      tooLongSent = false;
    }

    if (radarOk) {
      radarEverOk = true;
      radarOkMs = now;
      radarLostSent = false;
    } else if (radarEverOk && !radarLostSent && (now - radarOkMs >= RADAR_LOST_MS)) {
      gEvtRadarLost = true;
      radarLostSent = true;
    }

    if (pir && radarOk && !rad) {
      if (pirHighSince == 0) pirHighSince = now;
      if (!pirStuckSent && (now - pirHighSince >= PIR_STUCK_MS)) {
        gEvtPirStuck = true;
        pirStuckSent = true;
      }
    } else {
      pirHighSince = 0;
      pirStuckSent = false;
    }

    setRelay(light);
    gPir = pir;
    gRadar = rad;
    gPresence = presence;
    gLight = light;

    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// ---------------------------------------------------------------
// BLYNK: nhan lenh tu dashboard
// ---------------------------------------------------------------
BLYNK_WRITE(V0) {
  int v = constrain(param.asInt(), 0, 2);
  if (v == 0) modeSetAuto();
  else        modeSetManual(v == 1, SRC_APP);
  gLastV0 = v;   // dashboard da hien gia tri nay -> khong gui lai (tiet kiem tin nhan)
}
BLYNK_WRITE(V4)  { gOffDelaySec = constrain(param.asInt(), 5, 1800); }
BLYNK_WRITE(V12) { gCfgRange = constrain(param.asInt(), 1, 8); gRadarCfgReqMs = millis(); gRadarCfgReq = true; }

BLYNK_CONNECTED() {
  // Thiet bi la nguon su that cho che do (V0) va radar (V12): pushToBlynk() se day len.
  // Chi lay lai thoi gian tre tu cloud, tru khi web vua doi luc offline.
  gForcePush = true;
  if (!gPushDelay) Blynk.syncVirtual(V4);
}

// Dong trang thai (chi dung cho web dashboard)
void buildStatusText(char *buf, size_t n) {
  if (gManualMode) {
    snprintf(buf, n, "%s: light %s", SRC_NAME[gManualSrc], gManualCmd ? "ON" : "OFF");
  } else if (gPresence) {
    snprintf(buf, n, "Occupied - light on");
  } else if (gLight) {
    uint32_t r = gRemainSec;
    if (r > 60) snprintf(buf, n, "Empty - off in ~%u min", (unsigned)((r + 59) / 60));
    else        snprintf(buf, n, "Empty - off in %us", (unsigned)r);
  } else {
    snprintf(buf, n, "Empty - light off");
  }
}

// Goi moi 1 giay. Chi gui khi THAY DOI va theo nhip da dat o tren.
void pushToBlynk() {
  if (!Blynk.connected()) return;

  uint32_t nowMs = millis();
  bool force = gForcePush;
  gForcePush = false;

  // V0: che do / lenh (doi do nut, web, het han, mat mang)
  int v0 = currentV0();
  if (force || v0 != gLastV0) {
    Blynk.virtualWrite(V0, v0);
    gLastV0 = v0;
  }

  // V8: nguon dieu khien (tu dong / nut vat ly / app-dashboard)
  static int lastV8 = -1;
  int v8 = gManualMode ? gManualSrc : SRC_AUTO;
  if (force || v8 != lastV8) {
    Blynk.virtualWrite(V8, v8);
    lastV8 = v8;
  }

  // V4: thoi gian tre vua doi tren web
  if (gPushDelay) {
    gPushDelay = false;
    Blynk.virtualWrite(V4, (int)gOffDelaySec);
  }

  // V2: trang thai phong + den (1 tin thay cho 4 datastream cu)
  static int lastV2 = -1;
  static uint32_t lastV2Ms = 0;
  int v2 = (gPresence ? 2 : 0) + (gLight ? 1 : 0);
  if (force || (v2 != lastV2 && nowMs - lastV2Ms >= V2_MIN_INTERVAL_MS)) {
    Blynk.virtualWrite(V2, v2);
    lastV2 = v2;
    lastV2Ms = nowMs;
  }

  // V6: cam bien nao dang phat hien (bit 0 = PIR, bit 1 = radar)
  static int lastV6 = -1;
  static uint32_t lastV6Ms = 0;
  if (PUSH_SENSOR_SOURCE) {
    int v6 = (gPir ? 1 : 0) + (gRadar ? 2 : 0);
    if (force || (v6 != lastV6 && nowMs - lastV6Ms >= V6_MIN_INTERVAL_MS)) {
      Blynk.virtualWrite(V6, v6);
      lastV6 = v6;
      lastV6Ms = nowMs;
    }
  }

  // V12: tam xa radar dang dung
  static int lastRange = -1;
  if (force || (int)gCfgRangeNow != lastRange) {
    Blynk.virtualWrite(V12, (int)gCfgRangeNow);
    lastRange = gCfgRangeNow;
  }

  // V9 / V13 / V14: thong ke, don vi 0.01 gio, chi gui so da doi
  static uint32_t lastStatsPushMs = 0;
  static int lastL = -1, lastO = -1, lastW = -1;
  if (force || nowMs - lastStatsPushMs >= STATS_PUSH_MS) {
    lastStatsPushMs = nowMs;
    int l = gLightOnSec / 36;    // 36 giay = 0.01 gio
    int o = gOccupiedSec / 36;
    int w = gWasteSec / 36;
    if (force || l != lastL) { Blynk.virtualWrite(V9,  l / 100.0f); lastL = l; }
    if (force || o != lastO) { Blynk.virtualWrite(V13, o / 100.0f); lastO = o; }
    if (force || w != lastW) { Blynk.virtualWrite(V14, w / 100.0f); lastW = w; }
  }

  // V16: suc khoe thiet bi (khi ket noi, khi radar doi trang thai, hoac 6 gio/lan)
  static uint32_t lastHealthPushMs = 0;
  static int lastRadarOk = -1;
  int rok = gRadarOkNow ? 1 : 0;
  if (force || rok != lastRadarOk || nowMs - lastHealthPushMs >= HEALTH_PUSH_MS) {
    lastHealthPushMs = nowMs;
    lastRadarOk = rok;
    char hb[160];
    snprintf(hb, sizeof(hb), "%s | uptime %.1f h | WiFi %d dBm | boot #%u (%s) | radar %s",
             ROOM_NAME, nowMs / 3600000.0f, (int)WiFi.RSSI(), (unsigned)bootCount, bootReason,
             rok ? "OK" : "no response");
    Blynk.virtualWrite(V16, hb);
  }

  // ---- Canh bao ----
  char msg[96];
  if (gEvtLightTooLong) {
    gEvtLightTooLong = false;
    snprintf(msg, sizeof(msg), "%s: light on too long with nobody in the room", ROOM_NAME);
    Blynk.logEvent("light_too_long", msg);
  }
  if (gEvtRadarLost) {
    gEvtRadarLost = false;
    snprintf(msg, sizeof(msg), "%s: LD2410 radar is not responding", ROOM_NAME);
    Blynk.logEvent("radar_error", msg);
  }
  if (gEvtPirStuck) {
    gEvtPirStuck = false;
    snprintf(msg, sizeof(msg), "%s: PIR always on while radar reports empty", ROOM_NAME);
    Blynk.logEvent("pir_stuck", msg);
  }

  static bool alerted = false;
  struct tm t;
  if (getLocalTime(&t, 0)) {
    bool afterHours = (t.tm_hour < OPEN_HOUR || t.tm_hour >= CLOSE_HOUR);
    if (afterHours && gLight) {
      if (!alerted) {
        snprintf(msg, sizeof(msg), "%s: light is on outside school hours", ROOM_NAME);
        Blynk.logEvent("after_hours", msg);
        alerted = true;
      }
    } else {
      alerted = false;
    }
  }
}

// ---------------------------------------------------------------
// WEB DASHBOARD CUC BO (khong can internet, khong ton tin nhan Blynk)
// Phan quyen: Viewer (khong PIN) | Teacher | Admin. PIN gui qua header "X-Pin".
// Luu y: HTTP thuong, PIN khong ma hoa -> chi dung trong mang noi bo.
// ---------------------------------------------------------------
WebServer server(80);

// Chi goi tu webTask (khong can khoa)
uint8_t  pinFails = 0;
bool     pinLocked = false;
uint32_t pinLockUntil = 0;

// Tra ve 0 viewer, 1 teacher, 2 admin. *bad = true neu co nhap PIN nhung sai / dang bi khoa.
int roleOf(const String &pin, bool *bad) {
  *bad = false;
  if (pin.length() == 0) return 0;
  if (pinLocked) {
    if ((int32_t)(millis() - pinLockUntil) < 0) { *bad = true; return 0; }
    pinLocked = false;
  }
  if (pin == WEB_ADMIN_PIN)   { pinFails = 0; return 2; }
  if (pin == WEB_TEACHER_PIN) { pinFails = 0; return 1; }
  *bad = true;
  if (++pinFails >= PIN_MAX_FAILS) {
    pinFails = 0;
    pinLocked = true;
    pinLockUntil = millis() + PIN_LOCK_MS;
    Serial.println("Web: nhap sai PIN qua nhieu -> khoa 1 phut");
  }
  return 0;
}

const char WEB_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart Classroom Light</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--tx:#1d2733;--mut:#6b7785;--bd:#dde1e6;--ok:#1d9e75;--off:#9aa4af;--acc:#2f6fed;--bad:#d64545}
@media(prefers-color-scheme:dark){:root{--bg:#14181d;--card:#1e242b;--tx:#e8ecf0;--mut:#98a3af;--bd:#2d353e;--ok:#3ec79a;--off:#5d6873;--acc:#6b9bff;--bad:#ef6b6b}}
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--tx)}
.wrap{max-width:760px;margin:0 auto;padding:16px}
h1{font-size:20px;margin:0 0 4px}
h2{font-size:14px;margin:18px 0 8px;color:var(--mut);font-weight:600}
.sub{color:var(--mut);font-size:13px;margin:0 0 14px;display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:12px 14px}
.lab{font-size:12px;color:var(--mut);margin:0 0 4px}
.val{font-size:19px;font-weight:600}
.dot{display:inline-block;width:12px;height:12px;border-radius:50%;background:var(--off);margin-right:8px}
.dot.on{background:var(--ok)}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
button{font:inherit;padding:9px 14px;border-radius:8px;border:1px solid var(--bd);background:var(--card);color:var(--tx);cursor:pointer}
button.p{background:var(--acc);border-color:var(--acc);color:#fff}
button:disabled{opacity:.45;cursor:not-allowed}
input[type=range]{width:100%}
input[type=password]{font:inherit;padding:8px;border-radius:8px;border:1px solid var(--bd);background:var(--card);color:var(--tx);width:150px}
.pill{font-size:12px;padding:3px 10px;border-radius:99px;background:var(--bd);color:var(--tx)}
.pill.ok{background:var(--ok);color:#fff}
.note{font-size:12px;color:var(--mut);margin-top:6px}
#err{display:none;background:var(--bad);color:#fff;border-radius:8px;padding:8px 12px;margin-bottom:12px;font-size:13px}
</style></head><body><div class="wrap">
<div id="err">Cannot reach the device. Check the WiFi connection.</div>
<h1 id="room">Smart Classroom Light</h1>
<p class="sub">Local dashboard <span class="pill" id="role">viewer</span> <span class="pill" id="blynk">Blynk: -</span></p>

<div class="grid">
  <div class="card"><p class="lab">Room occupancy</p><div class="val"><span class="dot" id="d-occ"></span><span id="t-occ">-</span></div></div>
  <div class="card"><p class="lab">Light</p><div class="val"><span class="dot" id="d-light"></span><span id="t-light">-</span></div></div>
  <div class="card"><p class="lab">Mode</p><div class="val" id="t-mode">-</div></div>
  <div class="card" style="grid-column:1/-1"><p class="lab">Status</p><div class="val" id="t-status">-</div></div>
  <div class="card"><p class="lab">PIR</p><div><span class="dot" id="d-pir"></span><span id="t-pir">-</span></div></div>
  <div class="card"><p class="lab">Radar</p><div><span class="dot" id="d-rad"></span><span id="t-rad">-</span></div></div>
</div>

<h2>Control</h2>
<div class="card">
  <div class="row" style="margin-bottom:10px">
    <input type="password" id="pin" placeholder="PIN (Teacher / Admin)" autocomplete="off">
    <button id="pinBtn">Unlock</button>
    <span class="note" id="pinNote">Viewing only. Enter a PIN to control the light.</span>
  </div>
  <div class="row">
    <button id="bAuto" class="p">Auto</button>
    <button id="bOn">Light ON</button>
    <button id="bOff">Light OFF</button>
  </div>
  <p class="note">ON / OFF puts the room in manual mode. Press Auto to return to sensor control.</p>
  <p class="lab" style="margin-top:14px">Auto-off delay: <b id="v-delay">-</b> s (Admin)</p>
  <input type="range" id="sl-delay" min="5" max="1800" step="5" value="20">
</div>

<h2>Usage today</h2>
<div class="grid">
  <div class="card"><p class="lab">Light on (h)</p><div class="val" id="s-light">-</div></div>
  <div class="card"><p class="lab">Occupied (h)</p><div class="val" id="s-occ">-</div></div>
  <div class="card"><p class="lab">Wasted light (h)</p><div class="val" id="s-waste">-</div></div>
  <div class="card"><p class="lab">Energy (kWh, estimate)</p><div class="val" id="s-kwh">-</div></div>
</div>

<h2>Radar calibration (Admin)</h2>
<div class="card">
  <p class="lab">Range (gate, about 0.75 m each): <b id="v-range">-</b></p>
  <input type="range" id="sl-range" min="1" max="8" step="1" value="8">
  <p class="lab" style="margin-top:12px">Sensitivity: <b id="v-sens">-</b> %</p>
  <input type="range" id="sl-sens" min="0" max="100" step="5" value="50">
  <p class="note" id="calNote"></p>
</div>

<h2>Device health</h2>
<div class="card"><div id="health" style="font-size:14px">-</div></div>
</div>
<script>
var pin=sessionStorage.getItem('pin')||'';
var D=null;
function $(i){return document.getElementById(i)}
function f(x,n){return Number(x).toFixed(n)}
function dot(id,on){$(id).className='dot'+(on?' on':'')}
function setSlider(id,val){var s=$(id);if(document.activeElement!==s){s.value=val}}
function hdr(extra){var h=extra||{};if(pin){h['X-Pin']=pin}return h}
function dropPin(locked){
  pin='';sessionStorage.removeItem('pin');$('pin').value='';
  alert(locked?'Too many wrong PINs. Wait 1 minute and try again.':'Wrong PIN.');
}
async function poll(){
  try{
    var r=await fetch('/api/status',{cache:'no-store',headers:hdr()});
    D=await r.json();$('err').style.display='none';render();
    if(D.pinBad){dropPin(D.locked)}
  }catch(e){$('err').style.display='block'}
}
function render(){
  var role=D.role,t=(role==='teacher'||role==='admin'),a=(role==='admin');
  $('room').textContent=D.room;
  $('role').textContent=role;$('role').className='pill'+(role!=='viewer'?' ok':'');
  $('blynk').textContent='Blynk: '+(D.blynk?'online':'offline');
  dot('d-occ',D.presence);$('t-occ').textContent=D.presence?'Occupied':'Empty';
  dot('d-light',D.light);$('t-light').textContent=D.light?'On':'Off';
  $('t-mode').textContent=D.mode;$('t-status').textContent=D.status;
  dot('d-pir',D.pir);$('t-pir').textContent=D.pir?'Detected':'Clear';
  dot('d-rad',D.radar);$('t-rad').textContent=D.radarOk?(D.radar?'Detected':'Clear'):'No response';
  $('s-light').textContent=f(D.lightH,2);$('s-occ').textContent=f(D.occH,2);$('s-waste').textContent=f(D.wasteH,2);
  $('s-kwh').textContent=f(D.kwh,3);
  $('health').textContent=D.room+' | uptime '+f(D.uptimeH,1)+' h | WiFi '+D.rssi+' dBm | boot #'+D.boot+' ('+D.bootReason+') | radar '+(D.radarOk?'OK':'no response');
  $('bAuto').disabled=!t;$('bOn').disabled=!t;$('bOff').disabled=!t;
  $('sl-delay').disabled=!a;
  $('v-delay').textContent=D.offDelay;setSlider('sl-delay',D.offDelay);
  $('v-range').textContent=D.range;setSlider('sl-range',D.range);
  $('v-sens').textContent=D.sens;setSlider('sl-sens',D.sens);
  $('sl-range').disabled=!(a&&D.calEnabled);
  $('sl-sens').disabled=!(a&&D.calEnabled&&D.sensEnabled);
  $('calNote').textContent=!D.calEnabled?'Radar calibration is disabled in the firmware.':(!D.sensEnabled?'Sensitivity is disabled in the firmware (LD2410_GATE_SENS_MODE = 0). Range still works.':'Changes apply after about 2 seconds and the radar restarts briefly.');
  $('pinNote').textContent=role==='viewer'?'Viewing only. Enter a PIN to control the light.':(a?'Admin access.':'Teacher access: light control.');
}
async function cmd(action,value){
  var body=new URLSearchParams({action:action,value:(value===undefined?'':String(value))});
  try{
    var r=await fetch('/api/cmd',{method:'POST',headers:hdr({'Content-Type':'application/x-www-form-urlencoded'}),body:body});
    var j=await r.json();
    if(!j.ok){alert(j.error||'Not allowed')}
  }catch(e){alert('Cannot reach the device')}
  poll();
}
$('pin').value=pin;
$('pinBtn').onclick=function(){pin=$('pin').value;sessionStorage.setItem('pin',pin);poll()};
$('bAuto').onclick=function(){cmd('auto')};
$('bOn').onclick=function(){cmd('light','on')};
$('bOff').onclick=function(){cmd('light','off')};
$('sl-delay').oninput=function(){$('v-delay').textContent=this.value};
$('sl-delay').onchange=function(){cmd('delay',this.value)};
$('sl-range').oninput=function(){$('v-range').textContent=this.value};
$('sl-range').onchange=function(){cmd('range',this.value)};
$('sl-sens').oninput=function(){$('v-sens').textContent=this.value};
$('sl-sens').onchange=function(){cmd('sens',this.value)};
poll();setInterval(poll,1500);
</script></body></html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", WEB_PAGE);
}

void handleStatus() {
  bool bad;
  int role = roleOf(server.header("X-Pin"), &bad);
  const char *roleText = (role == 2) ? "admin" : (role == 1 ? "teacher" : "viewer");
  char status[64];
  buildStatusText(status, sizeof(status));
  const char *mode = !gManualMode ? "AUTO" : SRC_NAME[gManualSrc];
  float lh = gLightOnSec / 3600.0f;
  float oh = gOccupiedSec / 3600.0f;
  float wh = gWasteSec / 3600.0f;
  float kwh = LAMP_POWER_W * lh / 1000.0f;
  bool sensOn = (LD2410_GATE_SENS_MODE != 0);
  bool calOn = (RADAR_CALIBRATION != 0);

  char buf[1000];
  snprintf(buf, sizeof(buf),
    "{\"room\":\"%s\",\"role\":\"%s\",\"pinBad\":%d,\"locked\":%d,"
    "\"presence\":%d,\"light\":%d,\"pir\":%d,\"radar\":%d,\"radarOk\":%d,"
    "\"manual\":%d,\"mode\":\"%s\",\"status\":\"%s\",\"offDelay\":%u,"
    "\"lightH\":%.3f,\"occH\":%.3f,\"wasteH\":%.3f,\"kwh\":%.4f,"
    "\"uptimeH\":%.2f,\"rssi\":%d,\"boot\":%u,\"bootReason\":\"%s\","
    "\"range\":%u,\"sens\":%u,\"calEnabled\":%d,\"sensEnabled\":%d,\"blynk\":%d}",
    ROOM_NAME, roleText, bad ? 1 : 0, pinLocked ? 1 : 0,
    gPresence ? 1 : 0, gLight ? 1 : 0, gPir ? 1 : 0, gRadar ? 1 : 0, gRadarOkNow ? 1 : 0,
    gManualMode ? 1 : 0, mode, status, (unsigned)gOffDelaySec,
    lh, oh, wh, kwh,
    millis() / 3600000.0f, (int)WiFi.RSSI(), (unsigned)bootCount, bootReason,
    (unsigned)gCfgRangeNow, (unsigned)gCfgSensNow, calOn ? 1 : 0, sensOn ? 1 : 0, Blynk.connected() ? 1 : 0);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void sendJson(int code, const char *body) {
  server.send(code, "application/json", body);
}

void handleCmd() {
  bool bad;
  int role = roleOf(server.header("X-Pin"), &bad);
  String action = server.arg("action");
  String value = server.arg("value");

  if (role == 0) {
    if (pinLocked) sendJson(403, "{\"ok\":false,\"error\":\"Too many wrong PINs. Wait 1 minute.\"}");
    else           sendJson(403, "{\"ok\":false,\"error\":\"Enter a valid PIN first\"}");
    return;
  }

  if (action == "auto") {
    modeSetAuto();
    sendJson(200, "{\"ok\":true}");
  } else if (action == "light") {
    modeSetManual(value == "on", SRC_APP);
    sendJson(200, "{\"ok\":true}");
  } else if (action == "delay" || action == "range" || action == "sens") {
    if (role < 2) {
      sendJson(403, "{\"ok\":false,\"error\":\"Admin PIN required\"}");
      return;
    }
    int n = value.toInt();
    if (action == "delay") {
      gOffDelaySec = constrain(n, 5, 1800);
      gPushDelay = true;
      sendJson(200, "{\"ok\":true}");
    } else {
#if RADAR_CALIBRATION
      if (action == "range") gCfgRange = constrain(n, 1, 8);
      else                   gCfgSens = constrain(n, 0, 100);
      gRadarCfgReqMs = millis();
      gRadarCfgReq = true;
      sendJson(200, "{\"ok\":true}");
#else
      sendJson(400, "{\"ok\":false,\"error\":\"Radar calibration is disabled in the firmware\"}");
#endif
    }
  } else {
    sendJson(400, "{\"ok\":false,\"error\":\"Unknown action\"}");
  }
}

void webTask(void *pv) {
  (void)pv;
  while (WiFi.status() != WL_CONNECTED) vTaskDelay(pdMS_TO_TICKS(500));

  if (MDNS.begin(WEB_HOSTNAME)) MDNS.addService("http", "tcp", 80);
  const char *hdrKeys[] = {"X-Pin"};
  server.collectHeaders(hdrKeys, 1);       // de server.header("X-Pin") doc duoc
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.begin();
  Serial.printf("Web dashboard: http://%s/  hoac  http://%s.local/\n", WiFi.localIP().toString().c_str(), WEB_HOSTNAME);

  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  bootReason = resetReasonText(esp_reset_reason());

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_RELAY, OUTPUT);
  setRelay(false);

  loadStats();
  Serial.printf("%s | khoi dong lan %u (%s)\n", ROOM_NAME, (unsigned)bootCount, bootReason);
  Serial.printf("Thong ke da luu: den bat %u giay, co nguoi %u giay, lang phi %u giay\n",
                (unsigned)gLightOnSec, (unsigned)gOccupiedSec, (unsigned)gWasteSec);

  Serial2.begin(256000, SERIAL_8N1, PIN_RADAR_RX, PIN_RADAR_TX);
  if (radar.begin(Serial2)) {
    Serial.println("LD2410 OK");
#if RADAR_CALIBRATION
    if (radar.requestCurrentConfiguration()) {
      uint8_t mg = radar.max_moving_gate;
      if (mg >= 1 && mg <= 8) gCfgRangeNow = mg;
      uint8_t thr = radar.motion_sensitivity[2];
      if (thr <= 100) gCfgSensNow = 100 - thr;
      gCfgRange = gCfgRangeNow;
      gCfgSens = gCfgSensNow;
      Serial.printf("Radar dang dung: tam xa gate %u, do nhay (gate 2) %u%%\n", (unsigned)gCfgRangeNow, (unsigned)gCfgSensNow);
    }
#endif
  } else {
    Serial.println("Khong thay LD2410 -> he thong chay chi voi PIR");
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Blynk.config(BLYNK_AUTH_TOKEN);
  configTime(GMT_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");

  timer.setInterval(1000L, pushToBlynk);
  timer.setInterval(1000L, checkStatsDay);
  timer.setInterval((unsigned long)STATS_SAVE_MS, saveStats);
  lastBlynkOkMs = millis();

  xTaskCreatePinnedToCore(controlTask, "control", 6144, NULL, 2, NULL, 1);
  if (ENABLE_WEB_DASHBOARD) xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}

// ---------------------------------------------------------------
void loop() {
  static uint32_t lastBlynkTry = (uint32_t)(0 - 10000);
  static uint32_t lastWifiTry  = 0;
  uint32_t now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    if (Blynk.connected()) {
      Blynk.run();
    } else if (now - lastBlynkTry >= 10000) {
      lastBlynkTry = now;
      Blynk.connect(3000);
    }
  } else if (now - lastWifiTry >= 30000) {
    lastWifiTry = now;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }

  bool connected = Blynk.connected();
  if (connected) lastBlynkOkMs = millis();

  // Het han che do thu cong tu dashboard/web (kiem tra trong vung khoa, an toan khi millis() tran)
  int reverted = 0;
  portENTER_CRITICAL(&gModeMux);
  if (gManualMode && !gButtonManual) {
    uint32_t n = millis();
    uint32_t ref = ((int32_t)(lastBlynkOkMs - gDashManualStartMs) > 0) ? lastBlynkOkMs : gDashManualStartMs;
    if (!connected && (n - ref >= OFFLINE_REVERT_MS)) {
      gManualMode = false;   // mat Blynk qua 5 phut -> ve TU DONG
      gManualSrc = SRC_AUTO;
      reverted = 1;
    } else if (DASHBOARD_MANUAL_TIMEOUT_MS > 0 && (n - gDashManualStartMs >= DASHBOARD_MANUAL_TIMEOUT_MS)) {
      gManualMode = false;   // het 60 phut -> ve TU DONG
      gManualSrc = SRC_AUTO;
      reverted = 2;
    }
  }
  portEXIT_CRITICAL(&gModeMux);
  if (reverted == 1) Serial.println("Mat Blynk qua 5 phut -> quay ve che do TU DONG");
  if (reverted == 2) Serial.println("Che do thu cong (app/web) het han -> quay ve TU DONG");
  // V0 tren dashboard se tu cap nhat o pushToBlynk() vi currentV0() khac gLastV0

  static uint32_t lastNetLog = 0;
  if (!connected && now - lastNetLog >= 5000) {
    lastNetLog = now;
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("WiFi OK (IP %s, %d dBm) | Blynk: chua ket noi (kiem tra Template ID, Auth Token)\n",
                    WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
    } else {
      Serial.printf("WiFi: CHUA ket noi toi '%s' (ma trang thai %d). Can WiFi 2.4GHz, dung ten va mat khau\n",
                    WIFI_SSID, (int)WiFi.status());
    }
  }

  timer.run();
  delay(10);
}