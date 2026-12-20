/*
  SMART CLASSROOM LIGHT - ESP32 + PIR (HC-SR501) + LD2410 + Relay + Blynk

  Chuc nang:
  1) Tu dong bat den khi PIR hoac LD2410 phat hien co nguoi.
  2) Tat den sau OFF_DELAY giay khong con nguoi (chinh duoc tren Blynk).
  3) Dashboard Blynk: xem co nguoi/trong, den bat/tat, dieu khien cuong buc.
  4) Mat WiFi/Blynk van chay binh thuong (logic cam bien chay trong task rieng).
     Neu dang o che do THU CONG ma mat Blynk qua 5 phut -> tu quay ve TU DONG.
  5) Canh bao: den bat ngoai gio, thiet bi offline (cau hinh Event tren Blynk).
  6) Nut nhan vat ly (GPIO26 - GND): nhan NGAN = dao trang thai den (vao che do thu cong),
     nhan GIU >= 1.5 giay = ve che do TU DONG. Che do do nut tao ra tu het han sau 30 phut.

  Thu vien can cai (Library Manager):
    - Blynk (by Volodymyr Shymanskyy)
    - ld2410 (by ncmreynolds)

  Day noi:
    PIR OUT      -> GPIO27        | PIR VCC -> 5V (VIN), GND -> GND
    LD2410 TX    -> GPIO16 (RX2)  | LD2410 RX <- GPIO17 (TX2)
    LD2410 VCC   -> 5V (VIN), GND -> GND
    Relay IN     -> GPIO23        | Relay VCC -> 5V, GND -> GND
    Nut nhan     -> mot chan GPIO26, chan cheo goc -> GND (khong can dien tro ngoai)
*/

// ====== THONG TIN BLYNK (lay tu Blynk Console, xem file BLYNK_SETUP.md) ======
#define BLYNK_TEMPLATE_ID "TMPL6mY2DwePQ"
#define BLYNK_TEMPLATE_NAME "Smart Classroom Light"
#define BLYNK_AUTH_TOKEN "8xSnSU1ziN2p5mh3DN3iJUofL95atJP4"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <ld2410.h>
#include <time.h>

// ====== WIFI ======
const char WIFI_SSID[] = " ";
const char WIFI_PASS[] = " ";
// ====== CHAN KET NOI ======
const int PIN_PIR      = 27;
const int PIN_RELAY    = 23;
const int PIN_BUTTON   = 26;   // nut nhan: mot chan vao GPIO26, chan cheo goc vao GND
const int PIN_RADAR_RX = 16;   // chan RX cua ESP32 <- TX cua LD2410
const int PIN_RADAR_TX = 17;   // chan TX cua ESP32 -> RX cua LD2410
const bool RELAY_ACTIVE_LOW = true;  // da so module relay kich muc THAP. Neu bi nguoc thi doi thanh false

// ====== THAM SO ======
const uint32_t PIR_WARMUP_MS    = 30000;  // PIR can ~30s khoi dong sau khi cap dien
const uint32_t DEFAULT_OFF_SEC  = 20;     // DEMO: 20 giay. Ban that: 600-900 (10-15 phut)
const uint32_t OFFLINE_REVERT_MS = 5UL * 60UL * 1000UL;  // mat Blynk 5 phut -> bo che do thu cong
const uint32_t BUTTON_MANUAL_TIMEOUT_MS = 30UL * 60UL * 1000UL;  // che do thu cong do nut: het han sau 30 phut
const uint32_t LONG_PRESS_MS = 1500;     // nhan giu tu 1.5 giay = ve TU DONG
const int OPEN_HOUR  = 6;                 // ngoai khoang 6h - 21h ma den bat -> canh bao
const int CLOSE_HOUR = 21;
const long GMT_OFFSET_SEC = 7 * 3600;     // Viet Nam UTC+7

// ====== TRANG THAI DUNG CHUNG (task cam bien <-> loop Blynk) ======
volatile bool     gPir        = false;
volatile bool     gRadar      = false;
volatile bool     gPresence   = false;
volatile bool     gLight      = false;
volatile bool     gManualMode = false;   // V0: false = AUTO, true = THU CONG
volatile bool     gManualCmd  = false;   // V1: lenh bat/tat khi o che do thu cong
volatile uint32_t gOffDelaySec = DEFAULT_OFF_SEC;  // V4
volatile uint32_t gRemainSec  = 0;       // so giay con lai truoc khi tat
volatile bool     gRevertedOffline = false;  // da tu quay ve TU DONG do mat mang
volatile bool     gButtonManual = false;     // che do thu cong duoc tao boi NUT NHAN
volatile bool     gDashboardDirty = false;   // trang thai doi do nut -> can dong bo len Blynk
uint32_t lastBlynkOkMs = 0;              // lan cuoi Blynk con ket noi

ld2410 radar;
BlynkTimer timer;

// ---------------------------------------------------------------
void setRelay(bool on) {
  bool level = RELAY_ACTIVE_LOW ? !on : on;
  digitalWrite(PIN_RELAY, level ? HIGH : LOW);
}

// ---------------------------------------------------------------
// TASK DIEU KHIEN: chay doc lap, KHONG phu thuoc WiFi/Blynk
// ---------------------------------------------------------------
void controlTask(void *pv) {
  const uint32_t startMs = millis();
  uint32_t lastSeen = startMs;
  bool light = false;
  bool btnPrev = false;
  uint32_t btnPressMs = 0;
  uint32_t buttonManualStartMs = 0;

  for (;;) {
    radar.read();  // phai goi thuong xuyen de doc du lieu tu LD2410
    uint32_t now = millis();

    // PIR (bo qua trong thoi gian khoi dong)
    bool pir = (digitalRead(PIN_PIR) == HIGH);
    if (now - startMs < PIR_WARMUP_MS) pir = false;

    // LD2410: presenceDetected() = co nguoi chuyen dong HOAC dung yen
    bool radarOk = radar.isConnected();
    bool rad = radarOk && radar.presenceDetected();

    // Ket hop: PIR bat nhanh, radar giu den khi nguoi ngoi yen
    bool presence = pir || rad;
    if (presence) lastSeen = now;

    // ---- NUT NHAN VAT LY (kich muc thap, dung INPUT_PULLUP) ----
    // Nhan ngan: dao trang thai den va vao che do thu cong.
    // Nhan giu >= LONG_PRESS_MS: quay ve che do TU DONG.
    bool btn = (digitalRead(PIN_BUTTON) == LOW);
    if (btn && !btnPrev) btnPressMs = now;
    if (!btn && btnPrev) {
      uint32_t held = now - btnPressMs;
      if (held >= LONG_PRESS_MS) {
        gManualMode = false;
        gButtonManual = false;
        gDashboardDirty = true;
      } else if (held >= 40) {
        gManualCmd = !light;
        gManualMode = true;
        gButtonManual = true;
        buttonManualStartMs = now;
        gDashboardDirty = true;
      }
    }
    btnPrev = btn;

    // Che do thu cong do nut tao ra se tu het han
    if (gManualMode && gButtonManual && (now - buttonManualStartMs >= BUTTON_MANUAL_TIMEOUT_MS)) {
      gManualMode = false;
      gButtonManual = false;
      gDashboardDirty = true;
    }

    if (gManualMode) {
      // Che do thu cong: uu tien hon cam bien
      light = gManualCmd;
      lastSeen = now;  // khi quay lai AUTO se dem lai tu dau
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
BLYNK_WRITE(V0) { gManualMode = (param.asInt() == 1); gButtonManual = false; }
BLYNK_WRITE(V1) { gManualCmd  = (param.asInt() == 1); gButtonManual = false; }
BLYNK_WRITE(V4) { gOffDelaySec = constrain(param.asInt(), 5, 1800); }

BLYNK_CONNECTED() {
  if (gRevertedOffline) {
    // Truoc do da tu quay ve TU DONG vi mat mang: cap nhat dashboard, khong lay lai V0 cu
    Blynk.virtualWrite(V0, 0);
    Blynk.syncVirtual(V1, V4);
    gRevertedOffline = false;
  } else if (gDashboardDirty) {
    // Nut nhan da doi trang thai luc offline: day trang thai hien tai len cloud, khong lay gia tri cu
    Blynk.virtualWrite(V0, gManualMode ? 1 : 0);
    Blynk.virtualWrite(V1, gManualCmd ? 1 : 0);
    gDashboardDirty = false;
    Blynk.syncVirtual(V4);
  } else {
    Blynk.syncVirtual(V0, V1, V4);  // lay lai cai dat da luu tren cloud
  }
}

// Gui trang thai len dashboard moi 1 giay (chi khi co ket noi)
void pushToBlynk() {
  if (!Blynk.connected()) return;

  // Nut nhan vua doi trang thai -> cap nhat cong tac tren dashboard
  if (gDashboardDirty) {
    Blynk.virtualWrite(V0, gManualMode ? 1 : 0);
    Blynk.virtualWrite(V1, gManualCmd ? 1 : 0);
    gDashboardDirty = false;
  }

  Blynk.virtualWrite(V2, gPresence ? 1 : 0);
  Blynk.virtualWrite(V3, gLight ? 1 : 0);
  Blynk.virtualWrite(V6, gPir ? 1 : 0);
  Blynk.virtualWrite(V7, gRadar ? 1 : 0);

  char buf[64];
  if (gManualMode) {
    snprintf(buf, sizeof(buf), "%s: đèn %s", gButtonManual ? "Nút bấm" : "Thủ công", gManualCmd ? "BẬT" : "TẮT");
  } else if (gPresence) {
    snprintf(buf, sizeof(buf), "Có người - đèn bật");
  } else if (gLight) {
    snprintf(buf, sizeof(buf), "Trống - tắt sau %us", (unsigned)gRemainSec);
  } else {
    snprintf(buf, sizeof(buf), "Trống - đèn tắt");
  }
  Blynk.virtualWrite(V5, buf);

  // Canh bao den bat ngoai gio (gui 1 lan cho moi lan bat)
  static bool alerted = false;
  struct tm t;
  if (getLocalTime(&t, 0)) {
    bool afterHours = (t.tm_hour < OPEN_HOUR || t.tm_hour >= CLOSE_HOUR);
    if (afterHours && gLight) {
      if (!alerted) {
        Blynk.logEvent("after_hours", "Den phong hoc dang bat ngoai gio hanh chinh");
        alerted = true;
      }
    } else {
      alerted = false;
    }
  }
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_RELAY, OUTPUT);
  setRelay(false);

  // LD2410: UART2, 256000 baud
  Serial2.begin(256000, SERIAL_8N1, PIN_RADAR_RX, PIN_RADAR_TX);
  if (radar.begin(Serial2)) {
    Serial.println("LD2410 OK");
  } else {
    Serial.println("Khong thay LD2410 -> he thong chay chi voi PIR");
  }

  // WiFi + Blynk (khong chan: mat mang van chay tiep)
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Blynk.config(BLYNK_AUTH_TOKEN);
  configTime(GMT_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");

  timer.setInterval(1000L, pushToBlynk);
  lastBlynkOkMs = millis();

  // Task dieu khien tren core 1, uu tien cao hon loop()
  xTaskCreatePinnedToCore(controlTask, "control", 4096, NULL, 2, NULL, 1);
}

// ---------------------------------------------------------------
void loop() {
  static uint32_t lastBlynkTry = (uint32_t)(0 - 10000);
  static uint32_t lastWifiTry  = 0;
  uint32_t now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    if (Blynk.connected()) {
      Blynk.run();
    } else if (now - lastBlynkTry >= 10000) {   // thu ket noi lai moi 10s
      lastBlynkTry = now;
      Blynk.connect(3000);
    }
  } else if (now - lastWifiTry >= 30000) {      // WiFi rot -> thu lai moi 30s
    lastWifiTry = now;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }

  // Mat Blynk qua 5 phut ma dang o che do THU CONG (do dashboard) -> tu quay ve TU DONG.
  // Che do do NUT NHAN tao ra khong bi anh huong, vi nut van hoat dong khi mat mang.
  if (Blynk.connected()) {
    lastBlynkOkMs = now;
  } else if (gManualMode && !gButtonManual && (now - lastBlynkOkMs >= OFFLINE_REVERT_MS)) {
    gManualMode = false;
    gRevertedOffline = true;
    Serial.println("Mat Blynk qua 5 phut -> quay ve che do TU DONG");
  }

  timer.run();
  delay(10);
}