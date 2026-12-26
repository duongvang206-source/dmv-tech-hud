/*
  DMV TECH HUD 1.7
  ESP32-C3 Super Mini
  TFT 2.8 inch ILI9341 SPI (320x240, rotation 1)
  BLE UART + Speed + ODO + TRIP
  Thư viện: NimBLE-Arduino 2.x, Adafruit GFX, Adafruit ILI9341

  CHANGELOG v1.7:
  - Bỏ cầu chia áp và phần đo điện bình, thanh trên hiện BAT:--

  CHANGELOG v1.6:
  - Bật watchdog cho loop()
  - Log số lần khởi động, lý do reset, uptime, heap mỗi 60 giây
  - Banner TRIP RESET không sai khi millis() tràn

  CHANGELOG v1.5:
  - Trạng thái BLE:ADV hiển thị đúng thực tế, tự bật lại nếu quảng bá bị dừng

  CHANGELOG v1.4:
  - Hiện logo DMV TECH 2.5 giây khi khởi động (file logo.h)

  CHANGELOG v1.3:
  - Sửa bố cục cho vừa màn 320x240 (ODO/TRIP không còn nằm ngoài màn hình)
  - Banner TRIP RESET không còn xóa mất cảnh báo pin
  - Sửa lỗi millis() khiến tốc độ có thể nháy về 0
  - Không xóa nhầm dữ liệu BLE vừa tới khi xử lý timeout
  - Quảng bá tên DMV-HUD qua scan response
  - ODO_MIN_SPEED = 2.0 km/h để hạn chế trôi GPS khi đứng yên
*/

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <esp_system.h>
#include "logo.h"

// ================= PIN CONFIG =================
// LƯU Ý: GPIO2 là strapping pin - CẦN pull-up 10kΩ lên 3.3V

#define TFT_CS    7
#define TFT_DC    2
#define TFT_RST   3
#define TFT_SCK   4
#define TFT_MOSI  6
#define TFT_BL    1

#define PIN_BTN   5

// ================= BLE UUID =================

#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"

// ================= OBJECTS =================

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
Preferences prefs;

const uint16_t BG = ILI9341_BLACK;
const uint16_t PANEL = 0x18E3;
const uint16_t CYAN = ILI9341_CYAN;
const uint16_t GREY = 0xC618;

// ================= DATA =================

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

float speedKmh = 0.0f;
int turnDir = 0;
int distM = 0;

char roadText[25] = "READY";

volatile bool bleConnected = false;
volatile bool needRestartAdv = false;
uint32_t lastPacketMs = 0;

double odoKm = 0.0;
double tripKm = 0.0;

bool tripDirty = false;
bool tripResetActive = false;
uint32_t tripResetStartMs = 0;

uint32_t bootCount = 0;
uint32_t lastLogMs = 0;

uint32_t lastTickMs = 0;
uint32_t lastSaveMs = 0;
uint32_t lastDrawMs = 0;

const uint32_t BLE_TIMEOUT = 3000;
const uint32_t SAVE_INTERVAL = 30000;
const uint32_t DRAW_INTERVAL = 200;
const float ODO_MIN_SPEED = 2.0f;
const uint32_t SPLASH_MS = 2500;
const uint32_t TRIP_BANNER_MS = 1500;
const uint32_t LOG_INTERVAL = 60000;

// ================= PARSER (ZERO-STRING) =================

static bool parseFloatSpan(const char* s, size_t len, float &out) {
  if (!s || len == 0 || len > 16)
    return false;

  char buf[20];
  memcpy(buf, s, len);
  buf[len] = '\0';

  char* endPtr = nullptr;
  float v = strtof(buf, &endPtr);
  if (endPtr == buf || *endPtr != '\0' || !isfinite(v))
    return false;

  out = v;
  return true;
}

static bool parseIntSpan(const char* s, size_t len, int &out) {
  if (!s || len == 0 || len > 12)
    return false;

  char buf[16];
  memcpy(buf, s, len);
  buf[len] = '\0';

  char* endPtr = nullptr;
  long v = strtol(buf, &endPtr, 10);
  if (endPtr == buf || *endPtr != '\0')
    return false;

  out = (int)v;
  return true;
}

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    (void)info;
    std::string raw = c->getValue();
    if (raw.empty() || raw.length() > 180)
      return;

    const char* p = raw.data();
    const char* endAll = p + raw.length();

    float newSpeed = 0.0f;
    int newDir = 0;
    int newDist = 0;
    char newRoad[25] = {0};

    bool hasSpeed = false;
    bool hasDir = false;
    bool hasDist = false;
    bool hasRoad = false;

    while (p < endAll) {
      const char* semi = (const char*)memchr(p, ';', (size_t)(endAll - p));
      const char* tokEnd = semi ? semi : endAll;

      // Bỏ khoảng trắng / xuống dòng ở hai đầu token
      while (p < tokEnd && (*p == ' ' || *p == '\r' || *p == '\n'))
        p++;
      while (tokEnd > p && (tokEnd[-1] == ' ' || tokEnd[-1] == '\r' || tokEnd[-1] == '\n'))
        tokEnd--;

      const char* colon = (const char*)memchr(p, ':', (size_t)(tokEnd - p));
      if (colon && colon > p) {
        size_t keyLen = (size_t)(colon - p);
        const char* valStart = colon + 1;
        size_t valLen = (size_t)(tokEnd - valStart);

        if (keyLen == 3 && memcmp(p, "SPD", 3) == 0) {
          hasSpeed = parseFloatSpan(valStart, valLen, newSpeed);
        } else if (keyLen == 3 && memcmp(p, "DIR", 3) == 0) {
          hasDir = parseIntSpan(valStart, valLen, newDir);
        } else if (keyLen == 4 && memcmp(p, "DIST", 4) == 0) {
          hasDist = parseIntSpan(valStart, valLen, newDist);
        } else if (keyLen == 2 && memcmp(p, "RD", 2) == 0) {
          while (valLen > 0 && *valStart == ' ') {
            valStart++;
            valLen--;
          }

          // Font mặc định chỉ hiện ASCII, app nên gửi tên đường không dấu
          int n = 0;
          for (size_t i = 0; i < valLen && n < 20; i++) {
            unsigned char ch = (unsigned char)valStart[i];
            if (ch >= 32 && ch <= 126) {
              newRoad[n++] = (char)ch;
            }
          }
          newRoad[n] = '\0';
          if (n > 0) {
            hasRoad = true;
          }
        }
      }

      p = semi ? (semi + 1) : endAll;
    }

    if (!hasSpeed && !hasDir && !hasDist && !hasRoad)
      return;

    if (hasSpeed && (newSpeed < 0.0f || newSpeed > 250.0f))
      return;

    portENTER_CRITICAL(&dataMux);
    if (hasSpeed)
      speedKmh = newSpeed;
    if (hasDir && newDir >= 0 && newDir <= 3)
      turnDir = newDir;
    if (hasDist && newDist >= 0 && newDist <= 1000000)
      distM = newDist;
    if (hasRoad) {
      memcpy(roadText, newRoad, sizeof(roadText));
    }
    lastPacketMs = millis();
    portEXIT_CRITICAL(&dataMux);
  }
};

// ================= BLE SERVER =================

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& info) override {
    (void)server;
    (void)info;
    portENTER_CRITICAL(&dataMux);
    bleConnected = true;
    needRestartAdv = false;
    portEXIT_CRITICAL(&dataMux);
  }

  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& info, int reason) override {
    (void)server;
    (void)info;
    (void)reason;
    portENTER_CRITICAL(&dataMux);
    bleConnected = false;
    speedKmh = 0.0f;
    turnDir = 0;
    distM = 0;
    lastPacketMs = 0;
    needRestartAdv = true;
    portEXIT_CRITICAL(&dataMux);
  }
};

// ================= ARROW =================

void drawArrow(int cx, int cy, int dir) {
  tft.fillRect(10, 50, 110, 120, BG);

  if (dir == 1) {
    tft.fillTriangle(cx - 35, cy, cx + 10, cy - 28, cx + 10, cy + 28, CYAN);
    tft.fillRect(cx + 10, cy - 12, 28, 24, CYAN);
  } else if (dir == 2) {
    tft.fillTriangle(cx + 35, cy, cx - 10, cy - 28, cx - 10, cy + 28, CYAN);
    tft.fillRect(cx - 38, cy - 12, 28, 24, CYAN);
  } else if (dir == 3) {
    tft.drawCircle(cx, cy, 24, CYAN);
    tft.fillTriangle(cx - 24, cy - 34, cx - 36, cy - 14, cx - 12, cy - 14, CYAN);
    tft.setTextSize(1);
    tft.setTextColor(CYAN, BG);
    tft.setCursor(cx - 12, cy - 6);
    tft.print("U");
  } else {
    tft.fillTriangle(cx, cy - 38, cx - 28, cy + 6, cx + 28, cy + 6, CYAN);
    tft.fillRect(cx - 12, cy + 6, 24, 28, CYAN);
  }
}

// ================= DISPLAY =================

void drawHud(uint32_t now, float speed, int dir,
             int distance, const char* road,
             bool connected, bool advertising) {
  static bool initialized = false;
  static int lastDir = -1;
  static int lastSpeedInt = -1;
  static int lastDist = -1;
  static char lastRoad[25] = "";
  static const char* lastBleLabel = nullptr;
  static uint16_t lastBleColor = 0;
  static double lastOdoTenths = -1.0;
  static double lastTripTenths = -1.0;
  static bool lastShowReset = false;

  // TOP BAR
  const char* bleLabel = connected ? "BLE:OK" : (advertising ? "BLE:ADV" : "BLE:--");
  uint16_t bleColor = connected ? ILI9341_GREEN : (advertising ? ILI9341_YELLOW : ILI9341_RED);

  if (!initialized) {
    tft.fillRect(0, 0, 320, 36, ILI9341_NAVY);
    tft.setTextSize(2);
    tft.setTextColor(GREY, BG);
    tft.setCursor(245, 150);
    tft.print("km/h");

    // Không đo điện bình: chữ cố định, chỉ vẽ một lần
    tft.setCursor(185, 10);
    tft.setTextColor(GREY, ILI9341_NAVY);
    tft.print("BAT:--");
  }

  if (!initialized || bleLabel != lastBleLabel || bleColor != lastBleColor) {
    tft.fillRect(0, 0, 165, 36, ILI9341_NAVY);
    tft.setTextSize(2);
    tft.setCursor(10, 10);
    tft.setTextColor(bleColor, ILI9341_NAVY);
    tft.print(bleLabel);
    lastBleLabel = bleLabel;
    lastBleColor = bleColor;
  }

  // NAVIGATION ARROW
  if (!initialized || dir != lastDir) {
    drawArrow(65, 110, dir);
    lastDir = dir;
  }

  // DISTANCE & ROAD / TRIP RESET BANNER
  if (tripResetActive && (uint32_t)(now - tripResetStartMs) >= TRIP_BANNER_MS)
    tripResetActive = false;
  bool showReset = tripResetActive;
  if (showReset) {
    if (!lastShowReset) {
      tft.fillRect(0, 172, 175, 42, BG);
      tft.setCursor(22, 184);
      tft.setTextSize(2);
      tft.setTextColor(ILI9341_GREEN, BG);
      tft.print("TRIP RESET!");
      lastShowReset = true;
    }
  } else {
    if (lastShowReset || !initialized || distance != lastDist || strcmp(road, lastRoad) != 0) {
      tft.fillRect(0, 172, 175, 42, BG);
      tft.setTextSize(2);
      tft.setTextColor(ILI9341_WHITE, BG);
      tft.setCursor(10, 176);
      if (distance >= 1000)
        tft.printf("%.1f km", distance / 1000.0f);
      else
        tft.printf("%d m", distance);

      tft.setTextSize(1);
      tft.setTextColor(GREY, BG);
      tft.setCursor(10, 200);
      tft.print(road);

      lastDist = distance;
      strncpy(lastRoad, road, sizeof(lastRoad) - 1);
      lastRoad[sizeof(lastRoad) - 1] = '\0';
      lastShowReset = false;
    }
  }

  // SPEED
  int speedInt = (int)roundf(speed);
  if (!initialized || speedInt != lastSpeedInt) {
    tft.fillRect(175, 48, 145, 96, BG);
    tft.setTextSize(6);
    tft.setTextColor(ILI9341_WHITE, BG);
    tft.setCursor(180, 72);
    tft.printf("%d", speedInt);
    lastSpeedInt = speedInt;
  }

  // ODO / TRIP
  double odoTenths = floor(odoKm * 10.0 + 0.5);
  double tripTenths = floor(tripKm * 10.0 + 0.5);
  if (!initialized || odoTenths != lastOdoTenths || tripTenths != lastTripTenths) {
    tft.fillRect(0, 214, 320, 26, PANEL);
    tft.setTextSize(2);
    tft.setTextColor(ILI9341_WHITE, PANEL);
    tft.setCursor(8, 219);
    tft.printf("ODO %.1f", odoKm);
    tft.setCursor(180, 219);
    tft.printf("TRIP %.1f", tripKm);
    lastOdoTenths = odoTenths;
    lastTripTenths = tripTenths;
  }

  initialized = true;
}

// ================= BUTTON =================

void handleButton(uint32_t now) {
  static uint32_t pressedAt = 0;
  static bool resetDone = false;
  static bool previousState = HIGH;

  bool currentState = digitalRead(PIN_BTN);

  if (currentState == LOW && previousState == HIGH) {
    pressedAt = now;
    resetDone = false;
  }

  if (currentState == LOW && !resetDone &&
      pressedAt != 0 && (uint32_t)(now - pressedAt) >= 2000) {
    tripKm = 0.0;
    tripDirty = true;
    tripResetActive = true;
    tripResetStartMs = now;
    resetDone = true;
  }

  if (currentState == HIGH) {
    pressedAt = 0;
    resetDone = false;
  }

  previousState = currentState;
}

// ================= LOG =================

const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "OTHER";
  }
}

void printStatus(uint32_t now) {
  Serial.printf("BOOT %lu | RESET %s | UP %lu s | HEAP %lu (min %lu)\n",
                (unsigned long)bootCount, resetReasonText(),
                (unsigned long)(now / 1000),
                (unsigned long)ESP.getFreeHeap(),
                (unsigned long)ESP.getMinFreeHeap());
}

// ================= SETUP =================

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  prefs.begin("hud_odo", false);
  odoKm = prefs.getDouble("odo", 0.0);
  tripKm = prefs.getDouble("trip", 0.0);

  bootCount = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootCount);

  if (!isfinite(odoKm) || odoKm < 0.0)
    odoKm = 0.0;
  if (!isfinite(tripKm) || tripKm < 0.0)
    tripKm = 0.0;

  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.begin();
  tft.setRotation(1);
  tft.setTextWrap(false);
  tft.fillScreen(BG);

  // LOGO KHỞI ĐỘNG (căn giữa màn 320x240)
  tft.drawRGBBitmap((320 - LOGO_W) / 2, 0, (uint16_t*)logoDMV, LOGO_W, LOGO_H);
  uint32_t splashStart = millis();

  NimBLEDevice::init("DMV-HUD");
  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  NimBLEService* service = server->createService(NUS_SERVICE_UUID);
  NimBLECharacteristic* rx = service->createCharacteristic(
    NUS_RX_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  rx->setCallbacks(new RxCallbacks());
  service->start();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->addServiceUUID(NUS_SERVICE_UUID);
  advertising->enableScanResponse(true);
  advertising->setName("DMV-HUD");
  advertising->start();

  // Giữ logo đủ thời gian rồi mới vào màn hình chính
  while (millis() - splashStart < SPLASH_MS)
    delay(10);
  tft.fillScreen(BG);

  lastTickMs = millis();
  lastSaveMs = millis();
  lastDrawMs = millis();

  Serial.println("DMV TECH HUD 1.7 READY");
  printStatus(millis());

  // Treo loop() quá thời gian watchdog (mặc định 5 giây) thì tự reset
  enableLoopWDT();
}

// ================= LOOP =================

void loop() {
  float currentSpeed;
  int currentDir;
  int currentDist;
  bool connected;
  bool restartAdv;
  uint32_t packetTime;
  char currentRoad[25];

  portENTER_CRITICAL(&dataMux);
  currentSpeed = speedKmh;
  currentDir = turnDir;
  currentDist = distM;
  connected = bleConnected;
  restartAdv = needRestartAdv;
  needRestartAdv = false;
  packetTime = lastPacketMs;
  memcpy(currentRoad, roadText, sizeof(currentRoad));
  portEXIT_CRITICAL(&dataMux);

  // Lấy thời gian SAU khi chụp dữ liệu để now không nhỏ hơn packetTime
  uint32_t now = millis();

  if (!connected && restartAdv) {
    NimBLEDevice::startAdvertising();
  }

  bool fresh = connected &&
               packetTime != 0 &&
               (uint32_t)(now - packetTime) <= BLE_TIMEOUT;

  if (!fresh) {
    currentSpeed = 0.0f;
    currentDir = 0;
    currentDist = 0;

    portENTER_CRITICAL(&dataMux);
    if (lastPacketMs == packetTime) {  // không có gói mới chen vào
      speedKmh = 0.0f;
      turnDir = 0;
      distM = 0;
    }
    portEXIT_CRITICAL(&dataMux);
  }

  uint32_t dtMs = now - lastTickMs;
  lastTickMs = now;

  if (fresh && currentSpeed > ODO_MIN_SPEED && dtMs > 0 && dtMs <= 1000) {
    double dKm = (double)currentSpeed * ((double)dtMs / 3600000.0);
    odoKm += dKm;
    tripKm += dKm;
  }

  handleButton(now);

  if ((uint32_t)(now - lastLogMs) >= LOG_INTERVAL) {
    lastLogMs = now;
    printStatus(now);
  }

  if (tripDirty) {
    prefs.putDouble("trip", tripKm);
    tripDirty = false;
  }

  if ((uint32_t)(now - lastSaveMs) >= SAVE_INTERVAL) {
    lastSaveMs = now;
    prefs.putDouble("odo", odoKm);
    prefs.putDouble("trip", tripKm);
  }

  if ((uint32_t)(now - lastDrawMs) >= DRAW_INTERVAL) {
    lastDrawMs = now;
    // Mất kết nối mà quảng bá đã dừng thì bật lại
    bool advertising = NimBLEDevice::getAdvertising()->isAdvertising();
    if (!connected && !advertising)
      advertising = NimBLEDevice::startAdvertising();

    drawHud(
      now,
      currentSpeed,
      currentDir,
      currentDist,
      currentRoad,
      connected,
      advertising
    );
  }

  delay(2);
}
