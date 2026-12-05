/*
  FRAME MVP v1
  One constant photo. Sent from a phone over Bluetooth LE. Saved in the frame's flash,
  so it stays on screen after power cuts and after the phone's Bluetooth is turned off.

  Board: ESP32-2432S028 "Cheap Yellow Display" (2.8 inch, 240 x 320).
  Libraries: LovyanGFX (install it from the Library Manager).
  Board package: "esp32 by Espressif Systems" version 2.0.17.
  Arduino IDE settings: Board = "ESP32 Dev Module", Partition Scheme = "No OTA (2MB APP/2MB SPIFFS)".
*/

#define LGFX_USE_V1
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <LovyanGFX.hpp>
#include <LittleFS.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// ===================== SETTINGS YOU MAY CHANGE =====================
#define PIN_CODE        "1234"   // exactly 4 digits. The phone page must send the same PIN.
#define PANEL_ST7789    1        // 0 = ILI9341 (most boards). 1 = ST7789 (some newer boards).
#define INVERT_COLORS   0        // set 1 if colours look inverted (white looks black)
#define SWAP_RED_BLUE   0        // set 1 if reds and blues are swapped
#define SCREEN_ROTATION 0        // 0 = portrait 240x320, 1 or 3 = landscape 320x240, 2 = portrait upside down
#define BRIGHTNESS      200      // 0 to 255
#define MAX_JPEG_BYTES  60000    // largest photo file accepted
// ====================================================================

static const char* SVC_UUID    = "f0a10001-0001-4a1e-9c10-0a11a0f10001";
static const char* RX_UUID     = "f0a10002-0001-4a1e-9c10-0a11a0f10001";
static const char* STATUS_UUID = "f0a10003-0001-4a1e-9c10-0a11a0f10001";

// ---------- screen driver for the CYD board ----------
class LGFX : public lgfx::LGFX_Device {
#if PANEL_ST7789
  lgfx::Panel_ST7789 _panel;
#else
  lgfx::Panel_ILI9341 _panel;
#endif
  lgfx::Bus_SPI _bus;
  lgfx::Light_PWM _light;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read = 16000000;
      cfg.spi_3wire = false;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 14;
      cfg.pin_mosi = 13;
      cfg.pin_miso = 12;
      cfg.pin_dc = 2;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = 15;
      cfg.pin_rst = -1;
      cfg.pin_busy = -1;
      cfg.memory_width = 240;
      cfg.memory_height = 320;
      cfg.panel_width = 240;
      cfg.panel_height = 320;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.readable = false;
      cfg.invert = INVERT_COLORS ? true : false;
      cfg.rgb_order = SWAP_RED_BLUE ? true : false;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl = 21;
      cfg.invert = false;
      cfg.freq = 44100;
      cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

static LGFX tft;

// ---------- shared state ----------
static BLECharacteristic* pStatus = nullptr;
static String devName;
static String statusMsg = "ready";
static bool havePhoto = false;
static unsigned long bootMs = 0;
static unsigned long bootHoldStart = 0;

static void setStatus(const char* s);

// ---- PROTOCOL BEGIN (this block is tested on a computer; keep it plain C++) ----
static uint8_t* rxBuf = nullptr;
static uint32_t rxExpected = 0;
static uint32_t rxLen = 0;
static bool receiving = false;
static volatile bool commitPending = false;
static volatile bool committing = false;

static uint32_t crc32_calc(const uint8_t* d, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

static void rxReset() {
  if (rxBuf) { free(rxBuf); rxBuf = nullptr; }
  receiving = false;
  rxLen = 0;
  rxExpected = 0;
}

static uint32_t le32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Packets from the phone:
//   BEGIN: 0x01, size (4 bytes, little endian), PIN (4 ASCII characters)
//   DATA : 0x02, up to ~200 bytes of the JPEG file
//   END  : 0x03, CRC32 of the whole file (4 bytes, little endian)
static void handlePacket(const uint8_t* d, size_t n) {
  if (n < 1) return;
  switch (d[0]) {
    case 0x01: {
      if (commitPending || committing) { setStatus("err:busy"); return; }
      if (n < 9) { setStatus("err:begin"); return; }
      if (memcmp(d + 5, PIN_CODE, 4) != 0) { setStatus("err:pin"); return; }
      uint32_t size = le32(d + 1);
      if (size == 0 || size > MAX_JPEG_BYTES) { setStatus("err:size"); return; }
      rxReset();
      rxBuf = (uint8_t*)malloc(size);
      if (!rxBuf) { setStatus("err:memory"); return; }
      rxExpected = size;
      rxLen = 0;
      receiving = true;
      setStatus("ok:begin");
      break;
    }
    case 0x02: {
      if (!receiving) { setStatus("err:order"); return; }
      size_t m = n - 1;
      if (rxLen + m > rxExpected) { rxReset(); setStatus("err:overflow"); return; }
      memcpy(rxBuf + rxLen, d + 1, m);
      rxLen += (uint32_t)m;
      break;
    }
    case 0x03: {
      if (!receiving || n < 5) { setStatus("err:order"); return; }
      uint32_t crc = le32(d + 1);
      if (rxLen != rxExpected) { rxReset(); setStatus("err:short"); return; }
      if (crc32_calc(rxBuf, rxLen) != crc) { rxReset(); setStatus("err:crc"); return; }
      receiving = false;
      commitPending = true;
      setStatus("ok:received");
      break;
    }
    default:
      setStatus("err:cmd");
  }
}
// ---- PROTOCOL END ----

static void updateStatusChar() {
  if (!pStatus) return;
  String s = "v1;w=" + String(tft.width()) + ";h=" + String(tft.height()) +
             ";photo=" + String(havePhoto ? 1 : 0) + ";st=" + statusMsg;
  pStatus->setValue((uint8_t*)s.c_str(), s.length());
}

static void setStatus(const char* s) {
  statusMsg = s;
  updateStatusChar();
}

// ---------- screen helpers ----------
static void centerText(const char* s, int y, float size, uint32_t color) {
  tft.setTextSize(size);
  tft.setTextColor(color);
  int w = tft.textWidth(s);
  tft.drawString(s, (tft.width() - w) / 2, y);
}

static void showWaiting() {
  tft.fillScreen(0x0000);
  int h = tft.height();
  centerText("Waiting for", h / 2 - 34, 2, 0xFFFF);
  centerText("a photo", h / 2 - 14, 2, 0xFFFF);
  centerText(devName.c_str(), h / 2 + 16, 2, 0x07FF);
  centerText("Open the uploader", h / 2 + 50, 1, 0xBDF7);
  centerText("page on your phone", h / 2 + 62, 1, 0xBDF7);
}

static bool drawStored() {
  File f = LittleFS.open("/photo.jpg", "r");
  if (!f) return false;
  size_t n = f.size();
  if (n == 0 || n > MAX_JPEG_BYTES) { f.close(); return false; }
  uint8_t* b = (uint8_t*)malloc(n);
  if (!b) { f.close(); return false; }
  size_t got = f.read(b, n);
  f.close();
  bool ok = false;
  if (got == n) {
    tft.startWrite();
    tft.fillScreen(0x0000);
    ok = tft.drawJpg(b, n, 0, 0);
    tft.endWrite();
  }
  free(b);
  return ok;
}

static bool savePhoto(const uint8_t* data, size_t n) {
  File f = LittleFS.open("/photo.tmp", "w");
  if (!f) return false;
  size_t w = f.write(data, n);
  f.close();
  if (w != n) { LittleFS.remove("/photo.tmp"); return false; }
  if (!LittleFS.rename("/photo.tmp", "/photo.jpg")) {
    LittleFS.remove("/photo.jpg");
    if (!LittleFS.rename("/photo.tmp", "/photo.jpg")) return false;
  }
  return true;
}

// ---------- Bluetooth callbacks ----------
class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    auto v = c->getValue();
    handlePacket((const uint8_t*)v.c_str(), (size_t)v.length());
  }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onDisconnect(BLEServer* s) override {
    if (!commitPending && !committing) rxReset();
    BLEDevice::startAdvertising();
  }
};

void setup() {
  Serial.begin(115200);
  bootMs = millis();

  pinMode(4, OUTPUT);  pinMode(16, OUTPUT);  pinMode(17, OUTPUT);
  digitalWrite(4, HIGH);  digitalWrite(16, HIGH);  digitalWrite(17, HIGH);  // RGB LED off
  pinMode(0, INPUT_PULLUP);

  uint64_t mac = ESP.getEfuseMac();
  char nm[20];
  snprintf(nm, sizeof(nm), "Frame-%02X%02X", (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));
  devName = nm;

  tft.init();
  tft.setRotation(SCREEN_ROTATION);
  tft.setBrightness(BRIGHTNESS);
  tft.fillScreen(0x0000);

  bool fsOk = LittleFS.begin(true);
  if (!fsOk) {
    centerText("Storage error", tft.height() / 2, 2, 0xF800);
  } else if (drawStored()) {
    havePhoto = true;
  } else {
    showWaiting();
  }

  BLEDevice::init(devName.c_str());
  BLEDevice::setMTU(517);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService* svc = server->createService(SVC_UUID);

  BLECharacteristic* rx = svc->createCharacteristic(RX_UUID, BLECharacteristic::PROPERTY_WRITE);
  rx->setCallbacks(new RxCallbacks());

  pStatus = svc->createCharacteristic(STATUS_UUID, BLECharacteristic::PROPERTY_READ);
  updateStatusChar();

  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Frame MVP ready: " + devName);
}

void loop() {
  if (commitPending) {
    committing = true;
    commitPending = false;
    bool ok = savePhoto(rxBuf, rxLen);
    if (ok) ok = drawStored();
    if (ok) havePhoto = true;
    rxReset();
    setStatus(ok ? "ok:saved" : "err:store");
    committing = false;
  }

  // Hold the BOOT button for 3 seconds, in the first 20 seconds after power-on, to erase the photo.
  if (millis() - bootMs < 20000UL) {
    if (digitalRead(0) == LOW) {
      if (bootHoldStart == 0) bootHoldStart = millis();
      if (millis() - bootHoldStart > 3000UL) {
        LittleFS.remove("/photo.jpg");
        havePhoto = false;
        showWaiting();
        setStatus("ok:erased");
        bootHoldStart = 0;
        delay(1500);
      }
    } else {
      bootHoldStart = 0;
    }
  }
  delay(10);
}
