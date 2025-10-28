// ==== Hyperdrive BLE + WiFi Camera Stream (XIAO ESP32S3 Sense, STA) ====
// - BLE control/telemetry + Wi-Fi STA MJPEG stream (fallback to SoftAP if STA fails)
// - IMPORTANT: Keeps Wi-Fi modem sleep ENABLED for BLE coexistence (no PS disable)
// - Target: Seeed Studio XIAO ESP32S3 Sense (OV2640/OV5640)
// - Board setting: PSRAM Enabled

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>

#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_wifi.h"
#include <ESPmDNS.h>

extern "C"
{
#include "esp_coexist.h"
}

// -------------------- BLE service/characteristics ----------------
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
// Control (write)
#define CHAR_GO_RIGHT_UUID "11111111-1111-1111-1111-111111111101"
#define CHAR_GO_LEFT_UUID "11111111-1111-1111-1111-111111111102"
#define CHAR_POWERUP_ACT_UUID "11111111-1111-1111-1111-111111111103"
#define CHAR_BRAKE_UUID "11111111-1111-1111-1111-111111111104"
// Telemetry (notify/read)
#define CHAR_POWERUP_HIT_UUID "22222222-2222-2222-2222-222222222201"
#define CHAR_POSITION_UUID "22222222-2222-2222-2222-222222222202"
#define CHAR_BATTERY_UUID "22222222-2222-2222-2222-222222222203"

// -------------------- Wi-Fi credentials (STA) --------------------
static const char *STA_SSID = "ND-guest";
static const char *STA_PASS = "";
static const char *HOSTNAME = "hyperdrivecam";

// -------------------- SoftAP fallback config ---------------------
static const char *AP_SSID = "HyperdriveCam";
static const char *AP_PASS = "hyperdrive";

// -------------------- Camera pin map (XIAO ESP32S3 Sense) --------
#define CAM_XCLK_GPIO_NUM 10
#define CAM_PCLK_GPIO_NUM 13
#define CAM_VSYNC_GPIO_NUM 38
#define CAM_HREF_GPIO_NUM 47
#define CAM_SIOD_GPIO_NUM 40 // SCCB SDA
#define CAM_SIOC_GPIO_NUM 39 // SCCB SCL
#define CAM_Y9_GPIO_NUM 48
#define CAM_Y8_GPIO_NUM 11
#define CAM_Y7_GPIO_NUM 12
#define CAM_Y6_GPIO_NUM 14
#define CAM_Y5_GPIO_NUM 16
#define CAM_Y4_GPIO_NUM 18
#define CAM_Y3_GPIO_NUM 17
#define CAM_Y2_GPIO_NUM 15
#define CAM_PWDN_GPIO_NUM -1
#define CAM_RESET_GPIO_NUM -1
#define CAM_XCLK_FREQ 20000000

// -------------------- App state ------------------------
const int buttonPin = 0; // BOOT button (GPIO0)
volatile bool goRight = false;
volatile bool goLeft = false;
volatile bool powerUpActivate = false;
volatile bool brakeEngaged = false;

volatile bool powerUpHit = false;
volatile int16_t position = 0;
volatile uint8_t batteryPct = 100;

// -------------------- BLE objects ----------------------
BLECharacteristic *chGoRight;
BLECharacteristic *chGoLeft;
BLECharacteristic *chPowerUpAct;
BLECharacteristic *chBrake;
BLECharacteristic *chPowerUpHit;
BLECharacteristic *chPosition;
BLECharacteristic *chBattery;
volatile bool deviceConnected = false;

class ServerCallbacks : public BLEServerCallbacks
{
  void onConnect(BLEServer *pServer) override
  {
    Serial.println("Device Connected");
    deviceConnected = true;
  }
  void onDisconnect(BLEServer *pServer) override
  {
    Serial.println("Device Disconnected");
    deviceConnected = false;
    pServer->startAdvertising();
  }
};

class BoolWriteCallback : public BLECharacteristicCallbacks
{
public:
  BoolWriteCallback(volatile bool *target, const char *label) : _target(target), _label(label) {}
  void onWrite(BLECharacteristic *pCharacteristic) override
  {
    std::string value = pCharacteristic->getValue();
    if (value.empty())
      return;
    uint8_t v = static_cast<uint8_t>(value[0]);
    bool state = (v != 0);
    *_target = state;
    Serial.print(_label);
    Serial.print(": ");
    Serial.println(state ? "1" : "0");
  }

private:
  volatile bool *_target;
  const char *_label;
};

static void notifyBool(BLECharacteristic *ch, bool b)
{
  if (!deviceConnected)
    return;
  uint8_t v = b ? 1 : 0;
  ch->setValue(&v, 1);
  ch->notify();
}
static void notifyI16(BLECharacteristic *ch, int16_t v)
{
  if (!deviceConnected)
    return;
  ch->setValue((uint8_t *)&v, sizeof(v));
  ch->notify();
}
static void notifyU8(BLECharacteristic *ch, uint8_t v)
{
  if (!deviceConnected)
    return;
  ch->setValue(&v, 1);
  ch->notify();
}

// -------------------- HTTP server (camera) -----------------------
httpd_handle_t stream_httpd = nullptr;

static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace; boundary=frame";
static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static volatile uint32_t active_stream_clients = 0;

static esp_err_t index_handler(httpd_req_t *req)
{
  static const char PROGMEM INDEX_HTML[] =
      "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>HyperdriveCam</title></head><body style='margin:0;background:#111;color:#eee;font-family:sans-serif'>"
      "<div style='padding:8px'><h2>HyperdriveCam</h2>"
      "<p>MJPEG stream below. Endpoint: <code>/stream</code></p></div>"
      "<img src='/stream' style='width:100%;height:auto;display:block'/>"
      "</body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t stream_handler(httpd_req_t *req)
{
  camera_fb_t *fb = nullptr;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t *_jpg_buf = nullptr;

  // *** CRITICAL: Keep modem sleep ENABLED with BLE ***
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  WiFi.setSleep(true);
  esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);

  active_stream_clients++;
  httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  while (true)
  {
    fb = esp_camera_fb_get();
    if (!fb)
    {
      Serial.println("[CAM] esp_camera_fb_get failed");
      res = ESP_FAIL;
      break;
    }

    if (fb->format == PIXFORMAT_JPEG)
    {
      _jpg_buf_len = fb->len;
      _jpg_buf = fb->buf;
    }
    else
    {
      res = ESP_FAIL;
      esp_camera_fb_return(fb);
      break;
    }

    if (httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY)) != ESP_OK)
    {
      res = ESP_FAIL;
      esp_camera_fb_return(fb);
      break;
    }

    char part_buf[64];
    int hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, _jpg_buf_len);
    if (httpd_resp_send_chunk(req, part_buf, hlen) != ESP_OK)
    {
      res = ESP_FAIL;
      esp_camera_fb_return(fb);
      break;
    }

    if (httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len) != ESP_OK)
    {
      res = ESP_FAIL;
      esp_camera_fb_return(fb);
      break;
    }

    esp_camera_fb_return(fb);

    // Small yield; with PS enabled this prevents long Wi-Fi bursts starving BLE.
    delay(2);
  }

  active_stream_clients--;
  // Stay in PS MIN_MODEM always (BLE is on)
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  WiFi.setSleep(true);
  esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);

  return res;
}

static void startCameraServer()
{
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  config.lru_purge_enable = true;
  config.send_wait_timeout = 10;
  config.recv_wait_timeout = 10;

  httpd_uri_t index_uri = {.uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = nullptr};
  httpd_uri_t stream_uri = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = nullptr};

  if (httpd_start(&stream_httpd, &config) == ESP_OK)
  {
    httpd_register_uri_handler(stream_httpd, &index_uri);
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println("[HTTP] Camera server started: / and /stream");
  }
  else
  {
    Serial.println("[HTTP] Failed to start camera server");
  }
}

// -------------------- Camera init -------------------------------
static bool init_camera()
{
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_Y2_GPIO_NUM;
  config.pin_d1 = CAM_Y3_GPIO_NUM;
  config.pin_d2 = CAM_Y4_GPIO_NUM;
  config.pin_d3 = CAM_Y5_GPIO_NUM;
  config.pin_d4 = CAM_Y6_GPIO_NUM;
  config.pin_d5 = CAM_Y7_GPIO_NUM;
  config.pin_d6 = CAM_Y8_GPIO_NUM;
  config.pin_d7 = CAM_Y9_GPIO_NUM;
  config.pin_xclk = CAM_XCLK_GPIO_NUM;
  config.pin_pclk = CAM_PCLK_GPIO_NUM;
  config.pin_vsync = CAM_VSYNC_GPIO_NUM;
  config.pin_href = CAM_HREF_GPIO_NUM;
  config.pin_sccb_sda = CAM_SIOD_GPIO_NUM;
  config.pin_sccb_scl = CAM_SIOC_GPIO_NUM;
  config.pin_pwdn = CAM_PWDN_GPIO_NUM;
  config.pin_reset = CAM_RESET_GPIO_NUM;
  config.xclk_freq_hz = CAM_XCLK_FREQ;

  // Start conservative to reduce airtime while PS is enabled
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_QQVGA; // 160x120; raise to QVGA if stable
  config.jpeg_quality = 22;            // 18–28: higher = smaller, faster to send
  config.fb_count = 2;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  if (esp_camera_init(&config) != ESP_OK)
  {
    Serial.println("[CAM] esp_camera_init failed");
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s)
  {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
    s->set_framesize(s, config.frame_size);
    s->set_quality(s, config.jpeg_quality);
  }
  Serial.println("[CAM] Camera initialized");
  return true;
}

// -------------------- Wi-Fi (STA with fallback to SoftAP) -------
static void start_softap_fallback()
{
  WiFi.mode(WIFI_AP);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM); // BLE coexist requirement
  WiFi.setSleep(true);
  if (!WiFi.softAP(AP_SSID, AP_PASS))
  {
    Serial.println("[WiFi] SoftAP start FAILED");
    return;
  }
  IPAddress ip = WiFi.softAPIP();
  Serial.printf("[WiFi] SoftAP %s started, IP: %s\n", AP_SSID, ip.toString().c_str());
  Serial.println("[WiFi] Open http://192.168.4.1/ (stream at /stream)");
}

static bool init_wifi_sta(uint32_t connect_timeout_ms = 12000, int max_attempts = 2)
{
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(HOSTNAME);

  // Keep PS on for BLE coexist (DO NOT disable it while BT is active)
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  WiFi.setSleep(true);

  // Optional: moderate TX power to reduce airtime contention
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  Serial.printf("[WiFi] Connecting to SSID: %s\n", STA_SSID);
  WiFi.begin(STA_SSID, STA_PASS);

  int attempt = 0;
  while (attempt < max_attempts)
  {
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - start) < connect_timeout_ms)
    {
      delay(100);
    }
    if (WiFi.status() == WL_CONNECTED)
    {
      Serial.println("[WiFi] Connected");
      IPAddress ip = WiFi.localIP();
      Serial.printf("[WiFi] IP: %s\n", ip.toString().c_str());

      if (MDNS.begin(HOSTNAME))
      {
        MDNS.addService("http", "tcp", 80);
        Serial.printf("[mDNS] http://%s.local/\n", HOSTNAME);
      }
      else
      {
        Serial.println("[mDNS] start failed");
      }
      return true;
    }
    attempt++;
    Serial.printf("[WiFi] Connect retry %d/%d\n", attempt, max_attempts);
    delay(250);
  }
  Serial.println("[WiFi] STA connect failed");
  return false;
}

static void setup_wifi_events()
{
  WiFi.onEvent([](arduino_event_id_t event, arduino_event_info_t info)
               {
    switch (event) {
      case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
        Serial.printf("[WiFi] STA disconnected (reason=%d), reconnecting...\n", info.wifi_sta_disconnected.reason);
        esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
        WiFi.setSleep(true);
        break;
      case ARDUINO_EVENT_WIFI_STA_GOT_IP:
        Serial.printf("[WiFi] Got IP: %s\n", WiFi.localIP().toString().c_str());
        break;
      default: break;
    } });
}

// -------------------- Setup -------------------------------------
void setup()
{
  Serial.begin(115200);
  pinMode(buttonPin, INPUT_PULLUP);

  // BLE init
  BLEDevice::init("Hyperdrive_Car");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService *service = server->createService(SERVICE_UUID);

  chGoRight = service->createCharacteristic(CHAR_GO_RIGHT_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  chGoLeft = service->createCharacteristic(CHAR_GO_LEFT_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  chPowerUpAct = service->createCharacteristic(CHAR_POWERUP_ACT_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  chBrake = service->createCharacteristic(CHAR_BRAKE_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);

  chGoRight->setCallbacks(new BoolWriteCallback(&goRight, "goRight"));
  chGoLeft->setCallbacks(new BoolWriteCallback(&goLeft, "goLeft"));
  chPowerUpAct->setCallbacks(new BoolWriteCallback(&powerUpActivate, "powerUpActivate"));
  chBrake->setCallbacks(new BoolWriteCallback(&brakeEngaged, "brake"));

  chPowerUpHit = service->createCharacteristic(CHAR_POWERUP_HIT_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  chPosition = service->createCharacteristic(CHAR_POSITION_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  chBattery = service->createCharacteristic(CHAR_BATTERY_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);

  chPowerUpHit->addDescriptor(new BLE2902());
  chPosition->addDescriptor(new BLE2902());
  chBattery->addDescriptor(new BLE2902());

  {
    uint8_t zero = 0;
    int16_t pos0 = 0;
    chPowerUpHit->setValue(&zero, 1);
    chPosition->setValue((uint8_t *)&pos0, sizeof(pos0));
  }

  service->start();
  BLEAdvertising *adv = server->getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  adv->start();
  Serial.println("BLE ready with 4 control + 3 telemetry fields");

  // Camera
  if (!init_camera())
  {
    Serial.println("FATAL: Camera init failed");
  }

  // Wi-Fi
  setup_wifi_events();
  bool sta_ok = init_wifi_sta();
  if (!sta_ok)
  {
    Serial.println("[WiFi] Falling back to SoftAP");
    start_softap_fallback();
  }

  startCameraServer();
}

// -------------------- Loop --------------------------------------
unsigned long lastUpdateMs = 0;
const uint32_t updateIntervalMs = 100; // ~10 Hz

void loop()
{
  // Button one-shot notify
  static bool lastBtn = true;
  bool btn = digitalRead(buttonPin) == HIGH; // true when not pressed with pull-up
  if (lastBtn && !btn)
  { // pressed (falling edge)
    powerUpHit = true;
    notifyBool(chPowerUpHit, true);
    powerUpHit = false;
    notifyBool(chPowerUpHit, false);
  }
  lastBtn = btn;

  // Position & battery updates
  unsigned long now = millis();
  if (now - lastUpdateMs >= updateIntervalMs)
  {
    lastUpdateMs = now;

    int16_t delta = 0;
    if (!brakeEngaged)
    {
      if (goRight && !goLeft)
        delta = 1;
      if (goLeft && !goRight)
        delta = -1;
    }
    if (delta != 0)
    {
      position += delta;
      notifyI16(chPosition, position);
    }
    notifyU8(chBattery, batteryPct);
  }
}
