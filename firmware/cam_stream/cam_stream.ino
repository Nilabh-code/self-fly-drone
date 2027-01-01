// ============================================================
// Self Fly Drone — firmware v4.1: WiFi video + COLOR negotiation
// Board : ESP32-S3-WROOM-1 N16R8 CAM (Freenove FNK0085 clone)
//
// The drone joins your home WiFi (STA mode) and serves live video
// on the LAN — any device on the same network can watch:
//
//   http://<drone-ip>/          live view page + size buttons
//   http://<drone-ip>/stream    MJPEG (software JPEG, on-device)
//   http://<drone-ip>/frame     single JPEG snapshot
//   http://<drone-ip>/size?name=qqvga|qvga|vga
//   http://<drone-ip>/stats     JSON status
//
// Pixel format: negotiated at boot — YUV422 -> RGB565 -> GRAYSCALE.
// The GC2145 has no hardware JPEG encoder, so frames are encoded on
// the ESP32-S3 with JPEGENC (bitbank2). Runtime switch over serial:
//   FMT yuv422|rgb565|gray
//
// WiFi credentials live in config.h (gitignored) — see
// config.h.example. If STA join fails, the board falls back to its
// own AP ("SelfFlyDrone" / "flydrone123", http://192.168.4.1).
//
// Serial (UART0 @ 921600) control protocol:
//   PING / INFO / WIFI / SIZE <name> / FMT <fmt> / STREAM / STOP
//
// Build:
//   arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi" .
// ============================================================

#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include <JPEGENC.h>
#include "config.h"

// ---- camera DVP pins (Freenove ESP32-S3 CAM clone, verified) ----
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y2_GPIO_NUM     11
#define Y3_GPIO_NUM     9
#define Y4_GPIO_NUM     8
#define Y5_GPIO_NUM     10
#define Y6_GPIO_NUM     12
#define Y7_GPIO_NUM     18
#define Y8_GPIO_NUM     17
#define Y9_GPIO_NUM     16
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM   13

#define SERIAL_BAUD 921600
#define AP_FALLBACK_SSID "SelfFlyDrone"
#define AP_FALLBACK_PASS "flydrone123"

// ---- state ----
static bool g_ready = false;
static int g_w = 0, g_h = 0;
static uint32_t g_pid = 0;
static bool g_serial_streaming = false;
static bool g_wifi_sta = false;
static pixformat_t g_pixfmt = PIXFORMAT_GRAYSCALE;
static framesize_t g_cur_fs = FRAMESIZE_QVGA;

struct SizeEntry {
  framesize_t fs;
  const char *name;
  int w, h;
};
static const SizeEntry SIZES[] = {
    {FRAMESIZE_QQVGA, "qqvga", 160, 120},
    {FRAMESIZE_QVGA,  "qvga",  320, 240},
    {FRAMESIZE_VGA,   "vga",   640, 480},
};
// worst-case JPEG for VGA color input + slack
#define MAX_JPEG ((640 * 480 * 2) + 16384)

static const char *fmt_name(pixformat_t f) {
  switch (f) {
    case PIXFORMAT_YUV422:    return "yuv422";
    case PIXFORMAT_RGB565:    return "rgb565";
    case PIXFORMAT_GRAYSCALE: return "gray";
    default:                  return "?";
  }
}

static int fmt_bytes_per_pixel(pixformat_t f) {
  return (f == PIXFORMAT_RGB565 || f == PIXFORMAT_YUV422) ? 2 : 1;
}

static uint8_t fmt_jpege_type(pixformat_t f) {
  switch (f) {
    case PIXFORMAT_RGB565: return JPEGE_PIXEL_RGB565;
    case PIXFORMAT_YUV422: return JPEGE_PIXEL_YUV422;
    default:               return JPEGE_PIXEL_GRAYSCALE;
  }
}

// ---- camera init ----
static bool init_camera_at(framesize_t size, int w, int h, pixformat_t fmt) {
  esp_camera_deinit();
  delay(100);

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = fmt;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.frame_size = size;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = 2;

  esp_err_t rc = esp_camera_init(&config);
  if (rc != ESP_OK) {
    Serial.printf("ERR INIT %s @ %dx%d: %s\n", fmt_name(fmt), w, h,
                  rc == ESP_ERR_NOT_SUPPORTED ? "NOT_SUPPORTED"
                                              : esp_err_to_name(rc));
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  g_pid = s ? s->id.PID : 0;
  g_pixfmt = fmt;
  g_cur_fs = size;
  g_w = w;
  g_h = h;
  g_ready = true;
  return true;
}

// color-first negotiation at boot
static bool init_camera_ladder() {
  if (init_camera_at(FRAMESIZE_QVGA, 320, 240, PIXFORMAT_YUV422)) return true;
  if (init_camera_at(FRAMESIZE_QVGA, 320, 240, PIXFORMAT_RGB565)) return true;
  return init_camera_at(FRAMESIZE_QVGA, 320, 240, PIXFORMAT_GRAYSCALE);
}

// ---- on-device JPEG encoder (JPEGENC) ----
static JPEGENC jpgenc;
static uint8_t *jpg_buf = nullptr;
static SemaphoreHandle_t jpg_mutex = nullptr;

static size_t encode_frame_jpeg(camera_fb_t *fb) {
  // caller must hold jpg_mutex
  JPEGENCODE enc;
  int bpp = fmt_bytes_per_pixel(g_pixfmt);
  uint8_t subs = (g_pixfmt == PIXFORMAT_GRAYSCALE) ? JPEGE_SUBSAMPLE_444
                                                   : JPEGE_SUBSAMPLE_420;
  if (jpgenc.open(jpg_buf, MAX_JPEG) != JPEGE_SUCCESS) return 0;
  if (jpgenc.encodeBegin(&enc, fb->width, fb->height, fmt_jpege_type(g_pixfmt),
                         subs, JPEGE_Q_MED) != JPEGE_SUCCESS)
    return 0;
  if (jpgenc.addFrame(&enc, fb->buf, fb->width * bpp) != JPEGE_SUCCESS)
    return 0;
  size_t len = jpgenc.close();  // returns total JPEG size
  return (len > 0 && len <= (size_t)MAX_JPEG) ? len : 0;
}

// ---- WiFi: STA on home network, AP fallback ----
static void wifi_start() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // avoid modem-sleep latency on the video stream
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WIFI: joining ");
  Serial.println(WIFI_SSID);

  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500);
    tries++;
  }
  if (WiFi.status() == WL_CONNECTED) {
    g_wifi_sta = true;
    Serial.printf("WIFI: STA connected ip=%s\n",
                  WiFi.localIP().toString().c_str());
  } else {
    Serial.println("WIFI: STA failed -> AP fallback");
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_FALLBACK_SSID, AP_FALLBACK_PASS);
    Serial.printf("WIFI: AP fallback ssid=%s ip=%s\n", AP_FALLBACK_SSID,
                  WiFi.softAPIP().toString().c_str());
  }
}

// ---- HTTP ----
static WebServer server(80);

static const char INDEX_HTML[] =
    "<!DOCTYPE html><html><head><meta name=viewport content='width=device-width,"
    "initial-scale=1'><title>Self Fly Drone</title></head>"
    "<body style='background:#111;color:#eee;font-family:monospace;"
    "text-align:center;margin:0;padding:8px'>"
    "<h3 style='margin:6px'>Self Fly Drone — live</h3>"
    "<img src='/stream' style='max-width:96%;border:2px solid #444;"
    "image-rendering:pixelated'>"
    "<p style='color:#666'>software JPEG on the ESP32-S3</p>"
    "<p>"
    "<button onclick=\"location='/size?name=qqvga'\">QQVGA 160x120</button> "
    "<button onclick=\"location='/size?name=qvga'\">QVGA 320x240</button> "
    "<button onclick=\"location='/size?name=vga'\">VGA 640x480</button>"
    "</p><p id='s' style='color:#888'></p>"
    "<script>fetch('/stats').then(r=>r.json()).then(j=>{"
    "document.getElementById('s').textContent="
    "'ip '+j.ip+(j.sta?' (STA)':' (AP)')+' — '+j.w+'x'+j.h+' '+j.fmt;"
    "}).catch(()=>{});</script></body></html>";

static void handle_index() {
  server.send_P(200, "text/html", INDEX_HTML);
}

static void handle_stream() {
  if (!g_ready) {
    server.send(500, "text/plain", "camera not ready");
    return;
  }
  WiFiClient client = server.client();
  client.print("HTTP/1.1 200 OK\r\n"
               "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
               "Cache-Control: no-store\r\n\r\n");

  while (client.connected()) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      delay(20);
      continue;
    }
    xSemaphoreTake(jpg_mutex, portMAX_DELAY);
    size_t len = encode_frame_jpeg(fb);
    xSemaphoreGive(jpg_mutex);
    esp_camera_fb_return(fb);

    if (len == 0) {
      delay(20);
      continue;
    }
    client.printf("--frame\r\nContent-Type: image/jpeg\r\n"
                  "Content-Length: %u\r\n\r\n", (unsigned)len);
    client.write(jpg_buf, len);
    client.print("\r\n");
  }
}

static void handle_frame() {
  if (!g_ready) {
    server.send(500, "text/plain", "camera not ready");
    return;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    server.send(500, "text/plain", "no frame");
    return;
  }
  xSemaphoreTake(jpg_mutex, portMAX_DELAY);
  size_t len = encode_frame_jpeg(fb);
  xSemaphoreGive(jpg_mutex);
  esp_camera_fb_return(fb);

  if (len == 0) {
    server.send(500, "text/plain", "encode failed");
    return;
  }
  WiFiClient client = server.client();
  client.print("HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\n"
               "Content-Length: ");
  client.print((unsigned)len);
  client.print("\r\n\r\n");
  client.write(jpg_buf, len);
}

static void handle_size() {
  String name = server.arg("name");
  for (unsigned i = 0; i < sizeof(SIZES) / sizeof(SIZES[0]); i++) {
    if (name == SIZES[i].name) {
      g_serial_streaming = false;
      bool ok = init_camera_at(SIZES[i].fs, SIZES[i].w, SIZES[i].h, g_pixfmt);
      server.send(ok ? 200 : 500, "text/plain",
                  ok ? ("OK " + name) : ("ERR " + name));
      return;
    }
  }
  server.send(400, "text/plain", "unknown size (qqvga|qvga|vga)");
}

static void handle_stats() {
  String ip = g_wifi_sta ? WiFi.localIP().toString()
                         : WiFi.softAPIP().toString();
  char buf[192];
  snprintf(buf, sizeof(buf),
           "{\"ip\":\"%s\",\"sta\":%d,\"w\":%d,\"h\":%d,\"pid\":%04X,"
           "\"fmt\":\"%s\",\"ready\":%d}",
           ip.c_str(), g_wifi_sta ? 1 : 0, g_w, g_h, g_pid,
           fmt_name(g_pixfmt), g_ready ? 1 : 0);
  server.send(200, "application/json", buf);
}

// ---- serial frame protocol (raw frames, kept for fallback) ----
static void send_serial_frame() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  uint8_t hdr[8];
  uint32_t len = fb->len;
  hdr[0] = 0xA5;
  hdr[1] = 0x5A;
  hdr[2] = len & 0xFF;
  hdr[3] = (len >> 8) & 0xFF;
  hdr[4] = (len >> 16) & 0xFF;
  hdr[5] = (len >> 24) & 0xFF;
  uint16_t csum = 0;
  for (uint32_t i = 0; i < len; i++) csum += fb->buf[i];
  hdr[6] = csum & 0xFF;
  hdr[7] = (csum >> 8) & 0xFF;
  Serial.write(hdr, 8);
  Serial.write(fb->buf, len);
  esp_camera_fb_return(fb);
}

static void handle_serial_cmd(char *c) {
  if (!strcmp(c, "PING")) {
    Serial.println("PONG");
  } else if (!strcmp(c, "INFO")) {
    Serial.printf("INFO pid=%04X w=%d h=%d fmt=%s ready=%d\n",
                  g_pid, g_w, g_h, fmt_name(g_pixfmt), g_ready);
  } else if (!strcmp(c, "WIFI")) {
    if (g_wifi_sta)
      Serial.printf("WIFI sta ip=%s\n", WiFi.localIP().toString().c_str());
    else
      Serial.printf("WIFI ap ip=%s\n", WiFi.softAPIP().toString().c_str());
  } else if (!strncmp(c, "FMT ", 4)) {
    const char *name = c + 4;
    pixformat_t fmt;
    if (!strcmp(name, "yuv422"))      fmt = PIXFORMAT_YUV422;
    else if (!strcmp(name, "rgb565")) fmt = PIXFORMAT_RGB565;
    else if (!strcmp(name, "gray"))   fmt = PIXFORMAT_GRAYSCALE;
    else {
      Serial.println("ERR FMT unknown (yuv422|rgb565|gray)");
      return;
    }
    g_serial_streaming = false;
    bool ok = init_camera_at(g_cur_fs, g_w, g_h, fmt);
    Serial.printf("%s FMT %s %dx%d\n", ok ? "OK" : "ERR", name, g_w, g_h);
  } else if (!strncmp(c, "SIZE ", 5)) {
    const char *name = c + 5;
    for (unsigned i = 0; i < sizeof(SIZES) / sizeof(SIZES[0]); i++) {
      if (!strcmp(name, SIZES[i].name)) {
        g_serial_streaming = false;
        bool ok = init_camera_at(SIZES[i].fs, SIZES[i].w, SIZES[i].h, g_pixfmt);
        Serial.printf("%s SIZE %s %dx%d\n", ok ? "OK" : "ERR", name,
                      SIZES[i].w, SIZES[i].h);
        return;
      }
    }
    Serial.println("ERR SIZE unknown (qqvga|qvga|vga)");
  } else if (!strcmp(c, "STREAM")) {
    if (!g_ready) {
      Serial.println("ERR camera not ready");
      return;
    }
    g_serial_streaming = true;
    Serial.println("STREAMING");
  } else if (!strcmp(c, "STOP")) {
    g_serial_streaming = false;
    Serial.println("STOPPED");
  } else if (c[0]) {
    Serial.println("ERR UNKNOWN");
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(600);
  Serial.println("BOOT v4.1 wifi-video color-negotiation");

  pinMode(2, OUTPUT);  // heartbeat LED

  jpg_mutex = xSemaphoreCreateMutex();
  jpg_buf = (uint8_t *)ps_malloc(MAX_JPEG);
  if (!jpg_buf) {
    Serial.println("ERR no PSRAM for JPEG buffer");
    while (true) {
      digitalWrite(2, !digitalRead(2));
      delay(100);
    }
  }

  if (!init_camera_ladder()) {
    Serial.println("ERR camera init failed — check FPC seating");
    while (true) {
      digitalWrite(2, !digitalRead(2));
      delay(100);
    }
  }
  Serial.printf("READY pid=%04X %dx%d %s\n", g_pid, g_w, g_h,
                fmt_name(g_pixfmt));

  wifi_start();

  server.on("/", handle_index);
  server.on("/stream", handle_stream);
  server.on("/frame", handle_frame);
  server.on("/size", handle_size);
  server.on("/stats", handle_stats);
  server.begin();
  Serial.println("HTTP: up");
}

unsigned long last_wifi_check = 0;

void loop() {
  server.handleClient();

  // keep STA alive (AP fallback only engages at boot; ESP32 auto-reconnect
  // handles transient router drops)
  if (g_wifi_sta && WiFi.status() != WL_CONNECTED &&
      millis() - last_wifi_check > 30000) {
    last_wifi_check = millis();
    Serial.println("WIFI: link lost — reconnecting");
    WiFi.reconnect();
  }

  // serial control protocol
  static char cmd[32];
  static int cmdlen = 0;
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdlen > 0) {
        cmd[cmdlen] = 0;
        handle_serial_cmd(cmd);
        cmdlen = 0;
      }
    } else if (cmdlen < (int)sizeof(cmd) - 1) {
      cmd[cmdlen++] = ch;
    }
  }

  if (g_serial_streaming && g_ready) {
    send_serial_frame();
  }

  digitalWrite(2, !digitalRead(2));  // heartbeat
  delay(1);
}