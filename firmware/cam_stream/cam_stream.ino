// ============================================================
// Self Fly Drone — firmware v3: SERIAL FRAME PROTOCOL
// Board : ESP32-S3-WROOM-1 N16R8 CAM (Freenove FNK0085 clone)
//
// Architecture: the laptop is the vision computer over USB.
// No WiFi, no httpd — the drone talks raw frames over UART0.
//
// UART0 @ 921600 8N1. Commands are ASCII lines from the laptop;
// frames flow drone→laptop as binary:
//
//   [0xA5][0x5A][uint32 LE length][payload][uint16 LE checksum]
//
//   checksum = (sum of payload bytes) & 0xFFFF
//
// Commands (laptop → drone):
//   PING            → "PONG"
//   INFO            → "INFO pid=<hex> w=<n> h=<n> bytes=<n> ready=<n>"
//   SIZE qqvga|qvga|vga → re-init camera grayscale at that size
//   STREAM          → "STREAMING", then frames flow continuously
//   STOP            → "STOPPED"
//
// Build:
//   arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi" .
// ============================================================

#include "esp_camera.h"
#include <string.h>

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

// ---- active camera state ----
static bool g_ready = false;
static int g_w = 0, g_h = 0;
static uint32_t g_pid = 0;
static bool g_streaming = false;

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

// ---- camera init (grayscale; this sensor has no JPEG encoder) ----
static bool init_camera_at(framesize_t size, int w, int h) {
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
  config.pixel_format = PIXFORMAT_GRAYSCALE;  // raw-only sensor
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.frame_size = size;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = 2;

  esp_err_t rc = esp_camera_init(&config);
  if (rc != ESP_OK) {
    Serial.printf("ERR INIT %s @ %dx%d: %s\n",
                  rc == ESP_ERR_NOT_SUPPORTED ? "NOT_SUPPORTED" : esp_err_to_name(rc),
                  w, h);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  g_pid = s ? s->id.PID : 0;
  g_w = w;
  g_h = h;
  g_ready = true;
  return true;
}

// ---- one frame over the wire ----
static void send_frame() {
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

// ---- command handling ----
static void handle_cmd(char *c) {
  if (!strcmp(c, "PING")) {
    Serial.println("PONG");
  } else if (!strcmp(c, "INFO")) {
    Serial.printf("INFO pid=%04X w=%d h=%d bytes=%d ready=%d\n",
                  g_pid, g_w, g_h, g_w * g_h, g_ready);
  } else if (!strncmp(c, "SIZE ", 5)) {
    const char *name = c + 5;
    for (unsigned i = 0; i < sizeof(SIZES) / sizeof(SIZES[0]); i++) {
      if (!strcmp(name, SIZES[i].name)) {
        g_streaming = false;
        if (init_camera_at(SIZES[i].fs, SIZES[i].w, SIZES[i].h)) {
          Serial.printf("OK SIZE %s %dx%d\n", SIZES[i].name, SIZES[i].w, SIZES[i].h);
        } else {
          Serial.printf("ERR SIZE %s\n", SIZES[i].name);
        }
        return;
      }
    }
    Serial.println("ERR SIZE unknown (qqvga|qvga|vga)");
  } else if (!strcmp(c, "STREAM")) {
    if (!g_ready) {
      Serial.println("ERR camera not ready");
      return;
    }
    g_streaming = true;
    Serial.println("STREAMING");
  } else if (!strcmp(c, "STOP")) {
    g_streaming = false;
    Serial.println("STOPPED");
  } else if (c[0]) {
    Serial.println("ERR UNKNOWN");
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(600);
  Serial.println("BOOT v3 serial-protocol");

  pinMode(2, OUTPUT);  // heartbeat LED

  // QQVGA grayscale: 19,200 bytes/frame ≈ 4.8 fps at 921600 baud
  if (!init_camera_at(FRAMESIZE_QQVGA, 160, 120)) {
    Serial.println("ERR camera init failed — check FPC seating");
    while (true) {
      digitalWrite(2, !digitalRead(2));
      delay(100);
    }
  }
  Serial.printf("READY pid=%04X 160x120 gray\n", g_pid);
}

void loop() {
  // drain any pending commands first (line-buffered)
  static char cmd[32];
  static int cmdlen = 0;
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdlen > 0) {
        cmd[cmdlen] = 0;
        handle_cmd(cmd);
        cmdlen = 0;
      }
    } else if (cmdlen < (int)sizeof(cmd) - 1) {
      cmd[cmdlen++] = ch;
    }
  }

  if (g_streaming && g_ready) {
    send_frame();
  }

  digitalWrite(2, !digitalRead(2));  // heartbeat
  delay(1);
}