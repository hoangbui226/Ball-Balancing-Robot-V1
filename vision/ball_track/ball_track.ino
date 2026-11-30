#include <Arduino.h>
#include <atomic>
#include <string.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_config.h"

// Robot sketch. Finds an orange ball in the camera's own YUV422 picture, no JPEG.
// Close the Serial Monitor, then run:
//   python vision/ball_track/view.py --port COM7
// USB baud must match kBaud in view.py.
// GPIO13 carries "x: 1, y: 2, frame: 43, q: 21000, det: 3000" at 460800 to STM32 PA10.
// q: microseconds from the camera frame timestamp (start of readout) to the start of locate().
//    It holds the frame readout, the DMA copy and the wait for the detect task.
// det: microseconds locate() took. The line goes out right after.
// x and y are in half pixels. They are the centroid of the orange pixels around the ball.
// frame is milliseconds since the previous camera frame. Nothing is estimated between frames.
// The ball line goes out every frame. The picture goes out over USB only after view.py has opened
// (its first "S" line), and only when the USB buffer has room, so a picture never holds up the position line.
// view.py then updates a few times a second. The stream stays on until the ESP32 is reset; while it runs,
// the camera driver drops about a quarter of the frames, so reset before running the robot.
// The picture header also carries the result, so view.py draws exactly what the STM32 gets.
// Lines that start with S set brightness, contrast, saturation, exposure, gain, white balance, auto exposure, light.
// Lines that start with O set the orange test: "O cr_min cb_max y_min".
//
// The OV2640 sends YUV422 as Y0 U Y1 V: two pixels share one U and one V.
// The grayscale mode got the same bytes and dropped U and V, so the sensor, PCLK and DMA timing are unchanged.
// cb = U - 128, cr = V - 128. Orange is strong red and little blue: cr high, cb low. Shadows and the
// white plate have cr and cb near 0, so they drop out whatever their brightness.

static const int kBaud = 1500000;
static const int kStm32Baud = 460800;  // must match USART1->BRR in the STM32 main.c
static const int kStm32TxPin = 13;
static const int64_t kLostHoldUs = 5000000; // then the UART position returns to the plate center
static const size_t kFrameBytes = 160 * 120 * 2;  // QQVGA YUV422

// Orange search. Distances are in pixels.
static const int kCell = 8;        // coarse count squares; even, so a Y U Y V pair never straddles two
static const int kMaxCells = (160 / kCell) * (120 / kCell);
static const int kWin = 28;        // half size of the centroid window; the ball radius is about 20
static const int kMinPixels = 30;  // fewer orange pixels than this: no ball
static const int kShifts = 3;      // centroid passes; each re-centers the window on the blob

// Set by "O" lines from view.py. Written by loop(), read by the detect task.
static volatile int cr_min = 20;
static volatile int cb_max = -8;
static volatile int y_min = 40;

// The USB picture stream starts with the first "S" line, which view.py sends when it opens.
// UART0 keeps sending even with no cable, so without this the stream ran all the time.
static bool stream_on = false;

struct BallFit {
  bool found;
  float x;
  float y;
  float r;    // radius of a disc with the same area as the orange pixels, for view.py only
  int count;  // orange pixels in the final window
};

static BallFit job_fit = {};
static BallFit out_fit = {};

static uint8_t *job_yuv = nullptr;
static uint8_t *out_yuv = nullptr;
static size_t job_len = 0;
static int job_frame_ms = 0;
static int64_t job_ts_us = 0;  // fb->timestamp of the job frame, esp_timer microseconds
static int job_width = 0;
static int job_height = 0;
static size_t out_len = 0;
static int out_width = 0;
static int out_height = 0;
static uint32_t out_sum = 0;
static std::atomic<bool> job_ready{false};
static std::atomic<bool> out_ready{false};
static TaskHandle_t detect_task = nullptr;

static bool start_camera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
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
  config.xclk_freq_hz = 24000000;
  config.frame_size = FRAMESIZE_QQVGA;
  config.pixel_format = PIXFORMAT_YUV422;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_DRAM;
  config.fb_count = 2;

  esp_err_t err = esp_camera_init(&config);
  Serial.printf("psram=%d init=0x%x\n", psramFound(), err);
  if (!psramFound() || err != ESP_OK) {
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
  sensor->set_whitebal(sensor, 1);
  sensor->set_awb_gain(sensor, 1);
  sensor->set_wb_mode(sensor, 0);
  sensor->set_exposure_ctrl(sensor, 1);
  sensor->set_aec2(sensor, 1);
  sensor->set_gain_ctrl(sensor, 1);
  sensor->set_brightness(sensor, 0);
  sensor->set_contrast(sensor, 0);
  sensor->set_saturation(sensor, 0);
  // The camera looks down from above the plate, which mirrors the picture compared with looking up from below.
  // Mirror it back so the STM32 keeps the same axes. If y is the reversed one instead, use set_vflip.
  // Done before the raw bank writes below, since the driver caches which register bank is selected.
  sensor->set_hmirror(sensor, 1);
  // CLKRC 0: no divider, the sensor runs at the full 24 MHz XCLK, about 60 fps instead of 30.
  // If frames break (FB-SIZE, FB-OVF, stripes), tune the PCLK divider 0xd3 below, or go back to CLKRC 0x01.
  // Bit 7 stays off, so no frequency doubler.
  // The last write puts the register bank back to DSP for the slider commands.
  sensor->set_reg(sensor, 0xff, 0xff, 0x01);
  sensor->set_reg(sensor, 0x11, 0xff, 0x00);
  sensor->set_reg(sensor, 0xff, 0xff, 0x00);
  // Manual PCLK divider. Bit 7 off, so automatic mode is off.
  // 0x02 with CLKRC 0 lost lines (FB-SIZE 13440 != 19200): the pixel output outran the ESP32 DMA.
  // Larger = slower PCLK. Too large and a line no longer fits in the sensor line time, which also loses lines.
  sensor->set_reg(sensor, 0xd3, 0xff, 0x04);
  sensor->set_reg(sensor, 0xff, 0xff, 0x01);
  int clkrc = sensor->get_reg(sensor, 0x11, 0xff);
  sensor->set_reg(sensor, 0xff, 0xff, 0x00);
  int dvp = sensor->get_reg(sensor, 0xd3, 0xff);
  Serial.printf("CLKRC=0x%02x R_DVP_SP=0x%02x\n", clkrc, dvp);
  return true;
}

static void apply_command(const char *line) {
  int brightness, contrast, saturation, exposure, gain, whitebal, auto_exposure, light;
  int crmin, cbmax, ymin;
  if (sscanf(line, "O %d %d %d", &crmin, &cbmax, &ymin) == 3) {
    cr_min = constrain(crmin, 0, 127);
    cb_max = constrain(cbmax, -128, 0);
    y_min = constrain(ymin, 0, 255);
    return;
  }
  if (sscanf(line, "S %d %d %d %d %d %d %d %d", &brightness, &contrast, &saturation, &exposure, &gain, &whitebal, &auto_exposure, &light) != 8) {
    return;
  }
  stream_on = true;

  sensor_t *sensor = esp_camera_sensor_get();
  brightness = constrain(brightness, -2, 2);
  contrast = constrain(contrast, -2, 2);
  saturation = constrain(saturation, -2, 2);
  exposure = constrain(exposure, 0, 1200);
  gain = constrain(gain, 0, 30);
  whitebal = whitebal ? 1 : 0;
  light = constrain(light, 0, 4);

  sensor->set_brightness(sensor, brightness);
  sensor->set_contrast(sensor, contrast);
  sensor->set_saturation(sensor, saturation);
  sensor->set_whitebal(sensor, whitebal);
  sensor->set_awb_gain(sensor, whitebal);
  sensor->set_wb_mode(sensor, light);
  if (auto_exposure) {
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_aec2(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);
  } else {
    sensor->set_exposure_ctrl(sensor, 0);
    sensor->set_aec2(sensor, 0);
    sensor->set_gain_ctrl(sensor, 0);
    sensor->set_aec_value(sensor, exposure);
    sensor->set_agc_gain(sensor, gain);
  }
}

static void read_commands() {
  static char line[48];
  static int length = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (length > 0) {
        line[length] = 0;
        apply_command(line);
        length = 0;
      }
    } else if (length < (int)sizeof(line) - 1) {
      line[length++] = c;
    }
  }
}

static uint32_t checksum(const uint8_t *data, size_t len) {
  uint32_t sum = 0;
  for (size_t i = 0; i < len; i++) {
    sum += data[i];
  }
  return sum;
}

static int half_px(float v) {
  return (int)lroundf(v * 2.0f);
}

// One Y0 U Y1 V pair: true when its shared color is orange. Brightness is tested per pixel by the caller.
static inline bool pair_orange(const uint8_t *p, int crmin, int cbmax) {
  return (int)p[3] - 128 >= crmin && (int)p[1] - 128 <= cbmax;
}

// Centroid of the orange pixels in a square window around (cx, cy). Returns how many there were.
static int window_centroid(const uint8_t *yuv, int width, int height, float cx, float cy, int crmin, int cbmax,
                           int ymin, float *ox, float *oy) {
  int x0 = max(0, (int)cx - kWin) & ~1;  // even, so each step starts on a Y U Y V pair
  int x1 = min(width, (int)cx + kWin + 1);
  int y0 = max(0, (int)cy - kWin);
  int y1 = min(height, (int)cy + kWin + 1);
  int32_t n = 0;
  int32_t sx = 0;
  int32_t sy = 0;

  for (int y = y0; y < y1; y++) {
    const uint8_t *p = yuv + (y * width + x0) * 2;
    for (int x = x0; x < x1; x += 2, p += 4) {
      if (!pair_orange(p, crmin, cbmax)) {
        continue;
      }
      if (p[0] >= ymin) {
        n++;
        sx += x;
        sy += y;
      }
      if (p[2] >= ymin && x + 1 < x1) {
        n++;
        sx += x + 1;
        sy += y;
      }
    }
  }
  if (n > 0) {
    *ox = (float)sx / (float)n;
    *oy = (float)sy / (float)n;
  }
  return (int)n;
}

// Coarse: count orange pixels in kCell squares and take the best 3 x 3 block of squares,
// so one stray orange speck loses to the ball. Fine: centroid in a window there, re-centered kShifts times.
static bool locate(const uint8_t *yuv, int width, int height, BallFit *fit) {
  static uint16_t counts[kMaxCells];
  int cols = width / kCell;
  int rows = height / kCell;
  int crmin = cr_min;
  int cbmax = cb_max;
  int ymin = y_min;
  int best = -1;
  int best_row = 0;
  int best_col = 0;
  float cx;
  float cy;
  int n = 0;

  fit->found = false;
  fit->x = 0.0f;
  fit->y = 0.0f;
  fit->r = 0.0f;
  fit->count = 0;
  if (cols * rows > kMaxCells) {
    return false;
  }
  memset(counts, 0, sizeof(counts[0]) * cols * rows);
  for (int y = 0; y < rows * kCell; y++) {
    const uint8_t *p = yuv + y * width * 2;
    uint16_t *row = counts + (y / kCell) * cols;
    for (int x = 0; x < cols * kCell; x += 2, p += 4) {
      if (pair_orange(p, crmin, cbmax)) {
        row[x / kCell] += (p[0] >= ymin) + (p[2] >= ymin);
      }
    }
  }
  for (int r = 0; r < rows; r++) {
    for (int c = 0; c < cols; c++) {
      int sum = 0;
      for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
          int rr = r + dr;
          int cc = c + dc;
          if (rr >= 0 && rr < rows && cc >= 0 && cc < cols) {
            sum += counts[rr * cols + cc];
          }
        }
      }
      if (sum > best) {
        best = sum;
        best_row = r;
        best_col = c;
      }
    }
  }
  if (best < kMinPixels) {
    return false;
  }

  cx = (best_col + 0.5f) * kCell;
  cy = (best_row + 0.5f) * kCell;
  for (int i = 0; i < kShifts; i++) {
    n = window_centroid(yuv, width, height, cx, cy, crmin, cbmax, ymin, &cx, &cy);
    if (n < kMinPixels) {
      return false;
    }
  }
  fit->found = true;
  fit->x = cx;
  fit->y = cy;
  fit->r = sqrtf((float)n / (float)M_PI);
  fit->count = n;
  return true;
}

static void send_ball_line(int x, int y, int frame_ms, int q_us, int det_us) {
  Serial1.printf("x: %d, y: %d, frame: %d, q: %d, det: %d\n", x, y, frame_ms, q_us, det_us);
}

static void report_uart(const uint8_t *yuv, int width, int height, int frame_ms) {
  static int prev_x = 160;
  static int prev_y = 140;
  static int64_t lost_us = 0;
  int x = 0;
  int y = 0;
  int64_t det_start = esp_timer_get_time();
  bool found = locate(yuv, width, height, &job_fit);
  int det_us = (int)(esp_timer_get_time() - det_start);
  int q_us = (int)(det_start - job_ts_us);

  if (!found) {
    int64_t now = esp_timer_get_time();
    if (lost_us == 0) {
      lost_us = now;
    }
    // Hold the last position briefly, then report the plate center.
    // The plate center is 10 pixels below the picture center. y is in half-pixels.
    if (now - lost_us >= kLostHoldUs) {
      x = width;
      y = height + 20;
    } else {
      x = prev_x;
      y = prev_y;
    }
  } else {
    lost_us = 0;
    x = half_px(job_fit.x);
    y = half_px(job_fit.y);
  }
  prev_x = x;
  prev_y = y;
  send_ball_line(x, y, frame_ms, q_us, det_us);
  Serial1.flush();
}

static void publish_picture() {
  uint8_t *swap;
  if (out_ready.load(std::memory_order_acquire) || out_yuv == nullptr) {
    return;
  }
  swap = out_yuv;
  out_yuv = job_yuv;
  job_yuv = swap;
  out_len = job_len;
  out_width = job_width;
  out_height = job_height;
  out_fit = job_fit;
  out_sum = checksum(out_yuv, out_len);
  out_ready.store(true, std::memory_order_release);
}

static void detect_loop(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (job_ready.load(std::memory_order_acquire)) {
      report_uart(job_yuv, job_width, job_height, job_frame_ms);
      publish_picture();
      job_ready.store(false, std::memory_order_release);
    }
  }
}

static size_t picture_pos = 0;
static bool picture_header_sent = false;

// "##YUV width height checksum found x y r count", then width * height * 2 bytes of Y0 U Y1 V.
// Positions are in half pixels, like the GPIO13 line.
static int picture_header(char *text, int size) {
  return snprintf(text, size, "##YUV %d %d %u %d %d %d %d %d\n", out_width, out_height, (unsigned)out_sum,
                  out_fit.found ? 1 : 0, half_px(out_fit.x), half_px(out_fit.y), half_px(out_fit.r), out_fit.count);
}

static bool offer_frame(const uint8_t *yuv, size_t len, int width, int height, int frame_ms, int64_t ts_us) {
  if (detect_task == nullptr || job_yuv == nullptr || len > kFrameBytes || len == 0) {
    return false;
  }
  if (job_ready.load(std::memory_order_acquire)) {
    return false;
  }
  memcpy(job_yuv, yuv, len);
  job_len = len;
  job_width = width;
  job_height = height;
  job_frame_ms = frame_ms;
  job_ts_us = ts_us;
  job_ready.store(true, std::memory_order_release);
  xTaskNotifyGive(detect_task);
  return true;
}

static void send_picture_some() {
  size_t left;
  size_t n;
  int room;
  if (!out_ready.load(std::memory_order_acquire) || out_yuv == nullptr || out_len == 0) {
    return;
  }
  if (!picture_header_sent) {
    char header[640];
    int header_len = picture_header(header, sizeof(header));
    if (Serial.availableForWrite() < header_len) {
      return;
    }
    Serial.write((const uint8_t *)header, header_len);
    picture_header_sent = true;
    picture_pos = 0;
  }
  room = Serial.availableForWrite();
  if (room <= 0) {
    return;
  }
  left = out_len - picture_pos;
  n = (size_t)room < left ? (size_t)room : left;
  Serial.write(out_yuv + picture_pos, n);
  picture_pos += n;
  if (picture_pos >= out_len) {
    picture_header_sent = false;
    picture_pos = 0;
    out_ready.store(false, std::memory_order_release);
  }
}

void setup() {
  Serial.setTxBufferSize(65536);
  Serial.begin(kBaud);
  Serial1.begin(kStm32Baud, SERIAL_8N1, -1, kStm32TxPin);
  delay(300);
  if (!start_camera()) {
    while (true) {
      Serial1.println("camera failed");
      delay(1000);
    }
  }

  // Internal RAM first: PSRAM shares its bus and cache with the camera driver's task, and frames went
  // missing in the driver (STM32 "frame 33/49" lines). PSRAM only if internal RAM is short.
  job_yuv = (uint8_t *)heap_caps_malloc(kFrameBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  out_yuv = (uint8_t *)heap_caps_malloc(kFrameBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  bool internal = job_yuv != nullptr && out_yuv != nullptr;
  if (!internal) {
    heap_caps_free(job_yuv);
    heap_caps_free(out_yuv);
    job_yuv = (uint8_t *)heap_caps_malloc(kFrameBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    out_yuv = (uint8_t *)heap_caps_malloc(kFrameBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  Serial.printf("job/out buffers in %s, internal free %u\n", internal ? "internal RAM" : "PSRAM",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  if (job_yuv == nullptr || out_yuv == nullptr) {
    while (true) {
      Serial1.println("out of memory");
      delay(1000);
    }
  }
  xTaskCreatePinnedToCore(detect_loop, "detect", 8192, nullptr, 2, &detect_task, 0);
}

void loop() {
  camera_fb_t *fb;

  read_commands();
  fb = esp_camera_fb_get();
  if (fb == nullptr) {
    return;
  }
  static int64_t last_ts = 0;
  int64_t ts = (int64_t)fb->timestamp.tv_sec * 1000000LL + fb->timestamp.tv_usec;
  int frame_ms = 0;
  if (last_ts != 0) {
    frame_ms = (int)((ts - last_ts) / 1000);
  }
  last_ts = ts;
  size_t nbytes = (size_t)fb->width * (size_t)fb->height * 2;
  if (fb->format != PIXFORMAT_YUV422 || fb->len < nbytes) {
    esp_camera_fb_return(fb);
    return;
  }

  offer_frame(fb->buf, nbytes, fb->width, fb->height, frame_ms, ts);
  if (stream_on) {
    send_picture_some();
  }
  esp_camera_fb_return(fb);
}
