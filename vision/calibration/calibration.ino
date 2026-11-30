#include <Arduino.h>
#include <atomic>
#include <string.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_config.h"

// Calibration only: grayscale picture for view.py. The robot sketch is ball_track.ino.
// Close the Serial Monitor, then run:
//   python vision/calibration/view.py --port COM7
// USB baud must match kBaud in view.py.
// GPIO13 carries "x: 1, y: 2, dx: 0, dy: 0, frame: 43" at 460800, same pin as ball_track to STM32 PA10.
// The ball line goes out every frame. The picture is sent only when the USB buffer has room,
// so a full picture does not hold up the position line. view.py then updates about every 128 ms.
// Lines that start with S set brightness, contrast, saturation, exposure, gain, white balance, auto exposure, light.

static const int kBaud = 1500000;
static const int kStm32Baud = 460800;  // must match USART1->BRR in the STM32 main.c
static const int kStm32TxPin = 13;
static const int kGrid = 20;
static const int kContrastMin = 30;
static const size_t kFrameBytes = 160 * 120;

static uint8_t *job_gray = nullptr;
static uint8_t *out_gray = nullptr;
static size_t job_len = 0;
static int job_frame_ms = 0;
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
  config.pixel_format = PIXFORMAT_GRAYSCALE;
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
  // CLKRC 1 divides the 24 MHz XCLK by 2, so the sensor clock is 12 MHz.
  // Bit 7 stays off, so no frequency doubler.
  // The last write puts the register bank back to DSP for the slider commands.
  sensor->set_reg(sensor, 0xff, 0xff, 0x01);
  sensor->set_reg(sensor, 0x11, 0xff, 0x01);
  sensor->set_reg(sensor, 0xff, 0xff, 0x00);
  // Manual PCLK, divider 2. Bit 7 off, so automatic mode is off.
  sensor->set_reg(sensor, 0xd3, 0xff, 0x02);
  sensor->set_reg(sensor, 0xff, 0xff, 0x01);
  int clkrc = sensor->get_reg(sensor, 0x11, 0xff);
  sensor->set_reg(sensor, 0xff, 0xff, 0x00);
  int dvp = sensor->get_reg(sensor, 0xd3, 0xff);
  Serial.printf("CLKRC=0x%02x R_DVP_SP=0x%02x\n", clkrc, dvp);
  return true;
}

static void apply_command(const char *line) {
  int brightness, contrast, saturation, exposure, gain, whitebal, auto_exposure, light;
  if (sscanf(line, "S %d %d %d %d %d %d %d %d", &brightness, &contrast, &saturation, &exposure, &gain, &whitebal, &auto_exposure, &light) != 8) {
    return;
  }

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

static int cell_mean(const uint8_t *gray, int width, int row, int col) {
  int sum = 0;
  int y0 = row * kGrid;
  int x0 = col * kGrid;
  for (int y = 0; y < kGrid; y++) {
    const uint8_t *line = gray + (y0 + y) * width + x0;
    for (int x = 0; x < kGrid; x++) {
      sum += line[x];
    }
  }
  return (sum + (kGrid * kGrid) / 2) / (kGrid * kGrid);
}

static bool locate(const uint8_t *gray, int width, int height, int *out_x, int *out_y) {
  int rows = height / kGrid;
  int cols = width / kGrid;
  int means[8][10];
  int best_score = -100000;
  int best_row = 0;
  int best_col = 0;
  if (rows < 1 || cols < 1 || rows > 8 || cols > 10) {
    return false;
  }

  for (int row = 0; row < rows; row++) {
    for (int col = 0; col < cols; col++) {
      means[row][col] = cell_mean(gray, width, row, col);
    }
  }

  for (int row = 0; row < rows; row++) {
    for (int col = 0; col < cols; col++) {
      int neighbor_sum = 0;
      int neighbor_count = 0;
      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          int y = row + dy;
          int x = col + dx;
          if (dy == 0 && dx == 0) {
            continue;
          }
          if (y < 0 || x < 0 || y >= rows || x >= cols) {
            continue;
          }
          neighbor_sum += means[y][x];
          neighbor_count++;
        }
      }
      int neighbor_mean = (neighbor_sum + neighbor_count / 2) / neighbor_count;
      int score = neighbor_mean - means[row][col];
      if (score > best_score) {
        best_score = score;
        best_row = row;
        best_col = col;
      }
    }
  }
  if (best_score < kContrastMin) {
    return false;
  }

  int level_sum = 0;
  int level_count = 0;
  for (int dy = -2; dy <= 2; dy++) {
    for (int dx = -2; dx <= 2; dx++) {
      int ay = dy < 0 ? -dy : dy;
      int ax = dx < 0 ? -dx : dx;
      int dist = ay > ax ? ay : ax;
      int y = best_row + dy;
      int x = best_col + dx;
      if (dist != 2 || y < 0 || x < 0 || y >= rows || x >= cols) {
        continue;
      }
      level_sum += means[y][x];
      level_count++;
    }
  }
  int level = level_count > 0 ? (level_sum + level_count / 2) / level_count : means[best_row][best_col];

  int row0 = best_row - 2;
  int row1 = best_row + 2;
  int col0 = best_col - 2;
  int col1 = best_col + 2;
  if (row0 < 0) {
    row0 = 0;
  }
  if (col0 < 0) {
    col0 = 0;
  }
  if (row1 >= rows) {
    row1 = rows - 1;
  }
  if (col1 >= cols) {
    col1 = cols - 1;
  }
  int y0 = row0 * kGrid;
  int y1 = (row1 + 1) * kGrid;
  int x0 = col0 * kGrid;
  int x1 = (col1 + 1) * kGrid;
  int64_t total = 0;
  int64_t sum_x = 0;
  int64_t sum_y = 0;
  for (int y = y0; y < y1; y++) {
    const uint8_t *line = gray + y * width;
    for (int x = x0; x < x1; x++) {
      int weight = level - line[x];
      if (weight <= 0) {
        continue;
      }
      total += weight;
      sum_x += (int64_t)x * weight;
      sum_y += (int64_t)y * weight;
    }
  }
  if (total <= 0) {
    return false;
  }

  *out_x = (int)((sum_x * 2 + total / 2) / total);
  *out_y = (int)((sum_y * 2 + total / 2) / total);
  return true;
}

static int us_to_ms(int64_t us) {
  if (us < 0) {
    return 0;
  }
  return (int)((us + 500) / 1000);
}

static void report_uart(const uint8_t *gray, int width, int height, int frame_ms) {
  static bool have_prev = false;
  static int prev_x = 160;
  static int prev_y = 140;
  static int uart_ms = 0;
  int x = 0;
  int y = 0;
  int dx = 0;
  int dy = 0;
  int64_t math_t0 = esp_timer_get_time();
  bool found = locate(gray, width, height, &x, &y);
  int math_ms = us_to_ms(esp_timer_get_time() - math_t0);

  if (!found) {
    x = prev_x;
    y = prev_y;
  } else if (have_prev) {
    dx = x - prev_x;
    dy = y - prev_y;
  }
  prev_x = x;
  prev_y = y;
  have_prev = true;
  int64_t uart_t0 = esp_timer_get_time();
  Serial1.printf("x: %d, y: %d, dx: %d, dy: %d, frame: %d, math: %d, uart: %d\n", x, y, dx, dy, frame_ms, math_ms, uart_ms);
  uart_ms = us_to_ms(esp_timer_get_time() - uart_t0);
}

static void publish_picture() {
  uint8_t *swap;
  if (out_ready.load(std::memory_order_acquire) || out_gray == nullptr) {
    return;
  }
  swap = out_gray;
  out_gray = job_gray;
  job_gray = swap;
  out_len = job_len;
  out_width = job_width;
  out_height = job_height;
  out_sum = checksum(out_gray, out_len);
  out_ready.store(true, std::memory_order_release);
}

static void detect_loop(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (job_ready.load(std::memory_order_acquire)) {
      report_uart(job_gray, job_width, job_height, job_frame_ms);
      publish_picture();
      job_ready.store(false, std::memory_order_release);
    }
  }
}

static size_t picture_pos = 0;
static bool picture_header_sent = false;

static bool offer_frame(const uint8_t *gray, size_t len, int width, int height, int frame_ms) {
  if (detect_task == nullptr || job_gray == nullptr || len > kFrameBytes || len == 0) {
    return false;
  }
  if (job_ready.load(std::memory_order_acquire)) {
    return false;
  }
  memcpy(job_gray, gray, len);
  job_len = len;
  job_width = width;
  job_height = height;
  job_frame_ms = frame_ms;
  job_ready.store(true, std::memory_order_release);
  xTaskNotifyGive(detect_task);
  return true;
}

static void send_picture_some() {
  size_t left;
  size_t n;
  int room;
  if (!out_ready.load(std::memory_order_acquire) || out_gray == nullptr || out_len == 0) {
    return;
  }
  if (!picture_header_sent) {
    if (Serial.availableForWrite() < 64) {
      return;
    }
    Serial.printf("##GRAY %d %d %u\n", out_width, out_height, out_sum);
    picture_header_sent = true;
    picture_pos = 0;
  }
  room = Serial.availableForWrite();
  if (room <= 0) {
    return;
  }
  left = out_len - picture_pos;
  n = (size_t)room < left ? (size_t)room : left;
  Serial.write(out_gray + picture_pos, n);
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

  job_gray = (uint8_t *)heap_caps_malloc(kFrameBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  out_gray = (uint8_t *)heap_caps_malloc(kFrameBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (job_gray == nullptr || out_gray == nullptr) {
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
  size_t nbytes = (size_t)fb->width * (size_t)fb->height;
  if (fb->format != PIXFORMAT_GRAYSCALE || fb->len < nbytes) {
    esp_camera_fb_return(fb);
    return;
  }

  offer_frame(fb->buf, nbytes, fb->width, fb->height, frame_ms);
  send_picture_some();
  esp_camera_fb_return(fb);
}
