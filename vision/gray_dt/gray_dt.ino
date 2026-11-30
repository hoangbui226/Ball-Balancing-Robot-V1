#include <Arduino.h>
#include "esp_camera.h"
#include "esp_timer.h"
#include "board_config.h"

// Same square math, no picture. The line goes out GPIO13 at 460800, same pin as the STM32.
// To watch the picture and this line together, flash vision/calibration/calibration.ino instead
// and run view.py. This sketch is only the fast run: dt does not include a picture transfer.
// Each ball frame prints: x: 123, y: 12, dx: 1, dy: 0, dt: 20
// dt is milliseconds on the board since the previous ball frame. The first line is 0.
// These match vision/calibration/ball_settings.txt. Saturation stays 0, as in the view.

static const int kStm32Baud = 460800;  // must match USART1->BRR in the STM32 main.c
static const int kStm32TxPin = 13;
static const int kGrid = 20;
static const int kContrastMin = 30;
static const int kBrightness = -2;
static const int kContrast = 2;
static const int kExposure = 82;
static const int kGain = 2;
static const int kWhitebal = 1;
static const int kAutoExposure = 0;
static const int kLight = 0;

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
  // OV2640 input clock tops out at 27 MHz. The ESP32 can make up to 40 MHz, which is past the sensor.
  config.xclk_freq_hz = 27000000;
  config.frame_size = FRAMESIZE_QQVGA;
  config.pixel_format = PIXFORMAT_GRAYSCALE;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = 2;

  if (!psramFound() || esp_camera_init(&config) != ESP_OK) {
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
  sensor->set_brightness(sensor, kBrightness);
  sensor->set_contrast(sensor, kContrast);
  sensor->set_saturation(sensor, 0);
  sensor->set_whitebal(sensor, kWhitebal);
  sensor->set_awb_gain(sensor, kWhitebal);
  sensor->set_wb_mode(sensor, kLight);
  sensor->set_exposure_ctrl(sensor, kAutoExposure);
  sensor->set_aec2(sensor, kAutoExposure);
  sensor->set_gain_ctrl(sensor, kAutoExposure);
  if (!kAutoExposure) {
    sensor->set_aec_value(sensor, kExposure);
    sensor->set_agc_gain(sensor, kGain);
  }
  return true;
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
  if (rows < 1 || cols < 1) {
    return false;
  }

  int means[8][10];
  if (rows > 8 || cols > 10) {
    return false;
  }
  for (int row = 0; row < rows; row++) {
    for (int col = 0; col < cols; col++) {
      means[row][col] = cell_mean(gray, width, row, col);
    }
  }

  int best_score = -100000;
  int best_row = 0;
  int best_col = 0;
  for (int row = 0; row < rows; row++) {
    for (int col = 0; col < cols; col++) {
      int neighbor_sum = 0;
      int neighbor_count = 0;
      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          if (dy == 0 && dx == 0) {
            continue;
          }
          int y = row + dy;
          int x = col + dx;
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

void setup() {
  Serial1.begin(kStm32Baud, SERIAL_8N1, -1, kStm32TxPin);
  delay(300);
  if (!start_camera()) {
    while (true) {
      Serial1.println("camera failed");
      delay(1000);
    }
  }
}

void loop() {
  static bool have_prev = false;
  static bool reported_lost = false;
  static int prev_x = 0;
  static int prev_y = 0;
  static int64_t prev_us = 0;

  camera_fb_t *fb = esp_camera_fb_get();
  if (fb == nullptr) {
    return;
  }

  int x = 0;
  int y = 0;
  size_t need = (size_t)fb->width * (size_t)fb->height;
  bool found = fb->format == PIXFORMAT_GRAYSCALE && fb->len >= need && locate(fb->buf, fb->width, fb->height, &x, &y);
  esp_camera_fb_return(fb);

  if (!found) {
    if (!reported_lost && have_prev) {
      Serial1.println("no ball");
      reported_lost = true;
    }
    return;
  }

  int64_t now = esp_timer_get_time();
  int dx = 0;
  int dy = 0;
  int dt = 0;
  if (have_prev) {
    dx = x - prev_x;
    dy = y - prev_y;
    dt = (int)((now - prev_us) / 1000);
  }
  prev_x = x;
  prev_y = y;
  prev_us = now;
  have_prev = true;
  reported_lost = false;
  Serial1.printf("x: %d, y: %d, dx: %d, dy: %d, dt: %d\n", x, y, dx, dy, dt);
}
