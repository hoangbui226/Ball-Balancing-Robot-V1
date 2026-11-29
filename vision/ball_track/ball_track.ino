#include <Arduino.h>
#include <atomic>
#include <string.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_config.h"

// Robot sketch. Same grayscale plate search as vision/calibration/calibration.ino.
// Close the Serial Monitor, then run:
//   python vision/ball_track/view.py --port COM7
// USB baud must match kBaud in view.py.
// GPIO13 carries "x: 1, y: 2, frame: 43" at 115200 to STM32 PA10.
// x and y are in half pixels. They are the center of a circle fitted to the ball outline.
// frame is milliseconds since the previous camera frame. Nothing is estimated between frames.
// The ball line goes out every frame. The picture is sent only when the USB buffer has room,
// so a full picture does not hold up the position line. view.py then updates about every 128 ms.
// The picture header also carries the circle fit, so view.py draws exactly what the STM32 gets.
// Lines that start with S set brightness, contrast, saturation, exposure, gain, white balance, auto exposure, light.

static const int kBaud = 1500000;
static const int kStm32Baud = 115200;
static const int kStm32TxPin = 13;
static const int kGrid = 20;
static const int kContrastMin = 30;
static const int64_t kLostHoldUs = 5000000; // then the UART position returns to the plate center
static const size_t kFrameBytes = 160 * 120;

// Circle fit. Distances are in pixels.
static const int kRays = 32;
static const float kBallRadius = 20.0f;  // first guess, then it follows the radius of fully visible fits
static const float kRadiusMin = 8.0f;
static const float kRadiusMax = 45.0f;
static const float kPlateGap = 12.0f;    // plate samples and ray starts sit this far outside the ball
static const float kEdgeTolerance = 1.5f;  // edge points farther than this off the circle are dropped
static const int kMinEdges = 8;          // about a quarter of the outline
static const int kFullEdges = 16;        // fewer agreeing points than this: keep the known radius
static const float kOffFrame = 0.8f;     // the center may sit this many radii outside the picture
static const int kPlateSamplesMin = 8;
static const int kBallSamplesMin = 5;
static const int kStarts = 3;

struct BallFit {
  bool found;
  float x;
  float y;
  float r;
  int edges;
  float edge_x[kRays];
  float edge_y[kRays];
  uint8_t edge_kept[kRays];
};

static float ray_cos[kRays];
static float ray_sin[kRays];
static BallFit job_fit = {};
static BallFit out_fit = {};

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

// Darkness-weighted average in the 5x5 squares around one square.
static bool weighted_center(const uint8_t *gray, int width, int (*means)[10], int rows, int cols, int best_row,
                            int best_col, float *out_x, float *out_y) {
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

  *out_x = (float)sum_x / (float)total;
  *out_y = (float)sum_y / (float)total;
  return true;
}

// Grid search: squares darker than their neighbors, best first, at most kStarts of them and
// none touching an earlier one. Each gives a starting point inside a dark spot for the circle
// fit, so a dark band elsewhere in the picture cannot hide the ball.
static int rough_centers(const uint8_t *gray, int width, int height, float *out_x, float *out_y) {
  int rows = height / kGrid;
  int cols = width / kGrid;
  int means[8][10];
  int score[8][10];
  int picked_row[kStarts];
  int picked_col[kStarts];
  int picked = 0;
  int found = 0;
  if (rows < 1 || cols < 1 || rows > 8 || cols > 10) {
    return 0;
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
      score[row][col] = neighbor_mean - means[row][col];
    }
  }

  while (picked < kStarts) {
    int best_score = kContrastMin - 1;
    int best_row = -1;
    int best_col = -1;
    for (int row = 0; row < rows; row++) {
      for (int col = 0; col < cols; col++) {
        bool taken = false;
        for (int i = 0; i < picked; i++) {
          if (abs(row - picked_row[i]) <= 1 && abs(col - picked_col[i]) <= 1) {
            taken = true;
          }
        }
        if (!taken && score[row][col] > best_score) {
          best_score = score[row][col];
          best_row = row;
          best_col = col;
        }
      }
    }
    if (best_row < 0) {
      break;
    }
    picked_row[picked] = best_row;
    picked_col[picked] = best_col;
    picked++;
    if (weighted_center(gray, width, means, rows, cols, best_row, best_col, &out_x[found], &out_y[found])) {
      found++;
    }
  }
  return found;
}

static void sort_int(int *values, int count) {
  for (int i = 1; i < count; i++) {
    int v = values[i];
    int j = i - 1;
    while (j >= 0 && values[j] > v) {
      values[j + 1] = values[j];
      j--;
    }
    values[j + 1] = v;
  }
}

static int half_px(float v) {
  return (int)lroundf(v * 2.0f);
}

// Brightness between pixels, or -1 outside the picture.
static float pixel_at(const uint8_t *gray, int width, int height, float x, float y) {
  if (x < 0.0f || y < 0.0f || x >= (float)(width - 1) || y >= (float)(height - 1)) {
    return -1.0f;
  }
  int x0 = (int)x;
  int y0 = (int)y;
  float fx = x - (float)x0;
  float fy = y - (float)y0;
  const uint8_t *p = gray + y0 * width + x0;
  float top = p[0] + (p[1] - p[0]) * fx;
  float bottom = p[width] + (p[width + 1] - p[width]) * fx;
  return top + (bottom - top) * fy;
}

// Halfway between plate and ball brightness around (cx, cy), from the samples inside the
// picture. The plate is the median of a ring outside the ball, so a shadow on part of it
// does not matter. The ball is the darker quarter of samples inside it, so a reflection, or
// samples that miss a ball cut off by the picture edge, do not lighten it.
// min_depth is how much darker than the level the inside of a real ball edge must be.
static bool edge_level(const uint8_t *gray, int width, int height, float cx, float cy, float radius, float *level,
                       float *min_depth) {
  static const float kRings[] = {0.3f, 0.55f, 0.8f};
  int plate[kRays];
  int ball[3 * kRays / 2 + 1];
  int plate_count = 0;
  int ball_count = 0;
  float outer = radius + kPlateGap;

  for (int k = 0; k < kRays; k++) {
    float v = pixel_at(gray, width, height, cx + outer * ray_cos[k], cy + outer * ray_sin[k]);
    if (v >= 0.0f) {
      plate[plate_count++] = (int)v;
    }
  }
  for (int k = 0; k < kRays; k += 2) {
    for (int ring = 0; ring < 3; ring++) {
      float d = radius * kRings[ring];
      float v = pixel_at(gray, width, height, cx + d * ray_cos[k], cy + d * ray_sin[k]);
      if (v >= 0.0f) {
        ball[ball_count++] = (int)v;
      }
    }
  }
  float v = pixel_at(gray, width, height, cx, cy);
  if (v >= 0.0f) {
    ball[ball_count++] = (int)v;
  }
  if (plate_count < kPlateSamplesMin || ball_count < kBallSamplesMin) {
    return false;
  }

  sort_int(plate, plate_count);
  sort_int(ball, ball_count);
  int plate_level = plate[plate_count / 2];
  int ball_level = ball[ball_count / 4];
  if (plate_level - ball_level < kContrastMin) {
    return false;
  }
  *level = (plate_level + ball_level) * 0.5f;
  *min_depth = 0.3f * (*level - ball_level);
  return true;
}

// Most of the circle's inside that is in the picture must be darker than the level, so a
// straight dark edge that happens to fit a short arc is not taken for the ball.
static bool inside_dark(const uint8_t *gray, int width, int height, float cx, float cy, float r, float level) {
  int dark = 0;
  int seen = 0;
  for (int k = 0; k < kRays; k += 2) {
    for (int ring = 0; ring < 2; ring++) {
      float d = r * (ring == 0 ? 0.4f : 0.7f);
      float v = pixel_at(gray, width, height, cx + d * ray_cos[k], cy + d * ray_sin[k]);
      if (v < 0.0f) {
        continue;
      }
      seen++;
      if (v <= level) {
        dark++;
      }
    }
  }
  return seen >= 4 && dark * 4 >= seen * 3;
}

// Center of a circle with a known radius through the kept points. Used when only a short
// arc of the ball is visible, where a free radius would wander.
static bool fit_center(const float *xs, const float *ys, const uint8_t *keep, int count, float radius, float *cx,
                       float *cy) {
  float x = *cx;
  float y = *cy;
  for (int step = 0; step < 20; step++) {
    float sx = 0.0f;
    float sy = 0.0f;
    float ux = 0.0f;
    float uy = 0.0f;
    int n = 0;
    for (int i = 0; i < count; i++) {
      if (!keep[i]) {
        continue;
      }
      float dx = xs[i] - x;
      float dy = ys[i] - y;
      float d = hypotf(dx, dy);
      if (d < 1e-3f) {
        continue;
      }
      sx += xs[i];
      sy += ys[i];
      ux += dx / d;
      uy += dy / d;
      n++;
    }
    if (n < 3) {
      return false;
    }
    x = (sx - radius * ux) / (float)n;
    y = (sy - radius * uy) / (float)n;
  }
  *cx = x;
  *cy = y;
  return true;
}

// Darkest sample a few pixels inside the edge along the ray. Using the darkest of several
// samples keeps a real ball edge when one sample hits a bright reflection.
static float edge_depth(const uint8_t *gray, int width, int height, float cx, float cy, float edge, float c, float s,
                        float level) {
  float darkest = 255.0f;
  int seen = 0;
  for (int step = 2; step <= 5; step++) {
    float in = edge > (float)step + 1.0f ? edge - (float)step : 1.0f;
    float inside = pixel_at(gray, width, height, cx + in * c, cy + in * s);
    if (inside >= 0.0f) {
      if (inside < darkest) {
        darkest = inside;
      }
      seen++;
    }
  }
  if (seen == 0) {
    return 1.0f;
  }
  return level - darkest > 1.0f ? level - darkest : 1.0f;
}

// Walk each ray inward from the plate and stop at the first ball sample, so a reflection
// inside the ball is never reached. The crossing is interpolated between samples.
// depth is how far below the level the picture is just inside the edge. Edges shallower
// than min_depth are the outline of a shadow barely darker than the level, and are skipped.
static int scan_edges(const uint8_t *gray, int width, int height, float cx, float cy, float radius, float level,
                      float min_depth, float *edge_x, float *edge_y, float *depth) {
  int count = 0;
  for (int k = 0; k < kRays; k++) {
    float prev = -1.0f;
    float c = ray_cos[k];
    float s = ray_sin[k];
    for (float r = radius + kPlateGap; r >= 1.0f; r -= 0.5f) {
      float v = pixel_at(gray, width, height, cx + r * c, cy + r * s);
      if (v < 0.0f) {
        continue;
      }
      if (v <= level) {
        if (prev > level) {
          float edge = r + 0.5f * (level - v) / (prev - v);
          float d = edge_depth(gray, width, height, cx, cy, edge, c, s, level);
          if (d >= min_depth) {
            edge_x[count] = cx + edge * c;
            edge_y[count] = cy + edge * s;
            depth[count] = d;
            count++;
          }
        }
        break;
      }
      prev = v;
    }
  }
  return count;
}

// Least-squares circle u^2 + v^2 + d*u + e*v + f = 0 through the kept points,
// with u and v measured from (ox, oy) to keep the sums small.
static bool fit_circle(const float *xs, const float *ys, const uint8_t *keep, int count, float ox, float oy,
                       float *cx, float *cy, float *r) {
  double suu = 0.0, suv = 0.0, svv = 0.0, su = 0.0, sv = 0.0, n = 0.0;
  double suz = 0.0, svz = 0.0, sz = 0.0;
  for (int i = 0; i < count; i++) {
    if (!keep[i]) {
      continue;
    }
    double u = xs[i] - ox;
    double v = ys[i] - oy;
    double z = u * u + v * v;
    suu += u * u;
    suv += u * v;
    svv += v * v;
    su += u;
    sv += v;
    n += 1.0;
    suz += u * z;
    svz += v * z;
    sz += z;
  }
  if (n < 3.0) {
    return false;
  }

  // | suu suv su | |d|   | -suz |
  // | suv svv sv | |e| = | -svz |
  // | su  sv  n  | |f|   | -sz  |
  double b0 = -suz;
  double b1 = -svz;
  double b2 = -sz;
  double det = suu * (svv * n - sv * sv) - suv * (suv * n - sv * su) + su * (suv * sv - svv * su);
  if (fabs(det) < 1e-9) {
    return false;
  }
  double d = (b0 * (svv * n - sv * sv) - suv * (b1 * n - sv * b2) + su * (b1 * sv - svv * b2)) / det;
  double e = (suu * (b1 * n - sv * b2) - b0 * (suv * n - sv * su) + su * (suv * b2 - b1 * su)) / det;
  double f = (suu * (svv * b2 - b1 * sv) - suv * (suv * b2 - b1 * su) + b0 * (suv * sv - svv * su)) / det;
  double uc = -d / 2.0;
  double vc = -e / 2.0;
  double r2 = uc * uc + vc * vc - f;
  if (r2 <= 0.0) {
    return false;
  }
  *cx = ox + (float)uc;
  *cy = oy + (float)vc;
  *r = (float)sqrt(r2);
  return true;
}

// Circle through three points. False if they are nearly in a line.
static bool circle_3(float x1, float y1, float x2, float y2, float x3, float y3, float *cx, float *cy, float *r) {
  float ax = x2 - x1;
  float ay = y2 - y1;
  float bx = x3 - x1;
  float by = y3 - y1;
  float d = 2.0f * (ax * by - ay * bx);
  if (fabsf(d) < 1e-3f) {
    return false;
  }
  float a2 = ax * ax + ay * ay;
  float b2 = bx * bx + by * by;
  float ux = (by * a2 - ay * b2) / d;
  float uy = (ax * b2 - bx * a2) / d;
  *cx = x1 + ux;
  *cy = y1 + uy;
  *r = sqrtf(ux * ux + uy * uy);
  return true;
}

static int mark_inliers(const float *xs, const float *ys, int count, float cx, float cy, float r, uint8_t *keep) {
  float inner = r > kEdgeTolerance ? (r - kEdgeTolerance) * (r - kEdgeTolerance) : 0.0f;
  float outer = (r + kEdgeTolerance) * (r + kEdgeTolerance);
  int total = 0;
  for (int i = 0; i < count; i++) {
    float dx = xs[i] - cx;
    float dy = ys[i] - cy;
    float d2 = dx * dx + dy * dy;
    keep[i] = d2 >= inner && d2 <= outer ? 1 : 0;
    total += keep[i];
  }
  return total;
}

static const int kSpacing[] = {3, 5, 7, 9};
static const int kSpacingCount = sizeof(kSpacing) / sizeof(kSpacing[0]);

// Circle through edge points i, i + spacing and i + 2 * spacing (points are in ray order).
static bool candidate(const float *xs, const float *ys, int count, int i, int spacing, float *cx, float *cy,
                      float *r) {
  int j = (i + spacing) % count;
  int k = (i + 2 * spacing) % count;
  if (2 * spacing >= count || !circle_3(xs[i], ys[i], xs[j], ys[j], xs[k], ys[k], cx, cy, r)) {
    return false;
  }
  return *r >= kRadiusMin && *r <= kRadiusMax;
}

// Circle of a known radius through edge points i and i + spacing. side picks which of the
// two possible centers. Steadier than three points on the short arc of a ball half out of view.
static bool candidate_pair(const float *xs, const float *ys, int count, int i, int spacing, int side, float radius,
                           float *cx, float *cy) {
  int j = (i + spacing) % count;
  if (spacing >= count) {
    return false;
  }
  float dx = xs[j] - xs[i];
  float dy = ys[j] - ys[i];
  float d = hypotf(dx, dy);
  if (d < 2.0f || d >= 2.0f * radius) {
    return false;
  }
  float h = sqrtf(radius * radius - 0.25f * d * d);
  float sign = side ? 1.0f : -1.0f;
  *cx = 0.5f * (xs[i] + xs[j]) - sign * h * dy / d;
  *cy = 0.5f * (ys[i] + ys[j]) + sign * h * dx / d;
  return true;
}

// Try circles through three edge points, and circles of the known radius through two,
// and keep the one the edge points agree with most.
// Each point counts by how dark it is just inside its edge, so ball edges outweigh the
// lighter edge of a shadow. Glare and plate marks fall off the circle and drop out.
// Then least squares on the points that agree. If they cover less than about half the
// outline, the best circle of the known radius is used instead and only its center is fitted.
static bool fit_robust(const float *xs, const float *ys, const float *depth, uint8_t *keep, int count, float ox,
                       float oy, float known_radius, float *cx, float *cy, float *r, int *agree) {
  uint8_t trial[kRays];
  uint8_t keep_pair[kRays];
  float best = 0.0f;
  int best_count = 0;
  float best_pair = 0.0f;
  float pair_x = 0.0f;
  float pair_y = 0.0f;
  float tx;
  float ty;
  float tr;

  for (int i = 0; i < count; i++) {
    keep[i] = 0;
  }
  if (count < kMinEdges) {
    return false;
  }
  for (int i = 0; i < count; i++) {
    for (int s = 0; s < kSpacingCount; s++) {
      for (int kind = 0; kind < 3; kind++) {
        if (kind == 0) {
          if (!candidate(xs, ys, count, i, kSpacing[s], &tx, &ty, &tr)) {
            continue;
          }
        } else {
          tr = known_radius;
          if (!candidate_pair(xs, ys, count, i, kSpacing[s], kind - 1, tr, &tx, &ty)) {
            continue;
          }
        }
        int n_in = mark_inliers(xs, ys, count, tx, ty, tr, trial);
        if (n_in < kMinEdges) {
          continue;
        }
        float score = 0.0f;
        for (int n = 0; n < count; n++) {
          if (trial[n]) {
            score += depth[n];
          }
        }
        if (score > best) {
          best = score;
          best_count = n_in;
          memcpy(keep, trial, count);
        }
        if (kind > 0 && score > best_pair) {
          best_pair = score;
          pair_x = tx;
          pair_y = ty;
          memcpy(keep_pair, trial, count);
        }
      }
    }
  }
  if (best <= 0.0f) {
    return false;
  }

  if (best_count >= kFullEdges) {
    for (int attempt = 0; attempt < 2; attempt++) {
      if (!fit_circle(xs, ys, keep, count, ox, oy, cx, cy, r)) {
        return false;
      }
      *agree = mark_inliers(xs, ys, count, *cx, *cy, *r, keep);
      if (*agree < kMinEdges) {
        return false;
      }
    }
    return true;
  }

  // Short arc: only circles of the known radius are trusted here.
  if (best_pair <= 0.0f) {
    return false;
  }
  memcpy(keep, keep_pair, count);
  *cx = pair_x;
  *cy = pair_y;
  *r = known_radius;
  for (int attempt = 0; attempt < 2; attempt++) {
    if (!fit_center(xs, ys, keep, count, *r, cx, cy)) {
      return false;
    }
    *agree = mark_inliers(xs, ys, count, *cx, *cy, *r, keep);
    if (*agree < kMinEdges) {
      return false;
    }
  }
  return true;
}

// The center may be outside the picture by up to kOffFrame radii, for a ball half out of view.
static bool center_allowed(int width, int height, float x, float y, float r) {
  float margin = kOffFrame * r;
  return x >= -margin && y >= -margin && x <= (float)(width - 1) + margin && y <= (float)(height - 1) + margin;
}

// One fit pass from (x, y). On success, updates x, y, r, full and the edge arrays in fit.
static bool fit_pass(const uint8_t *gray, int width, int height, float *x, float *y, float *r, float radius,
                     float *level, float *min_depth, bool require_level, BallFit *fit, bool *full) {
  float pass_level;
  float pass_depth;
  float nx;
  float ny;
  float nr;
  int agree;
  float depth[kRays];

  if (!center_allowed(width, height, *x, *y, *r)) {
    return false;
  }
  if (edge_level(gray, width, height, *x, *y, *r, &pass_level, &pass_depth)) {
    *level = pass_level;
    *min_depth = pass_depth;
  } else if (require_level) {
    return false;
  }
  fit->edges = scan_edges(gray, width, height, *x, *y, *r, *level, *min_depth, fit->edge_x, fit->edge_y, depth);
  if (!fit_robust(fit->edge_x, fit->edge_y, depth, fit->edge_kept, fit->edges, *x, *y, radius, &nx, &ny, &nr,
                  &agree)) {
    return false;
  }
  if (nr < kRadiusMin || nr > kRadiusMax || !inside_dark(gray, width, height, nx, ny, nr, *level)) {
    return false;
  }
  *x = nx;
  *y = ny;
  *r = nr;
  *full = agree >= kFullEdges;
  return true;
}

// Two passes: the first from the starting point, the second from the first circle's
// center, so the rays come out evenly around the ball. If the level cannot be measured
// around the second center (most of it off the picture), the first level is kept.
// If pass 2 fails after a valid pass 1 (common when the center sits on the frame edge),
// pass 1's circle is kept. full is true when the edge points cover enough of the outline
// to trust the radius.
static bool fit_from(const uint8_t *gray, int width, int height, float start_x, float start_y, float radius,
                     BallFit *fit, bool *full) {
  float x = start_x;
  float y = start_y;
  float r = radius;
  float level = 0.0f;
  float min_depth = 0.0f;
  float pass1_x;
  float pass1_y;
  float pass1_r;
  bool pass1_full;
  float pass1_edge_x[kRays];
  float pass1_edge_y[kRays];
  uint8_t pass1_edge_kept[kRays];
  int pass1_edges;

  if (!fit_pass(gray, width, height, &x, &y, &r, radius, &level, &min_depth, true, fit, full)) {
    return false;
  }

  pass1_x = x;
  pass1_y = y;
  pass1_r = r;
  pass1_full = *full;
  pass1_edges = fit->edges;
  memcpy(pass1_edge_x, fit->edge_x, sizeof(pass1_edge_x));
  memcpy(pass1_edge_y, fit->edge_y, sizeof(pass1_edge_y));
  memcpy(pass1_edge_kept, fit->edge_kept, sizeof(pass1_edge_kept));

  if (!fit_pass(gray, width, height, &x, &y, &r, radius, &level, &min_depth, false, fit, full) ||
      !center_allowed(width, height, x, y, r)) {
    x = pass1_x;
    y = pass1_y;
    r = pass1_r;
    *full = pass1_full;
    fit->edges = pass1_edges;
    memcpy(fit->edge_x, pass1_edge_x, sizeof(pass1_edge_x));
    memcpy(fit->edge_y, pass1_edge_y, sizeof(pass1_edge_y));
    memcpy(fit->edge_kept, pass1_edge_kept, sizeof(pass1_edge_kept));
  }
  if (!center_allowed(width, height, x, y, r)) {
    return false;
  }
  fit->x = x;
  fit->y = y;
  fit->r = r;
  return true;
}

// While the ball is tracked, the fit starts where the last two frames say it will be.
// Otherwise, or if that fails, it tries the grid search's starting points in turn.
// The radius is only learned from fits that see enough of the outline.
static bool locate(const uint8_t *gray, int width, int height, BallFit *fit) {
  static bool tracking = false;
  static float last_x = 0.0f;
  static float last_y = 0.0f;
  static float step_x = 0.0f;
  static float step_y = 0.0f;
  static float radius = kBallRadius;
  float start_x[kStarts];
  float start_y[kStarts];
  bool ok = false;
  bool full = false;

  fit->found = false;
  fit->x = 0.0f;
  fit->y = 0.0f;
  fit->r = 0.0f;
  fit->edges = 0;
  if (tracking) {
    ok = fit_from(gray, width, height, last_x + step_x, last_y + step_y, radius, fit, &full);
  }
  if (!ok) {
    int starts = rough_centers(gray, width, height, start_x, start_y);
    for (int i = 0; i < starts && !ok; i++) {
      ok = fit_from(gray, width, height, start_x[i], start_y[i], radius, fit, &full);
    }
  }
  if (!ok) {
    tracking = false;
    return false;
  }

  if (tracking) {
    step_x = fit->x - last_x;
    step_y = fit->y - last_y;
  } else {
    step_x = 0.0f;
    step_y = 0.0f;
  }
  last_x = fit->x;
  last_y = fit->y;
  if (full) {
    radius += (fit->r - radius) * 0.2f;
  }
  tracking = true;
  fit->found = true;
  return true;
}

static void send_ball_line(int x, int y, int frame_ms) {
  Serial1.printf("x: %d, y: %d, frame: %d\n", x, y, frame_ms);
}

static void report_uart(const uint8_t *gray, int width, int height, int frame_ms) {
  static int prev_x = 160;
  static int prev_y = 140;
  static int64_t lost_us = 0;
  int x = 0;
  int y = 0;
  bool found = locate(gray, width, height, &job_fit);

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
  send_ball_line(x, y, frame_ms);
  Serial1.flush();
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
  out_fit = job_fit;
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

// "##GRAY width height checksum found x y r count", then "x y kept" for each edge point.
// Positions are in half pixels, like the GPIO13 line.
static int picture_header(char *text, int size) {
  int len = snprintf(text, size, "##GRAY %d %d %u %d %d %d %d %d", out_width, out_height, (unsigned)out_sum,
                     out_fit.found ? 1 : 0, half_px(out_fit.x), half_px(out_fit.y), half_px(out_fit.r),
                     out_fit.edges);
  for (int i = 0; i < out_fit.edges; i++) {
    len += snprintf(text + len, size - len, " %d %d %d", half_px(out_fit.edge_x[i]), half_px(out_fit.edge_y[i]),
                    out_fit.edge_kept[i]);
  }
  len += snprintf(text + len, size - len, "\n");
  return len;
}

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
  for (int k = 0; k < kRays; k++) {
    float angle = 2.0f * (float)M_PI * (float)k / (float)kRays;
    ray_cos[k] = cosf(angle);
    ray_sin[k] = sinf(angle);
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
