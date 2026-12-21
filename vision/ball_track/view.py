"""Show the color plate from ball_track.ino and tune the orange test.

Close the Arduino Serial Monitor first, or the port is busy.
Flash vision/ball_track/ball_track.ino, then:

    python vision/ball_track/view.py --port COM7

The circle and cross come from the ESP32, so they are what the STM32 receives.
Cyan circle: disc with the same area as the orange pixels. Green cross: their centroid.
Red square: the plate center the STM32 steers the ball to.
Green: pixels that pass the orange test, worked out here with the same rule as the ESP32.
Left click: prints Y, cb, cr around that spot (5 x 5 average), to read the ball's and the plate's real values.
The sliders set that rule and send it to the ESP32 as "O cr_min cb_max y_min".
  cr min: how red (V - 128) a pixel must at least be.
  -cb max: how little blue (U - 128) it may have; the slider is the negative, so 8 means cb <= -8.
  y min: how bright it must at least be.
m shows or hides the green mask.
q closes the camera window.
"""

from __future__ import annotations

import argparse

import cv2
import numpy as np
import serial


MAGIC = b"##YUV "
WINDOW = "camera"

# Tuned from the old grayscale calibration (brightness -2, contrast 2, exposure 82, gain 2), except:
# EXPOSURE counts sensor lines, and ball_track runs the sensor clock twice as fast
# as the old calibration sketch (CLKRC 0 instead of 1), so 2 x 82 gave the same exposure time.
# The orange ball is far brighter than the black one, and 164 burned its middle to white, so back to 82.
# LIGHT 3 (office, fixed white balance) and SATURATION 2 tinted the whole picture purple.
# LIGHT 0 is automatic white balance. Once the white plate looks white, read its cb and cr with a click,
# then try a fixed LIGHT (1 sunny, 2 cloudy, 3 office, 4 home) that keeps them near 0: automatic white
# balance drifts with the scene and moves the orange test with it.
BRIGHTNESS = -2
CONTRAST = 2
SATURATION = 0
EXPOSURE = 82
GAIN = 2
WHITEBAL = 1
AUTO_EXPOSURE = 0
LIGHT = 0

# Start values of the orange test. Must match cr_min, cb_max, y_min in ball_track.ino.
CR_MIN = 20
CB_MAX = -8
Y_MIN = 40

# Plate center the STM32 steers to, in half-pixels. Must match err_x, err_y in main.c.
CENTER_X2 = 160
CENTER_Y2 = 140


def parse_args():
    parser = argparse.ArgumentParser(description="ESP32 orange ball tracker picture")
    parser.add_argument("--port", required=True, help="COM port from Arduino Tools, Port")
    parser.add_argument("--baud", type=int, default=1500000)
    return parser.parse_args()


def camera_command():
    return (
        f"S {BRIGHTNESS} {CONTRAST} {SATURATION} {EXPOSURE} {GAIN} "
        f"{WHITEBAL} {AUTO_EXPOSURE} {LIGHT}\n"
    ).encode()


def orange_command(cr_min, cb_max, y_min):
    return f"O {cr_min} {cb_max} {y_min}\n".encode()


def take_frame(buf: bytearray):
    """Latest whole picture in buf: (yuyv bytes as height x width x 2, fit) or None."""
    while True:
        start = buf.find(MAGIC)
        if start < 0:
            if len(buf) > 64:
                del buf[:-64]
            return None
        if start > 0:
            del buf[:start]

        newline = buf.find(b"\n", len(MAGIC))
        if newline < 0:
            return None

        try:
            parts = [int(part) for part in buf[len(MAGIC) : newline].split()]
        except ValueError:
            del buf[: len(MAGIC)]
            continue
        if len(parts) != 8:
            del buf[: len(MAGIC)]
            continue

        width, height, crc = parts[:3]
        if not 8 <= width <= 1600 or not 8 <= height <= 1200 or width % 2:
            del buf[: len(MAGIC)]
            continue

        payload = newline + 1
        end = payload + width * height * 2
        if len(buf) < end:
            return None

        yuyv = np.frombuffer(buf[payload:end], dtype=np.uint8).copy()
        del buf[:end]
        total = int(yuyv.sum(dtype=np.uint64)) & 0xFFFFFFFF
        if total != crc:
            continue
        found, x2, y2, r2, count = parts[3:]
        fit = {"found": found == 1, "x2": x2, "y2": y2, "r2": r2, "count": count}
        return yuyv.reshape(height, width, 2), fit


def orange_mask(yuyv, cr_min, cb_max, y_min):
    """Same rule as pair_orange() and the per-pixel brightness test in ball_track.ino."""
    height, width = yuyv.shape[:2]
    quads = yuyv.reshape(height, width // 2, 4).astype(np.int16)
    color = (quads[:, :, 3] - 128 >= cr_min) & (quads[:, :, 1] - 128 <= cb_max)
    color = np.repeat(color, 2, axis=1)
    return color & (yuyv[:, :, 0] >= y_min)


def color_at(yuyv, x, y):
    """Mean Y, cb, cr of the 5 x 5 pixels around (x, y). cb = U - 128, cr = V - 128."""
    height, width = yuyv.shape[:2]
    y0, y1 = max(0, y - 2), min(height, y + 3)
    x0 = max(0, x - 2) & ~1  # even, so U is in even columns and V in odd ones
    x1 = min(width, x0 + 6)
    patch = yuyv[y0:y1, x0:x1].astype(np.float64)
    return patch[:, :, 0].mean(), patch[:, 0::2, 1].mean() - 128, patch[:, 1::2, 1].mean() - 128


def screen(value, scale):
    """Pixel position in the enlarged window. Each pixel is a scale-by-scale block."""
    return int(round((value + 0.5) * scale))


def draw_fit(show, fit, scale):
    """Draw the ESP32 result. Returns the text for the top left corner."""
    if not fit["found"]:
        return "lost"
    cx = fit["x2"] / 2
    cy = fit["y2"] / 2
    x = screen(cx, scale)
    y = screen(cy, scale)
    radius = int(round(fit["r2"] / 2 * scale))
    cv2.circle(show, (x, y), radius, (255, 255, 0), 1)
    cv2.line(show, (x - 8, y), (x + 8, y), (0, 255, 0), 1)
    cv2.line(show, (x, y - 8), (x, y + 8), (0, 255, 0), 1)
    return f"{fit['x2']} {fit['y2']}  r {fit['r2'] / 2:.1f}  n {fit['count']}"


def main():
    args = parse_args()
    port = serial.Serial(args.port, args.baud, timeout=0)
    try:
        port.set_buffer_size(rx_size=262144, tx_size=4096)
    except (AttributeError, OSError, serial.SerialException):
        pass
    port.reset_input_buffer()
    port.write(camera_command())
    port.write(orange_command(CR_MIN, CB_MAX, Y_MIN))

    cv2.namedWindow(WINDOW)
    cv2.createTrackbar("cr min", WINDOW, CR_MIN, 127, lambda _: None)
    cv2.createTrackbar("-cb max", WINDOW, -CB_MAX, 128, lambda _: None)
    cv2.createTrackbar("y min", WINDOW, Y_MIN, 255, lambda _: None)
    sent = (CR_MIN, CB_MAX, Y_MIN)

    shown = {"yuyv": None, "scale": 1, "click": ""}

    def on_mouse(event, mx, my, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or shown["yuyv"] is None:
            return
        x, y = mx // shown["scale"], my // shown["scale"]
        height, width = shown["yuyv"].shape[:2]
        if 0 <= x < width and 0 <= y < height:
            lum, cb, cr = color_at(shown["yuyv"], x, y)
            shown["click"] = f"({x},{y}) Y {lum:.0f} cb {cb:+.0f} cr {cr:+.0f}"
            print(shown["click"])

    cv2.setMouseCallback(WINDOW, on_mouse)

    buf = bytearray()
    show_mask = True
    waiting = np.zeros((480, 640, 3), np.uint8)
    cv2.putText(waiting, "waiting for camera", (40, 240), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.imshow(WINDOW, waiting)

    try:
        while True:
            rule = (
                cv2.getTrackbarPos("cr min", WINDOW),
                -cv2.getTrackbarPos("-cb max", WINDOW),
                cv2.getTrackbarPos("y min", WINDOW),
            )
            if rule != sent:
                port.write(orange_command(*rule))
                sent = rule

            pending = port.in_waiting
            if pending:
                buf.extend(port.read(pending))
            latest = None
            while True:
                got = take_frame(buf)
                if got is None:
                    break
                latest = got
            if latest is not None:
                yuyv, fit = latest
                height, width = yuyv.shape[:2]
                scale = 1 if width > 400 else 4 if width <= 200 else 2
                shown["yuyv"], shown["scale"] = yuyv, scale
                show = cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUYV)
                if show_mask:
                    show[orange_mask(yuyv, *rule)] = (0, 255, 0)
                show = cv2.resize(show, (width * scale, height * scale), interpolation=cv2.INTER_NEAREST)
                cx, cy = screen(CENTER_X2 / 2, scale), screen(CENTER_Y2 / 2, scale)
                cv2.rectangle(show, (cx - 3 * scale, cy - 3 * scale), (cx + 3 * scale, cy + 3 * scale), (0, 0, 255), 1)
                text = draw_fit(show, fit, scale)
                color = (0, 255, 0) if fit["found"] else (0, 0, 255)
                cv2.putText(show, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
                if shown["click"]:
                    cv2.putText(show, shown["click"], (8, show.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (0, 255, 255), 2, cv2.LINE_AA)
                cv2.imshow(WINDOW, show)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("m"):
                show_mask = not show_mask
    finally:
        port.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
