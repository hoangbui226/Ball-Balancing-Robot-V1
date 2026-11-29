"""Show the grayscale plate from ball_track.ino.

Close the Arduino Serial Monitor first, or the port is busy.
Flash vision/ball_track/ball_track.ino, then:

    python vision/ball_track/view.py --port COM7

The circle, cross and dots come from the ESP32, so they are what the STM32 receives.
Cyan circle: fitted ball outline. Green dots: edge points used in the fit.
Red dots: edge points dropped as off the circle (shadow, glare, plate marks).
g shows or hides the square grid with each square's average shade.
q closes the camera window.
"""

from __future__ import annotations

import argparse

import cv2
import numpy as np
import serial


MAGIC = b"##GRAY "
GRID = 20

# Same values as vision/calibration/ball_settings.txt. Saturation stays 0.
BRIGHTNESS = -2
CONTRAST = 2
SATURATION = 0
EXPOSURE = 82
GAIN = 2
WHITEBAL = 1
AUTO_EXPOSURE = 0
LIGHT = 0


def parse_args():
    parser = argparse.ArgumentParser(description="ESP32 grayscale ball tracker picture")
    parser.add_argument("--port", required=True, help="COM port from Arduino Tools, Port")
    parser.add_argument("--baud", type=int, default=1500000)
    return parser.parse_args()


def camera_command():
    return (
        f"S {BRIGHTNESS} {CONTRAST} {SATURATION} {EXPOSURE} {GAIN} "
        f"{WHITEBAL} {AUTO_EXPOSURE} {LIGHT}\n"
    ).encode()


def parse_fit(parts):
    """found x y r count, then x y kept for each edge point. Positions are in half pixels."""
    if len(parts) < 5:
        return None
    found, x2, y2, r2, count = parts[:5]
    points = parts[5:]
    if count < 0 or len(points) != count * 3:
        return None
    edges = [(points[i], points[i + 1], points[i + 2]) for i in range(0, len(points), 3)]
    return {"found": found == 1, "x2": x2, "y2": y2, "r2": r2, "edges": edges}


def take_frame(buf: bytearray):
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
        if len(parts) < 3:
            del buf[: len(MAGIC)]
            continue

        width, height, crc = parts[:3]
        if not 8 <= width <= 1600 or not 8 <= height <= 1200:
            del buf[: len(MAGIC)]
            continue

        payload = newline + 1
        end = payload + width * height
        if len(buf) < end:
            return None

        gray = np.frombuffer(buf[payload:end], dtype=np.uint8).copy()
        del buf[:end]
        total = int(gray.sum(dtype=np.uint64)) & 0xFFFFFFFF
        if total != crc:
            continue
        return gray.reshape(height, width), parse_fit(parts[3:])


def plate_grid(gray):
    """Mean shade of each GRID-by-GRID square. 0 is black and 255 is white."""
    height, width = gray.shape[:2]
    rows = height // GRID
    cols = width // GRID
    means = np.empty((rows, cols), np.int32)
    for row in range(rows):
        y0 = row * GRID
        for col in range(cols):
            x0 = col * GRID
            cell = gray[y0 : y0 + GRID, x0 : x0 + GRID]
            means[row, col] = int(round(float(cell.mean())))
    return means


def draw_grid(show, means, scale):
    rows, cols = means.shape
    for row in range(rows):
        for col in range(cols):
            x0 = col * GRID * scale
            y0 = row * GRID * scale
            x1 = x0 + GRID * scale
            y1 = y0 + GRID * scale
            cv2.rectangle(show, (x0, y0), (x1 - 1, y1 - 1), (90, 90, 90), 1)
            cv2.putText(
                show,
                str(int(means[row, col])),
                (x0 + 4, y0 + 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )


def screen(value, scale):
    """Pixel position in the enlarged window. Each pixel is a scale-by-scale block."""
    return int(round((value + 0.5) * scale))


def draw_cross(show, cx, cy, scale):
    x = screen(cx, scale)
    y = screen(cy, scale)
    cv2.line(show, (x - 8, y), (x + 8, y), (0, 255, 0), 1)
    cv2.line(show, (x, y - 8), (x, y + 8), (0, 255, 0), 1)


def draw_fit(show, fit, scale):
    """Draw the ESP32 circle fit. Returns the text for the top left corner."""
    if fit is None:
        return "no fit in header"
    for x2, y2, kept in fit["edges"]:
        color = (0, 255, 0) if kept else (0, 0, 255)
        cv2.circle(show, (screen(x2 / 2, scale), screen(y2 / 2, scale)), 3, color, -1)
    if not fit["found"]:
        return "lost"
    cx = fit["x2"] / 2
    cy = fit["y2"] / 2
    radius = int(round(fit["r2"] / 2 * scale))
    cv2.circle(show, (screen(cx, scale), screen(cy, scale)), radius, (255, 255, 0), 1)
    draw_cross(show, cx, cy, scale)
    return f"{fit['x2']} {fit['y2']}  r {fit['r2'] / 2:.1f}"


def main():
    args = parse_args()
    port = serial.Serial(args.port, args.baud, timeout=0)
    try:
        port.set_buffer_size(rx_size=262144, tx_size=4096)
    except (AttributeError, OSError, serial.SerialException):
        pass
    port.reset_input_buffer()
    port.write(camera_command())
    cv2.namedWindow("gray")

    buf = bytearray()
    show_grid = True
    waiting = np.zeros((480, 640, 3), np.uint8)
    cv2.putText(waiting, "waiting for camera", (40, 240), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.imshow("gray", waiting)

    try:
        while True:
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
                gray, fit = latest
                height, width = gray.shape[:2]
                scale = 1 if width > 400 else 4 if width <= 200 else 2
                show = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                show = cv2.resize(show, (width * scale, height * scale), interpolation=cv2.INTER_NEAREST)
                if show_grid:
                    draw_grid(show, plate_grid(gray), scale)
                text = draw_fit(show, fit, scale)
                color = (0, 255, 0) if fit is not None and fit["found"] else (0, 0, 255)
                cv2.putText(show, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
                cv2.imshow("gray", show)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("g"):
                show_grid = not show_grid
    finally:
        port.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
