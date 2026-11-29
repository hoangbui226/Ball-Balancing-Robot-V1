"""Show the grayscale plate and the brightness of each square.

Close the Arduino Serial Monitor first, or the port is busy.
Flash vision/calibration/calibration.ino, then:

    python vision/calibration/view.py --port COM7

The camera sliders set the picture. The darkest square is tinted orange.
Click Save. q closes the camera window.
"""

from __future__ import annotations

import argparse
import time
import tkinter as tk
from pathlib import Path

import cv2
import numpy as np
import serial


MAGIC = b"##GRAY "
SETTINGS = Path(__file__).with_name("ball_settings.txt")
GRID = 20
CONTRAST_MIN = 30

DEFAULTS = {
    "brightness": -1,
    "contrast": 1,
    "exposure": 200,
    "gain": 0,
    "whitebal": 1,
    "auto_exposure": 1,
    "light": 0,
}


def parse_args():
    parser = argparse.ArgumentParser(description="ESP32 grayscale shade calibration")
    parser.add_argument("--port", required=True, help="COM port from Arduino Tools, Port")
    parser.add_argument("--baud", type=int, default=1500000)
    return parser.parse_args()


def load_settings():
    values = dict(DEFAULTS)
    if not SETTINGS.exists():
        return values
    for line in SETTINGS.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        key, _, raw = line.partition(" ")
        if key in values:
            values[key] = int(raw)
    return values


def save_settings(values):
    lines = ["# camera settings", ""]
    for key in DEFAULTS:
        lines.append(f"{key} {values[key]}")
    SETTINGS.write_text("\n".join(lines) + "\n", encoding="utf-8")


def make_controls(settings, ui):
    root = tk.Tk()
    root.title("camera")
    root.resizable(False, False)
    bars = [
        ("brightness", settings["brightness"] + 2, 4),
        ("contrast", settings["contrast"] + 2, 4),
        ("exposure", settings["exposure"], 1200),
        ("gain", settings["gain"], 30),
        ("white balance", settings["whitebal"], 1),
        ("light", settings["light"], 4),
        ("auto exposure", settings["auto_exposure"], 1),
    ]
    variables = {}
    for index, (name, value, limit) in enumerate(bars):
        row, column = divmod(index, 2)
        cell = tk.Frame(root)
        cell.grid(row=row, column=column, padx=4, pady=0, sticky="w")
        tk.Label(cell, text=name, width=14, anchor="w").pack(side="left")
        variable = tk.IntVar(value=int(np.clip(value, 0, limit)))
        tk.Scale(
            cell,
            from_=0,
            to=limit,
            orient=tk.HORIZONTAL,
            variable=variable,
            length=160,
            sliderlength=12,
            showvalue=True,
        ).pack(side="left")
        variables[name] = variable

    actions = tk.Frame(root)
    actions.grid(row=(len(bars) + 1) // 2, column=0, columnspan=2, pady=4)
    button = tk.Button(actions, text="Save", width=8, command=lambda: ui.__setitem__("save", True))
    button.pack(side="left", padx=4)
    return root, variables, button


def read_bars(variables):
    def pos(name):
        return variables[name].get()

    return {
        "brightness": pos("brightness") - 2,
        "contrast": pos("contrast") - 2,
        "exposure": pos("exposure"),
        "gain": pos("gain"),
        "whitebal": pos("white balance"),
        "auto_exposure": pos("auto exposure"),
        "light": pos("light"),
    }


def camera_command(values):
    return (
        f"S {values['brightness']} {values['contrast']} 0 "
        f"{values['exposure']} {values['gain']} {values['whitebal']} "
        f"{values['auto_exposure']} {values['light']}\n"
    ).encode()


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
            width, height, crc = [int(part) for part in buf[len(MAGIC) : newline].split()]
        except ValueError:
            del buf[: len(MAGIC)]
            continue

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
        return gray.reshape(height, width)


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


def contrast_grid(means):
    """How much darker each square is than the squares touching it."""
    rows, cols = means.shape
    score = np.zeros((rows, cols), np.int32)
    for row in range(rows):
        for col in range(cols):
            neighbors = []
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    y = row + dy
                    x = col + dx
                    if 0 <= y < rows and 0 <= x < cols:
                        neighbors.append(int(means[y, x]))
            score[row, col] = int(round(sum(neighbors) / len(neighbors))) - int(means[row, col])
    return score


def target_square(score):
    """The coarse square darker than its neighbors by at least CONTRAST_MIN."""
    best = int(score.max())
    if best < CONTRAST_MIN:
        return None
    rows, cols = np.where(score == best)
    return int(rows[0]), int(cols[0])


def fine_centroid(gray, means, score, row, col):
    """Center of the dark ball. The point can sit on a grid line."""
    rows, cols = means.shape
    ring = []
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            if max(abs(dy), abs(dx)) != 2:
                continue
            y = row + dy
            x = col + dx
            if 0 <= y < rows and 0 <= x < cols:
                ring.append(int(means[y, x]))
    level = int(round(sum(ring) / len(ring))) if ring else int(means[row, col]) + int(score[row, col])
    row0 = max(0, row - 2)
    row1 = min(rows - 1, row + 2)
    col0 = max(0, col - 2)
    col1 = min(cols - 1, col + 2)
    y0 = row0 * GRID
    y1 = (row1 + 1) * GRID
    x0 = col0 * GRID
    x1 = (col1 + 1) * GRID
    patch = gray[y0:y1, x0:x1].astype(np.int32)
    weight = np.clip(level - patch, 0, None).astype(np.float64)
    total = float(weight.sum())
    if total <= 0:
        return None
    yy, xx = np.mgrid[y0:y1, x0:x1]
    cx = float((xx * weight).sum() / total)
    cy = float((yy * weight).sum() / total)
    return int(round(cx * 2)), int(round(cy * 2)), cx, cy


def draw_grid(show, means, scale, target):
    rows, cols = means.shape
    for row in range(rows):
        for col in range(cols):
            x0 = col * GRID * scale
            y0 = row * GRID * scale
            x1 = x0 + GRID * scale
            y1 = y0 + GRID * scale
            detected = target is not None and abs(row - target[0]) <= 1 and abs(col - target[1]) <= 1
            if detected:
                cell = show[y0:y1, x0:x1]
                orange = np.empty_like(cell)
                orange[:] = (0, 140, 255)
                if (row, col) == target:
                    show[y0:y1, x0:x1] = cv2.addWeighted(cell, 0.35, orange, 0.65, 0)
                else:
                    show[y0:y1, x0:x1] = cv2.addWeighted(cell, 0.55, orange, 0.45, 0)
            cv2.rectangle(show, (x0, y0), (x1 - 1, y1 - 1), (90, 90, 90), 1)
            cv2.putText(
                show,
                str(int(means[row, col])),
                (x0 + 4, y0 + 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (0, 0, 255) if detected else (255, 255, 255),
                1,
                cv2.LINE_AA,
            )


def draw_cross(show, cx, cy, scale):
    x = int(round(cx * scale))
    y = int(round(cy * scale))
    cv2.line(show, (x - 8, y), (x + 8, y), (0, 255, 0), 1)
    cv2.line(show, (x, y - 8), (x, y + 8), (0, 255, 0), 1)


def main():
    args = parse_args()
    settings = load_settings()
    port = serial.Serial(args.port, args.baud, timeout=0)
    try:
        port.set_buffer_size(rx_size=262144, tx_size=4096)
    except (AttributeError, OSError, serial.SerialException):
        pass
    port.reset_input_buffer()
    ui = {"save": False, "saved_until": 0.0}
    cv2.namedWindow("gray")
    controls, variables, save_button = make_controls(settings, ui)
    port.write(camera_command(read_bars(variables)))

    buf = bytearray()
    sent = None
    last_pos = None
    prev_xy = None
    prev_at = None
    waiting = np.zeros((480, 640, 3), np.uint8)
    cv2.putText(waiting, "waiting for camera", (40, 240), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.imshow("gray", waiting)

    try:
        while True:
            values = read_bars(variables)
            command = camera_command(values)
            if command != sent:
                port.write(command)
                sent = command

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
                gray = latest
                height, width = gray.shape[:2]
                scale = 1 if width > 400 else 4 if width <= 200 else 2
                show = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                show = cv2.resize(show, (width * scale, height * scale), interpolation=cv2.INTER_NEAREST)
                means = plate_grid(gray)
                score = contrast_grid(means)
                target = target_square(score)
                draw_grid(show, means, scale, target)
                if target is None:
                    pos_text = None
                else:
                    found = fine_centroid(gray, means, score, target[0], target[1])
                    if found is None:
                        pos_text = None
                    else:
                        sx, sy, cx, cy = found
                        draw_cross(show, cx, cy, scale)
                        pos_text = f"{sx} {sy}"
                        now = time.perf_counter()
                        if prev_xy is None or prev_at is None:
                            dx, dy, dt = 0, 0, 0
                        else:
                            dx = sx - prev_xy[0]
                            dy = sy - prev_xy[1]
                            dt = int(round((now - prev_at) * 1000))
                        prev_xy = (sx, sy)
                        prev_at = now
                        print(f"x: {sx}, y: {sy}, dx: {dx}, dy: {dy}, dt: {dt}")
                        cv2.putText(show, pos_text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
                        last_pos = pos_text
                if pos_text is None and last_pos is not None:
                    print("no ball")
                    last_pos = None
                cv2.imshow("gray", show)

            save_button.config(text="saved" if time.time() < ui["saved_until"] else "Save")
            try:
                controls.update()
            except tk.TclError:
                break

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("s") or ui["save"]:
                ui["save"] = False
                values = read_bars(variables)
                save_settings(values)
                ui["saved_until"] = time.time() + 2.0
                print("saved", SETTINGS)
                print(values)
    finally:
        port.close()
        cv2.destroyAllWindows()
        try:
            controls.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
