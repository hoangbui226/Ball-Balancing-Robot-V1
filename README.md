# STM32 PID Ball Balancer

![C](https://img.shields.io/badge/C-%2300599C.svg?style=for-the-badge&logo=c&logoColor=white)
![STM32](https://img.shields.io/badge/STM32-%2303234B.svg?style=for-the-badge&logo=stmicroelectronics&logoColor=white)
![STM32CubeIDE](https://img.shields.io/badge/STM32CubeIDE-%2303234B.svg?style=for-the-badge&logo=stmicroelectronics&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-%23E7352C.svg?style=for-the-badge&logo=espressif&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-%2300878F.svg?style=for-the-badge&logo=arduino&logoColor=white)
![Fusion](https://img.shields.io/badge/Fusion-%23F26722.svg?style=for-the-badge&logo=autodesk&logoColor=white)

A three-servo plate that keeps a ball centered. An ESP32-CAM looks down at the plate and finds the ball.
An STM32 Nucleo runs a PID loop and the plate's inverse kinematics, then drives the three servos.

<p align="center">
  <img src="media/cover.jpg" alt="Ball balancer on the lab bench" width="700">
</p>

<!-- TODO video: add a "## Demo" heading, pick one option and remove these comment marks.

Option A, GitHub player: edit this README on github.com, drag the .mp4 (max 10 MB) here,
and GitHub writes a https://github.com/user-attachments/assets/... line. Keep that line on its own.

Option B, YouTube: replace VIDEO_ID twice.
<p align="center">
  <a href="https://www.youtube.com/watch?v=VIDEO_ID">
    <img src="https://img.youtube.com/vi/VIDEO_ID/maxresdefault.jpg" alt="Demo video" width="700">
  </a>
</p>
-->

## Gallery

| Build | CAD |
|---|---|
| <img src="media/cover-2.jpg" alt="Assembled robot with the Nucleo" width="400"> | <img src="media/model.png" alt="Fusion model" width="400"> |

## How it works

```
ESP32-CAM ──UART 460800──▶ STM32 Nucleo-L152RE ──PWM 50 Hz──▶ 3 × DS3218 servos ──▶ plate
 find the ball (YUV)        error → PID → IK
 "x: …, y: …"               log "x y dt" ──USB 115200──▶ PC / MATLAB
```

1. **Vision** ([vision/ball_track](vision/ball_track)): the ESP32-CAM reads 160×120 YUV422 frames and finds the orange ball
   by its color (high Cr, low Cb), so shadows and the white plate drop out. Each frame it sends `x: …, y: …` in half pixels.
2. **Control** ([firmware/Core/Src/main.c](firmware/Core/Src/main.c)): the STM32 takes the error from the plate center (160, 140),
   with a ±10 deadband.
3. **PID** ([pid.c](firmware/Core/Src/pid.c)): one PID per axis, then a low-pass filter. The output is a tilt direction
   and a tilt amount, capped at 15° by `tanh`.
4. **Inverse kinematics** ([ik.c](firmware/Core/Src/ik.c)): turns the tilt into three servo angles.
5. **Servos**: a new pulse starts right away instead of waiting for the next 20 ms period.

## Hardware

| Part | Qty |
|---|---|
| STM32 Nucleo-L152RE | 1 |
| ESP32-CAM (AI-Thinker) | 1 |
| DS3218 180° servo + arm | 3 |
| 2 mm acrylic sheet (plate) | 1 |
| 5–6 V power supply, 6 A or more | 1 |
| Table tennis ball, orange | 1 |

The full list with screws and nuts is in [BOM.xlsx](BOM.xlsx). The 3D design is in [cad/](cad).

## Wiring

| From | To |
|---|---|
| ESP32-CAM GPIO13 (TX) | Nucleo D2 / PA10 (USART1 RX) |
| Arm A servo signal (bottom of the image) | Nucleo D13 / PA5 |
| Arm B servo signal (right of the image) | Nucleo D11 / PA7 |
| Arm C servo signal (left of the image) | Nucleo D12 / PA6 |
| All GND | common ground |

The servos take power from the 5–6 V supply, not from the Nucleo.

Camera axes: image +x is to the right and +y is down. Arm C (D12) moves the ball left and right.
If arms A and B lean the wrong way, swap D13 and D11.

## Build and flash

**STM32 firmware**
1. In STM32CubeIDE, choose *File → Import → Existing Projects into Workspace* and select [firmware/](firmware).
2. Build and flash the Nucleo. At startup the servos sweep, then hold 62°, where the plate is level.

**ESP32-CAM tracker**
1. Open [vision/ball_track/ball_track.ino](vision/ball_track/ball_track.ino) in the Arduino IDE. Pick the AI-Thinker ESP32-CAM board and enable PSRAM.
2. Flash it.
3. Optional: to watch the camera and tune the color thresholds, run
   ```
   pip install opencv-python numpy pyserial
   python vision/ball_track/view.py --port COM7
   ```
   Reset the ESP32 before you run the robot, because the picture stream slows the tracker.

## Logs and tuning

The STM32 prints one line per camera frame on the ST-Link virtual COM port (115200 baud):

```
x y dt
172 133 0
170 135 20
```

`x` and `y` are the ball position in half pixels, and `dt` is the time in milliseconds since the previous line.

The MATLAB scripts in [matlab/](matlab) read this log live:

| Script | Shows |
|---|---|
| `pid.m` | error over time and the deadband |
| `plate.m` | the ball on the plate |
| `velocity.m` | ball speed |
| `fov.m` | what each lens sees at a given camera height |

Set `port` at the top of each script, and close the serial monitor first. The PID gains are at the top of [pid.c](firmware/Core/Src/pid.c).

## Repository layout

```
firmware/          STM32CubeIDE project (main.c, pid.c, ik.c)
vision/ball_track/ ESP32-CAM ball tracker + view.py
matlab/            live plots from the STM32 log
cad/               Fusion design files
BOM.xlsx           parts list
```
