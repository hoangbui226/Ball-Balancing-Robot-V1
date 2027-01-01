# Ball Balancing Robot V1

A three-servo plate that keeps a ball centered. An ESP32-CAM looks down at the plate and finds the ball.
An STM32 Nucleo runs a PID loop and the plate's inverse kinematics, then drives the three servos.

<p align="center">
  <img src="media/cover.jpg" alt="Ball balancer on the lab bench" width="700">
</p>

## Demo




https://github.com/user-attachments/assets/ffcca099-3ca5-4e46-9e72-2fd19c7f7e00





## Gallery

| Build | CAD |
|---|---|
| <img src="media/cover-2.jpg" alt="Assembled robot with the Nucleo" width="400"> | <img src="media/cad.png" alt="Fusion model" width="400"> |

## How it works

```mermaid
flowchart LR
    CAM["ESP32-CAM<br/>find the orange ball<br/>in YUV"]

    subgraph MCU["STM32 Nucleo-L152RE"]
        direction TB
        ERR["Error calculation"]
        PID["PID + filter"]
        IK["Inverse kinematics"]
        ERR --> PID --> IK
    end

    SERVO["Servos"]
    PLATE(["Plate + ball"])
    PC["PC / MATLAB<br/>live plots"]

    CAM -- "UART 460800<br/>x, y" --> ERR
    IK -- "PWM 50 Hz" --> SERVO
    SERVO -- "tilt" --> PLATE
    CAM -. "camera sees<br/>the ball move" .- PLATE
    MCU -- "USB 115200<br/>x y dt" --> PC
```

1. **Vision** ([vision/ball_track](vision/ball_track)): the ESP32-CAM reads 160×120 YUV422 frames and finds the orange ball
   by its color (high Cr, low Cb), so shadows and the white plate drop out. Each frame it sends `x: …, y: …` in half pixels.
2. **Control** ([firmware/Core/Src/main.c](firmware/Core/Src/main.c)): the STM32 takes the error from the plate center (160, 140),
   with a ±10 deadband.
3. **PID** ([pid.c](firmware/Core/Src/pid.c)): one PID per axis, then a low-pass filter. The output is a tilt direction
   and a tilt amount, capped at 15° by `tanh`.
4. **Inverse kinematics** ([ik.c](firmware/Core/Src/ik.c)): turns the tilt into three servo angles.
5. **Servos**: a new pulse starts right away instead of waiting for the next 20 ms period.

### Camera latency

The camera gives a new position every 16 ms. Each position is about 19–20 ms old when the STM32 gets it,
counted from the moment the sensor starts the frame:

```mermaid
flowchart LR
    A["Frame readout<br/>~16.9 ms"] --> B["Ball detection<br/>~1.7 ms"]
    B --> C["UART<br/>~1 ms"]
    C --> D(["Total<br/>≈ 19–20 ms"])
```

Most of the delay is the sensor sending the frame. The ball search is under 10% of it, so a faster camera would
help more than a faster search. The ESP32 log these numbers come from is under [Challenges](#challenges).

## Hardware

| Part | Qty |
|---|---|
| STM32 Nucleo-L152RE | 1 |
| ESP32-CAM (AI-Thinker) | 1 |
| ReadyToSky 20 kg 180° servo | 3 |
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

The ESP32-CAM sends one line per frame to the STM32 (GPIO13, 460800 baud):

```
x: 168, y: 155, frame: 16, q: 16891, det: 1722
x: 166, y: 155, frame: 16, q: 16891, det: 1723
x: 164, y: 155, frame: 16, q: 16891, det: 1721
```

`x` and `y` are the ball position in half pixels, `frame` is the time since the previous frame in milliseconds,
`q` is the time from the start of the frame to the start of the search and `det` is the search time, both in
microseconds.

The MATLAB scripts in [matlab/](matlab) read the ball position live from the STM32 (ST-Link COM port, 115200 baud):

| Script | Shows |
|---|---|
| `pid.m` | error over time and the deadband |
| `plate.m` | the ball on the plate |
| `velocity.m` | ball speed |
| `fov.m` | what each lens sees at a given camera height |

Set `port` at the top of each script, and close the serial monitor first. The PID gains are at the top of [pid.c](firmware/Core/Src/pid.c).

## Challenges

Most of the time on this project went into the camera. The controller can only be as fast as the ball position it gets.

**1. Getting the position fast enough**

- **JPEG: dt ≈ 120 ms.** The first version streamed JPEG frames and decoded them to find the ball.
  Decoding took so long that a new position arrived only every 100–120 ms. That is too slow for a ball that rolls
  off the plate in well under a second.

  <img src="media/camera-rgb-orange-mask.png" alt="JPEG frame, dt about 120 ms, the mask catches only part of the ball" width="600">

- **Black ball, grayscale: dt ≈ 54 ms.** Next I switched to a black ball on the white plate and read grayscale
  frames, so no decoding was needed. That cut dt to about 54 ms, but it was still too slow for the ball to settle.

  <img src="media/camera-gray-black-ball.png" alt="Grayscale frame of the black ball from under the plate, with its mask" width="600">

- **Orange ball, raw YUV (current): dt = 16 ms.** The tracker now reads small 160×120 YUV422 frames straight from
  the sensor, which runs at about 60 fps, and picks the orange pixels by color (high Cr, low Cb). Nothing is decoded,
  and shadows and the white plate drop out whatever their brightness. The ESP32 log below shows a new position every
  16 ms (`frame`), the time from the start of a frame to the start of the search (`q`, in µs) and the search time
  (`det`, in µs).

  <img src="media/dt.png" alt="ESP32 log: frame 16 ms, q about 16.9 ms, det about 1.7 ms" width="600">

**2. Seeing the whole plate**

At first the camera sat under the plate, about 10 cm away, looking up through the clear acrylic. Its lens has only
a 66° field of view, so from that distance it covered just the middle of the plate and lost the ball as soon as it
moved toward an edge. The MATLAB model below shows it: the red box is what the camera saw, the hexagon is the plate.

Seeing the whole plate from 10 cm would take a lens of about 120°. Instead of changing the camera, I moved it to a
tower about 24 cm above the plate, where the 66° view covers the whole plate.

| Camera under the plate (MATLAB model) | Camera above the plate |
|---|---|
| <img src="media/matlab-plate-view.png" alt="Camera field of view covering only the middle of the plate" width="400"> | <img src="media/camera-yuv-tracking.png" alt="Top camera view with the YUV thresholds" width="400"> |

## Repository layout

```
firmware/          STM32CubeIDE project (main.c, pid.c, ik.c)
vision/ball_track/ ESP32-CAM ball tracker + view.py
matlab/            live plots from the STM32 log
cad/               Fusion design files
BOM.xlsx           parts list
LICENSE            GPL-3.0
```

## Credits

Built on the open-source [Ball-Balancing-Robot](https://github.com/I-M-Robotics-Lab/Ball-Balancing-Robot)
by I-M-Robotics-Lab (GPL-3.0).

- **Control logic:** the PID and inverse kinematics are ported from their Python code to C, with my own gains
  and plate dimensions.
- **CAD:** based on their design, modified to fit my boards.
- **Electronics:** the Raspberry Pi is replaced by an STM32, and the Pi camera by an ESP32-CAM:

| | Original | This project |
|---|---|---|
| Control | Raspberry Pi (Python) | STM32 Nucleo-L152RE (C) |
| Vision | Pi camera + OpenCV | ESP32-CAM, raw YUV |
| Servo driver | PCA9685 (I2C) | STM32 timers (PWM) |
