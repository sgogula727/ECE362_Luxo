# Autonomous Finger-Following Lamp

ECE 36200 project: a desk lamp (based on the open-source LeLamp arm) that follows your
**index finger**. A camera on the lamp head sees your hand, a small neural network finds
the fingertip, and four servos turn the head so the light stays on it.

Everything runs on the **RP2350** of the Purdue Proton board. The laptop is only used
to upload the code and, optionally, to watch what the camera sees.

## How it works

```
 OV7670 camera ──PIO + DMA──► 160x120 grayscale picture
                                   │
                    core 1 ◄───────┤ copy
          ML model (Edge Impulse    │
          FOMO): finger / hand      │
                    │               │
                    └──► core 0: lock-on / following state machine
                                   │ fingertip pixel
                                   ▼
                     lamp_control.c (100 Hz): pixel → 3-D point → 4 joint angles
                                   │
                                   ▼
                     UART1 ──► Waveshare bus servo driver ──► 4 × STS3215 servos

 CAP1203 touch pads ──I2C──► lamp on/off, brightness     RGB LEDs ◄──PWM── lamp light
 UART0 + DMA ──► laptop: status text + live camera view (tools/viewer.py)
 GP17 ──► second RP2350 with the TFT display: HIGH while the lamp is on
```

**Using the lamp**
1. Touch **pad 1**: the lamp turns on (white) and the arm wakes up. Pads 2/3 = brighter/dimmer.
2. Press the on-board **GP21** button: following on (**green** = searching).
3. Hold your finger still in view for about a second: the lamp locks on (**red**) and follows it.
4. Finger gone for ~2 s: back to searching. Touch pad 1 again: the arm goes back to sleep.

## Peripherals

| Peripheral | Used for | File |
|---|---|---|
| **UART** (UART0 + DMA) | status text and camera pictures to the laptop, 3 Mbaud | `src/camera.c` |
| **UART** (UART1) | 4 Feetech STS3215 bus servos, 1 Mbaud | `src/uart_servos.c` |
| **I2C** (software) | CAP1203 capacitive touch pads | `src/i2c_touch.c` |
| **I2C-style SCCB** (software) | OV7670 camera register settings | `src/i2c_camera_sccb.c` |
| **PIO** + **DMA** | camera picture capture (+ **PWM** camera clock) | `src/pio_camera.c`, `src/ov7670.pio` |
| **PWM** | two RGB lamp LEDs | `src/pwm_leds.c` |
| **GPIO** (+ interrupt) | on-board button, signal to the TFT board | `src/gpio_io.c` |
| **Multicore** | the ML model runs on core 1 | `src/ml_finger.c` |

The **SPI** TFT display is driven by a second RP2350 board; this board tells it when the
lamp is on through GP17.

## Repository layout

```
├── platformio.ini       build setup (the lamp + one environment per test)
├── include/config.h     ALL pins and settings in one place
├── src/                 the lamp firmware
│   ├── main.c           start-up, lamp on/off, following state machine, main loop
│   ├── lamp_control.c   100 Hz controller: fingertip pixel → joint angles
│   ├── uart_*.c, i2c_*.c, pio_camera.c, pwm_leds.c, gpio_io.c   one file per peripheral
│   ├── ml_finger.c      runs the model on core 1, picks one target
│   └── motion_detect.c  first finger finder (frame differencing), switched off
├── lib/ei_model/        Edge Impulse model + C interface (ei_finger.h)
├── tests/               one small test program per subsystem
├── tools/               laptop scripts: viewer.py (camera view), capture.py (training photos)
├── ml/dataset/          2,330 training photos taken with the lamp's own camera
├── docs/calibration.md  arm calibration and bring-up
├── lelamp_runtime-main/ LeLamp PC runtime, used once to calibrate the servos
└── archive/             older versions, kept for reference
```

## Build and upload

Needs VS Code + PlatformIO (course setup) and the debug probe on the Proton's SWD header.

```
pio run -t upload                  # the lamp
python tools/viewer.py COM5        # optional: live camera view (pip install pyserial numpy opencv-python)
```

Settings are in `include/config.h`, for example `ENABLE_SERVOS 0` to test without moving
the arm, `TRACKING 0` for a system test (camera + base swings left/right), `COLLECT_MODE 1`
to take training photos with `tools/capture.py`.

At start-up the board prints numbered checks (`1)` … `7)`) that point to the wire at fault.

## Tests

Each test is a separate program that uses the same peripheral files:

| Command | Tests | Pass when |
|---|---|---|
| `pio run -e test_leds -t upload` | RGB LEDs (PWM) | both LEDs show white → red → green → blue together |
| `pio run -e test_touch -t upload` | touch pads (I2C), GP17 | each touch is printed, pad 1 toggles the LEDs |
| `pio run -e test_camera -t upload` | camera (PIO, SCCB, UART0) | `4) PID=0x76 ...`, then a picture in `tools/viewer.py` |
| `pio run -e test_servos -t upload` | servos (UART1) | each joint moves +15° / −15° as printed |

Watch the printed messages with `pio device monitor -b 3000000`.

## ML model

Edge Impulse FOMO (MobileNetV2 0.35), 96×96 grayscale input, labels `finger` and `hand`,
int8. Trained on `ml/dataset/`. About 0.3 s per picture on the RP2350; it runs on the
second core so the servo controller never pauses.
