# Calibration and bring-up: camera -> lamp_control -> servos

```
OV7670 --PIO/DMA--> Proton: ML model on core 1 (ml_finger.c)
                        |  fingertip pixel
                        v
                    lamp_control.c (100 Hz): pixel -> 3-D point -> joint angles
                        |  servo_write_deg()
                        v
                    UART1 GP24 --1 Mbaud--> Waveshare driver --> servos ID 1-4
Proton UART0 (GP0/GP1) --3 Mbaud--> PC: tools/viewer.py (picture + cross only)
```

| File | What it is |
|---|---|
| `src/lamp_control.c` | control algorithm: pixel -> joint angles, poses, joint limits |
| `include/lamp_control.h` | interface between `main.c` and the controller |
| `lelamp_runtime-main/lelamp/calibrate_tracking.py` | measures the calibration numbers (runs on the PC) |
| `archive/main_step_controller.c.bak` | old step-and-look controller (for comparison) |

The LeLamp runtime (`lelamp_runtime-main/`) is only used on the PC for calibration.
Recording, replay and the voice agent are not needed.

## 1. Calibrate (servo driver plugged into the PC by USB)

Disconnect the Proton's GP24 wire from the driver first, and set the driver's jumper to
USB mode. On Waveshare boards that is usually "B", but check the label on your board.

```powershell
cd lelamp_runtime-main
uv run -m lelamp.scan_motors --port COM4                                    # see IDs 1-4
uv run -m lelamp.calibrate --id lelamp --port COM4 --follower-only           # recommended, once
uv run -m lelamp.calibrate_tracking --port COM4                             # the numbers
```

* `lelamp.calibrate` stores a homing offset in each servo, so that the middle of each joint
  reads 2048 and positions never wrap past 0/4095. It also stores position limits in each servo
  as a hardware safety. Run it **before** `calibrate_tracking`. If you ever run it again,
  run `calibrate_tracking` again too.
* `calibrate_tracking` prints `HOME_DEG`, `SLEEP_DEG` and `lamp_cal`. Paste them into
  `src/lamp_control.c`.

## 2. Measure (ruler)

In `src/lamp_control.c`:

| Define | How |
|---|---|
| `L1` | base-pitch axle -> elbow axle (m) |
| `L2` | elbow axle -> wrist axle (m) |
| `L_HEAD` | wrist axle -> camera lens (m) |
| `H0` | table -> base-pitch axle (m) |
| `CAM_HFOV_DEG` | hold a ruler flat in front of the camera at distance D. Read the width Wv visible edge to edge in the viewer. HFOV = 2*atan(Wv / (2*D)) |
| `FINGER_Z` | how high the fingertip is above the desk when you point (m) |

Open the viewer (`python tools/viewer.py`). In `include/config.h`: if the picture is upside
down, set `CAM_FLIP_Y 1`. `CAM_FLIP_X` must make the picture look the way the ML training
photos look: like a mirror (your left hand on the LEFT of the picture) = `CAM_FLIP_X 0`. Changing
`CAM_FLIP_X` reverses the yaw direction, so
re-check `YAW_DIR` in `include/config.h` afterwards.

## 3. Bring-up

1. `ENABLE_SERVOS 0` in `include/config.h`: upload, run `python tools/viewer.py`, and check the
   cross follows your finger.
2. In `lamp_control.c`, set `LEAN_KB` and `LEAN_KE` to `0.0f` (only yaw and wrist move), then set
   `ENABLE_SERVOS 1`. Plug GP24 and GND into the driver and set its jumper to the UART/MCU
   position (A). Keep a hand on the power switch.
3. At power-up the lamp moves slowly to `SLEEP_DEG`, then to `HOME_DEG`, then waits.
4. If it turns away from the finger, the `sign` of that joint (or `CAM_FLIP_X`/`CAM_FLIP_Y`) is
   wrong.
5. Once yaw and wrist track well, put `LEAN_KB`/`LEAN_KE` back to `0.30f`.

Tuning: `DEADBAND_DEG` (hunting), `AB_ALPHA`/`AB_BETA` (smooth vs. fast), `VMAX`/`AMAX`
(speed) in `lamp_control.c`; `LOCK_FRAMES`, `ML_CONF`, `ML_NEAR_PX` in `include/config.h`.
