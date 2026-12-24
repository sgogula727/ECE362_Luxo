# Autonomous Lamp — Project Brief for Claude Code

ECE 36200 team project: a desk lamp (based on the open-source LeLamp design) that follows
the user's **index finger**. An OV7670 camera on the lamp head sees the finger; the
**RP2350 on the Purdue Proton board does all processing** and moves 4 Feetech STS3215
bus servos through a Waveshare bus servo driver.

The laptop is **only** used to upload code and to watch status text / the camera view.
Unplugged, the lamp must still work.

---

## 0. Ground rules (read first)

- `src/` (one file per peripheral, see section 1) + `include/config.h` are the **current working
  implementation**. Treat them as the source of truth. Make small, incremental changes; don't
  rewrite working subsystems.
- **Do not change the pin map** (section 2) without asking me first. Pins were chosen to
  avoid on-board parts and conflicts.
- Build system is the **course PlatformIO setup**, not CMake (section 1). Don't add
  CMakeLists.txt. Build with `pio run`, upload with `pio run -t upload`.
- After any change: it must compile in **both** `ENABLE_SERVOS 0` and `ENABLE_SERVOS 1`.
- Keep the numbered startup diagnostics (`1) ... 6)`) — they're how we debug the hardware.
- Explain changes in plain English; I'm learning embedded systems.
- Course requirement: the **RP2350 must be the only computer** in the control loop. Never
  move detection or control onto the laptop.

---

## 1. Toolchain / project layout

```
project/
├── platformio.ini         # env:proton = the lamp; env:test_* = test programs
├── include/config.h       # ALL pins and settings
├── src/
│   ├── main.c             # start-up, lamp on/off, following state machine, main loop
│   ├── lamp_control.c     # 100 Hz controller (include/lamp_control.h)
│   ├── camera.c     # UART0 + DMA: text + pictures to the laptop
│   ├── uart_servos.c      # UART1: STS3215 servos
│   ├── i2c_touch.c        # software I2C: CAP1203 touch pads
│   ├── i2c_camera_sccb.c  # SCCB (bit-banged): camera registers
│   ├── pio_camera.c       # PIO + DMA capture, XCLK PWM, camera init/watchdog/exposure
│   ├── ov7670.pio         # PIO program (the build generates ov7670.pio.h)
│   ├── pwm_leds.c         # RGB LEDs
│   ├── gpio_io.c          # GP21 button, GP17 TFT signal, GP16 lamp signal
│   ├── ml_finger.c        # model on core 1 (lib/ei_model)
│   └── motion_detect.c    # old motion detector (USE_MOTION 0)
├── lib/ei_model/          # Edge Impulse model + ei_finger.h
├── tests/                 # test_leds/servos/camera/touch.c (pio run -e test_xxx -t upload)
├── tools/                 # viewer.py, capture.py (laptop side, display/collect only)
├── ml/dataset/            # training photos
├── docs/calibration.md    # arm calibration + bring-up
├── lelamp_runtime-main/   # LeLamp PC runtime (calibration only; its .venv is git-ignored)
└── archive/               # old versions (not built)
```

Notes:
- Framework is the **Pico SDK in C**. `.pio` files in `src/` are assembled automatically.
- The course platform **does not include TinyUSB / `stdio_usb`** (link errors:
  `undefined reference to stdio_usb_init`). Do NOT use the Proton's native USB port.
  All PC communication goes through the **debugger's UART bridge** (GP0/GP1).
- `platformio.ini` uses `-O2` (needed for the camera + ML; the ML library also forces -O2).
- Only `src/main.c` may contain `main()`. Test programs live in `tests/` and are built by
  their own environment (`build_src_filter` swaps main.c for the test file).
- New peripheral = new `src/<peripheral>_<device>.c` + header in `include/`, settings in config.h.

---

## 2. Hardware and pin map (Proton RP2350B, 3.3 V logic)

Avoid: **GP21, GP26** (on-board buttons with 10k pull-downs), **GP22–GP25** (on-board LEDs; GP24 is also SWD).
Actual wiring (all pins in `include/config.h`): servo TX **GP24** (UART1), CAP1203 touch on **GP20 SDA / GP22 SCL**
(software I2C, so any pins work), two RGB lamp LEDs (**common cathode**, `COMMON_ANODE 0`, PWM 150 kHz, same color):
LED1 R/G/B = **GP28/GP29/GP27**, long pin on **GP35** (held LOW as ground); LED2 R/G/B = **GP32/GP34/GP33**, long pin on **GP36**.
**GP21** on-board button = following on/off. **GP17** = output to the second RP2350 (TFT board), HIGH while the lamp is on.
GP16 = input from a separate touch board (only with `LAMP_SIGNAL 1`). The TFT is on the other board (no SPI on this one).
Free: GP23, GP25, GP30, GP31, GP37 and up. (GP30/31 share PWM slice 7 with XCLK: never use them for PWM.)
RP2350-E9 erratum: GPIO inputs may need a weak external pull-down.

### Laptop / debugger
| Signal | Proton | Notes |
|---|---|---|
| UART0 TX | GP0 | → debugger RX (crossed) |
| UART0 RX | GP1 | → debugger TX (crossed) |
| SWD | built-in | upload + debug |

Debugger shows up as **COM5** on the laptop (check Device Manager if it changes).
If the viewer shows nothing but uploads work, GP0/GP1 to the debugger are swapped or loose.

### OV7670 camera (18-pin module, no FIFO) — power from **3.3 V only**
| Camera pin | Proton | Notes |
|---|---|---|
| 3V3 / GND | 3.3V / GND | |
| D0–D7 | GP2–GP9 | must be consecutive (PIO `in pins, 8`) |
| PCLK | GP10 | hard-coded in ov7670.pio |
| HREF | GP11 | hard-coded in ov7670.pio |
| VSYNC | GP12 | hard-coded in ov7670.pio |
| RESET | GP13 | active low (1 = run) |
| PWDN | GP14 | active high (0 = run) |
| XCLK | GP15 | PWM clock **into** the camera. Only a GPIO — never tie to power |
| SIOD | GP18 | SCCB data, 4.7k pull-up to 3.3 V |
| SIOC | GP19 | SCCB clock, 4.7k pull-up to 3.3 V |

### Servo driver (Waveshare Bus Servo Adapter (A))
| Driver | Proton | Notes |
|---|---|---|
| UART TX | GP24 (UART1 TX) | Waveshare wiring is **TX→TX, RX→RX** (not crossed) |
| UART RX | not connected | code is write-only for now |
| GND | GND | **must** share ground with the Proton |
| Jumper | position **A** | A = UART control, B = USB (only for FD setup software) |
| DC jack | servo supply | 6–7.4 V, ≥5 A, for 7.4 V STS3215. **Never** connect to the Proton |
| Servo port | servo chain | driver → ID1 → ID2 → ID3 → ID4 (daisy-chained 3-pin cables) |

### Power
- Servo supply → driver DC jack only.
- Proton → its own USB-C (laptop while developing, 5 V phone charger in the finished lamp).
- All grounds common (Proton, driver, camera).

---

## 3. Camera subsystem (implemented — keep working)

**Clock:** XCLK = 25 MHz from PWM on GP15: `clkdiv 1.0, wrap 5, level 3` (150 MHz / 6),
12 mA drive, fast slew. (Datasheet allows 10–48 MHz, 45–55 % duty.) Fallback if wiring is
noisy: 12.5 MHz (`wrap 11, level 6`).

**Power-up order (datasheet):** PWDN=0, RESET=0 → start XCLK → wait 10 ms → RESET=1 →
wait ≥100 ms.

**SCCB (register access):** bit-banged in software, open-drain, 100 kHz.
- Write address **0x42**, read address **0x43** (7-bit 0x21).
- Write = start, 0x42, reg, value, stop. Read = start, 0x42, reg, stop, start, 0x43, read
  byte, send NA (1), stop.
- The 9th bit is "don't care" in SCCB → **never abort on a missing ACK**. Do NOT use the
  RP2350 hardware I2C peripheral for the camera (it aborts on NACK and fails).
- Sanity check: reg 0x0A = **0x76**, 0x0B = **0x73**, 0x1C/0x1D = **0x7F/0xA2**.

**Format:** QQVGA **160×120, YUV422 (Y U Y V)**, 38,400 bytes/frame, ~30 fps at 25 MHz.
Register table is in `cam_regs[]` in main.c (CLKRC 0x11=0x00, COM7=0x00 YUV, scaling regs
0x0C/0x3E/0x70–0x73/0xA2, window 0x17/0x18/0x32/0x19/0x1A/0x03, TSLB 0x3A=0x04,
COM10 0x15=0x20 so PCLK only toggles while HREF is high, COM15 0x40=0xC0 full range).

**Exposure:** fast auto (COM8 0x13=0xE7) for 3 s after startup, then **frozen**
(COM9 0x14 = 0x39) when `LOCK_EXPOSURE 1`. Frozen exposure is required for motion
detection (auto exposure changing brightness looks like motion).

**Capture (PIO + DMA):** `ov7670.pio` is **line-synchronized**: CPU pushes (lines−1) and
(bytes per line−1); PIO waits VSYNC high→low, then for each line waits HREF high, reads
exactly 320 bytes on PCLK rising edges, waits HREF low. Autopush 32 bits, shift right,
clkdiv 1.0. DMA channel A: PIO RX FIFO → `frame[]`, 32-bit, DREQ = PIO RX.
(Line sync fixed an earlier diagonal-shear bug — don't go back to a flat byte count.)

**Grayscale:** `extract_y()` keeps every other byte (Y) → `gray[160*120]`. `Y_OFFSET` flips
byte order if the image looks wrong.

---

## 4. Laptop streaming protocol (implemented — viewer.py depends on it)

- UART0 (GP0) at **3,000,000 baud** (`CAM_BAUD`), must match `viewer.py` `BAUD` and
  `platformio.ini monitor_speed`. If the debugger drops bytes, fall back to 2,000,000.
- Frame packet: `AA 55 AA 55` + **mode byte** + pixels.
  - mode 0 = 160×120, 8-bit gray (19,200 bytes) ← current
  - mode 5 = 160×120, 4-bit gray, 2 px/byte (9,600 bytes)
  - (viewer also knows 1 = color, 2 = 320×240 gray, 3 = 96×96, 4 = width/height in next 2 bytes)
- Sending uses DMA channel B (byte-wide, DREQ_UART0_TX) with **two ping-pong buffers**, so
  sending one frame overlaps capturing the next.
- Status text (numbered lines) is sent as plain ASCII on the same port; viewer prints lines
  that arrive between frames as `[board] ...`.
- Overlays drawn into the streamed image (after detection, on a copy-safe path):
  gray dots = motion, white dots = chosen blob, white cross = fingertip, black dot = center.
- Laptop usage: close the PlatformIO serial monitor, then `python tools/viewer.py COM5`
  (`pip install pyserial numpy opencv-python`). Use the full Python 3.12 install
  (`C:\Users\aanya\AppData\Local\Programs\Python\Python312\python.exe`): the lelamp venv has
  headless OpenCV, which can't open windows.

---

## 5. Servo subsystem

### Hardware facts
- 4 × **Feetech STS3215** (7.4 V version). Positions 0–4095 = one full turn, **2048 = center**.
- Joint IDs (set beforehand with Feetech FD software, driver jumper on B, one servo at a time):

| ID | Joint | Role |
|---|---|---|
| 1 | base_yaw | left/right tracking |
| 2 | base_pitch | reach (optional) |
| 3 | elbow_pitch | reach (optional) |
| 4 | wrist_pitch | up/down tracking (+ compensation) |

LeLamp's wrist_roll servo is **removed** on purpose (rolling doesn't change where the head points).

### Protocol (half-duplex TTL serial, handled by the driver board), UART1 at **1,000,000 baud**
Single write:
```
FF FF | ID | LEN | 0x03 | ADDR | DATA... | CHK
LEN = (data bytes) + 3
CHK = ~(ID + LEN + INSTR + ADDR + DATA...) & 0xFF
```
Sync write (all servos in one packet, so they start together):
```
FF FF | FE | LEN | 0x83 | 0x2A | 2 | ID1 posL posH | ID2 posL posH | ... | CHK
LEN = (2 + 1) * N + 4   (N = number of servos)
```
Registers used: `0x28` torque enable (1 = hold), `0x29` acceleration (0–254, lower = gentler),
`0x2A` goal position (2 bytes, low byte first).

### Init (`servos_init`)
UART1 init 1 Mbaud on GP24 → for each ID: set acceleration (`SERVO_ACC 30`), torque on,
move to home → wait 1.5 s.

### Safety limits (tune on the real arm; must stay inside these)
`YAW 1200–2900`, `WPITCH 1500–2600`, `BPITCH 1500–2600`, `ELBOW 1500–2600`.
Homes all 2048 (set the real resting pose after assembly).

### Possible additions (ask first)
- **Read feedback** (present position 0x38, load, temperature): needs driver RX wired to
  UART1 RX. UART1 RX options conflict with GP21 (button) — check the Proton pinout for a
  free UART1 RX pin, or use a PIO UART.

---

## 6. Old finger detection: motion (src/motion_detect.c, switched off with USE_MOTION 0)

Replaced by the ML model (last section): motion can't see a finger that holds still.

Runs on the RP2350 every frame on `gray[]` (clean copy, before overlays are drawn).

1. **Motion**: average image into a 40×30 grid of 4×4 cells; a cell is "moving" if it
   changed by > `DIFF_THRESH` between frames 1→2 **and** 2→3 (three-frame difference — no
   ghost of where the finger was). If > `GLOBAL_FRAC`% of cells changed → camera/lighting
   moved → ignore frame.
2. **Join**: grow moving cells by 1 cell so finger/hand/arm pieces form one blob; flood fill
   (8-neighbour) → blobs. Reject blobs < `MIN_CELLS` or > `MAX_CELLS` (a whole person).
3. **Pick**: blob near last fingertip (`NEAR_RADIUS`), else largest. While tracking, **only**
   near blobs count until the finger has been missing `REACQUIRE` frames.
4. **Tip**: arm side = blob cells closest to an image edge; fingertip = moving cells farthest
   from the arm side (any pointing direction); keep the same end as last frame; then sharpen
   to the exact pixel using per-pixel change vs `prev_gray` (`TIP_REFINE`).
5. **Filter**: far jumps (> `JUMP_PX`) must repeat `JUMP_CONFIRM` frames; hold the last tip
   `HOLD_FRAMES` when the finger pauses.

Known limits: motion-only — a perfectly still finger fades out; sideways-pointing fingers are
the least accurate; anything else moving near the finger can still confuse it.
Future option (not now): Edge Impulse **FOMO** model, 96×96 grayscale input.

---

## 7. Control loop

**Current:** `src/lamp_control.c`, 100 Hz, called from `control_tick()` in main.c (also while
waiting for pictures): fingertip pixel → 3-D point → joint angles → `servo_write_deg()` → one
sync write. Calibration: `docs/calibration.md`. The step-and-look version below is the old
one (`archive/main_step_controller.c.bak`).

**Step-and-look** (a moving camera makes everything look like motion):
1. Error from image center (80, 60): `ex = x − 80`, `ey = y − 60`, smoothed (`SMOOTH`),
   deadband `DEADBAND` px.
2. One step: `yaw += YAW_DIR · clamp(KP_YAW·ex, ±MAX_STEP)`;
   `tilt += TILT_DIR · clamp(KP_TILT·ey, ±MAX_STEP)`. (~3.5 servo steps ≈ 1 pixel of view.)
3. Optional reach (`ENABLE_REACH`, off): base_pitch/elbow from blob size.
4. **Wrist compensation**: `wrist = WPITCH_HOME + tilt − COMP_BP·(bp−home) − COMP_EL·(el−home)`,
   clamped; tilt stops winding up at the limit.
5. Send all 4 positions in one **sync write**, then skip `SETTLE_FRAMES` frames and reset the
   motion history.
6. No finger for `LOST_LIMIT` frames → step back home `HOME_STEP` at a time.

Tuning order on the real arm: detection only (`ENABLE_SERVOS 0`) → yaw only → fix `YAW_DIR`
→ tilt → fix `TILT_DIR` → set real min/max/home values → KP/DEADBAND/SETTLE_FRAMES.

---

## 8. Bring-up / test checklist

1. Camera only: startup lines must show `PID=0x76 VER=0x73 MID=0x7FA2 ack=1`, then frames in viewer.
2. Detection only (`ENABLE_SERVOS 0`): white cross follows a wiggling finger.
3. Servo driver alone: jumper A, servo power on, one test move of ID 1 from code.
4. Full loop with hand on the servo power switch.

Lessons learned (don't repeat):
- A dead OV7670 module looked like a protocol bug (SCCB read 0xFF, PCLK/VSYNC flat). Check
  VSYNC toggling first; swap modules if flat.
- Polled "PCLK toggles: 0" can be a sampling artifact; VSYNC toggling = camera alive.
- Hardware I2C fails with SCCB (NACK abort) → bit-bang.
- Continuous streaming at too high a baud makes the debugger drop bytes → garbled viewer text.
- stdio CR/LF translation corrupts binary frames → frames are sent with raw UART/DMA writes.

---

## 9. Still to implement (course peripheral objectives)

Status (Dec 3): UART → servos + laptop (done), PIO → camera (done), I2C → **CAP1203** touch
pads on GP20/GP22 (done, `src/i2c_touch.c`; the MPR121 plan below was replaced), PWM → 2 RGB
LEDs (done), SPI → TFT on the second RP2350 (GP17 tells it the lamp is on). The notes below are
the original plan.

Approved objectives: **UART** → servos (done), **PIO** → camera (done),
**I2C** → MPR121 touch sensor, **SPI** → TFT LCD.

- **MPR121 capacitive touch** (I2C, addr 0x5A, 3.3 V): pad/keypad mounted inside the 3D-printed
  base; tap toggles the lamp on/off (state machine OFF ↔ ON/TRACKING; OFF = servos home,
  LEDs off). Use **hardware I2C0** on its own pins (suggestion: GP16 SDA / GP17 SCL — verify on
  the Proton pinout); IRQ pin to a free GPIO with interrupt. Don't share the camera's
  bit-banged SCCB pins.
- **TFT LCD (SPI)**: status display (state, fingertip position, fps). Pick a free SPI
  instance/pins from the Proton pinout (avoid all pins above) — ask me before wiring.
- **4 RGB LEDs** (lamp light behind a diffuser): if WS2812, one data pin via PIO + 74AHCT125
  level shifter to 5 V; if plain RGB, PWM pins. Confirm LED type with me first.
- Optional: simple command reader on UART0 RX (GP1) so I can type commands in the serial
  monitor (e.g. `s` toggle servos, `h` home, `+`/`-` sensitivity).

For each new peripheral: add it behind an `ENABLE_xxx` define, add a numbered startup
diagnostic line, and keep the existing camera + servo behavior unchanged.

---

## ML finger finder (added Dec 1)

- Model: Edge Impulse project 1174094, FOMO MobileNetV2 0.35, 96x96 **grayscale**, Squash resize,
  labels `finger` (small box on the pointing index fingertip) and `hand` (any hand, wrist to tips).
  int8 + EON, exported threshold 0.45. Test set: recall ~0.83, precision ~0.54 (many "extras" are
  duplicate dots / unlabeled hands). Estimated 234 ms per picture on the RP2350, ~154 KB RAM.
- Lives in `lib/ei_model/` (PlatformIO library). `library.json` builds it with **-O2**, CMSIS-NN,
  static tensor arena, `EI_PORTING_RASPBERRY=1`. `ei_finger.h` = C interface:
  `int ml_detect(const uint8_t *gray160x120, ml_det_t *out, int max, uint32_t *time_ms)`
  returns centers in 160x120 pixels. Verified on the host with real camera photos.
- On the board: ~310 ms per picture (measured Dec 2). Needs `TRACKING 1`; it only runs while
  following is on (GP21 button, or `START_FOLLOWING 1`).
- `src/ml_finger.c` (`USE_ML 1`): the model runs on **core 1** (`ML_ON_CORE1`, 16 KB stack) so the 100 Hz
  controller on core 0 never pauses. Core 0 copies a still frame to core 1, picks up the answer
  a few frames later (discarded if the arm moved since that frame). `ml_pick()`: confidence
  >= ML_CONF (0.45, the model's own threshold; was 0.55 until Dec 9); locked -> nearest to the last fingertip within ML_NEAR_PX (finger beats hand);
  otherwise strongest finger, else strongest hand. Lock/unlock counts are in ANSWERS (~4/s):
  LOCK_FRAMES 4, LOCK_RADIUS 24 px, LOCK_GAP 2, UNLOCK_FRAMES 8. SEARCH log line shows why a lock-on restarts (TRACK_LOG).
- Dec 10: the model keeps running while the exposure re-adjusts (light turns red at lock-on: it
  used to be blind ~1 s right after locking). The "last fingertip" for the 80 px check is moved by
  how far the lamp turned since (`lamp_view_shift()` in lamp_control.c). `src/finger_track.c`
  (`USE_TRACKER 1`): each accepted model answer saves a 16x16 patch from the model's own picture;
  every camera frame finds it again (zero-mean SAD, coarse + fine search, radius grows with time)
  and that ~33 ms old position drives the controller. Stops after TRK_MAX_MS without a model answer.
  ml_submit now runs AFTER the tracker (it needs the model's picture, ml_picture()).
- Retraining: replace only `edge-impulse-sdk/`, `model-parameters/`, `tflite-model/` in lib/ei_model.
