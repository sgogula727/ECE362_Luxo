// config.h - every pin and setting of the lamp in one place.
//
// Board: Purdue Proton (RP2350B), 3.3 V logic.
// Avoid: GP21 (on-board button, used below), GP26 (on-board button),
//        GP22-GP25 (on-board LEDs; GP22 is used for touch SCL, GP24 for the servos).
#ifndef CONFIG_H
#define CONFIG_H

// =====================================================================
// MODES
// =====================================================================
#define ENABLE_SERVOS 1       // 0 = only detect + draw (test detection safely first)
                              // the controller still runs, it just doesn't send to the servos
#define TRACKING     1        // 1 = follow the finger. 0 = system test: camera picture +
                              //     center mark only, and when the lamp is on (touch pad 1)
                              //     the base turns left and right by itself
#define COLLECT_MODE 0        // 1 = collect ML training photos with tools/capture.py (overrides TRACKING)
#define START_FOLLOWING 0     // 1 = following starts ON when the lamp turns on, 0 = press GP21
#define USE_ML       1        // 1 = Edge Impulse finger/hand model (lib/ei_model)
#define USE_MOTION   0        // 1 = old motion detector (motion_detect.c). Turned OFF: it never worked
                              //     reliably (can't see a still finger). With USE_ML 0 and
                              //     USE_MOTION 0 nothing is detected, so the lamp never locks on.

// =====================================================================
// PIN MAP
// =====================================================================
// UART0 -> laptop (through the debugger's UART bridge)
#define PIN_PC_TX    0        // -> debugger RX (crossed)
#define PIN_PC_RX    1        // <- debugger TX (crossed)

// OV7670 camera
#define PIN_D0       2        // D0-D7 = GP2-GP9 (consecutive, for PIO)
#define PIN_PCLK     10       // also hard-coded in ov7670.pio
#define PIN_HREF     11
#define PIN_VSYNC    12       // also hard-coded in ov7670.pio
#define PIN_RESET    13       // RESET#: 0 = reset, 1 = normal
#define PIN_PWDN     14       // PWDN:   0 = normal, 1 = power down
#define PIN_XCLK     15       // clock into camera (10-48 MHz, 45-55% duty)
#define PIN_SDA      18       // SIO_D (needs 4.7k pull-up to 3.3V)
#define PIN_SCL      19       // SIO_C (needs 4.7k pull-up to 3.3V)

// GPIO signals
#define PIN_LAMP_SIGNAL 16    // input from a separate touch board (only with LAMP_SIGNAL 1)
#define PIN_TFT_SIGNAL  17    // output to the TFT board: HIGH while the lamp is on
#define PIN_BUTTON   21       // on-board button, 10k pull-down: pressed = 1

// CAP1203 touch sensor (software I2C, so any two free pins work)
#define CAP_SDA_PIN  20
#define CAP_SCL_PIN  22

// UART1 -> Waveshare bus servo driver
#define PIN_SERVO_TX 24       // UART1 TX -> driver UART input. Allowed: 24, 36, 40 (UART) or 22, 38, 42 (UART_AUX)

// RGB lamp LEDs (PWM). LED 2 shows the same color as LED 1.
// GP32-34 = PWM slices 8A/8B/9A, used by nothing else. (Not GP30/31: they share
// PWM slice 7 with the camera XCLK on GP15, and PWM there would break the camera clock.)
#define LED_R_PIN    28       // pins -> resistor -> these GPIOs
#define LED_G_PIN    29
#define LED_B_PIN    27
#define LED2_R_PIN   32
#define LED2_G_PIN   34
#define LED2_B_PIN   33
// Long (common) pin of each LED on a GPIO held LOW = acts as GND (only when COMMON_ANODE 0).
// A GPIO can only sink ~12 mA, so a real GND pin is better if one is free. -1 = not used.
#define LED_GND_PIN  35       // LED 1 long pin
#define LED2_GND_PIN 36       // LED 2 long pin

// =====================================================================
// LAPTOP LINK (UART0)
// =====================================================================
#define CAM_BAUD   3000000    // must match tools/viewer.py, tools/capture.py and platformio.ini
// Full 160x120 picture is always sent (no crop, no shrink).
//   At 3 Mbaud (if the debugger keeps up):
//   PIXEL_BITS 8 -> 19.2 KB/frame, ~15 fps     (256 shades, full quality)  <- current
//   PIXEL_BITS 4 ->  9.6 KB/frame, ~30 fps     (16 shades of gray)
//   If 3 Mbaud drops data, go back to 2000000 (8-bit ~10 fps)
#define PIXEL_BITS 8

// =====================================================================
// CAMERA
// =====================================================================
#define W 160                 // picture size (QQVGA)
#define H 120
#define BRIGHTNESS 0x20       // 0x00 = normal, 0x10-0x40 = brighter (bit 7 set = darker)
#define LOCK_EXPOSURE 1       // 1 = fast auto-adjust for 3 s at startup, then freeze brightness
                              // 0 = after 3 s, keep auto-adjusting slowly and smoothly
#define Y_OFFSET   0          // byte order fix: 0 = YUYV; set 1 if image looks wrong
#define CAM_FLIP_X   0        // 0 = picture like a mirror/selfie (your left hand on the LEFT).
                              //   MUST match the ML training photos, which were taken this way
                              //   (as you see it, not as the camera sees it). Was 1 (Dec 3 - 9):
                              //   the model got mirrored pictures and found fingers less often.
                              //   Changing this reverses YAW_DIR below.
#define CAM_FLIP_Y   1        // 1 if the camera is mounted upside down
#define RELEARN_MS   1000     // after the light changes: auto exposure this long, then freeze
// XCLK = 150 MHz / (XCLK_WRAP + 1), 50% duty
//   XCLK_WRAP 5  -> 25 MHz   (~15 fps max)
//   XCLK_WRAP 11 -> 12.5 MHz (~7.5 fps max, much more tolerant of long jumper wires)
#define XCLK_WRAP 5

// =====================================================================
// SERVOS (STS3215 via Waveshare bus servo driver, UART1)
// =====================================================================
#define SERVO_UART   uart1
#define SERVO_BAUD   1000000  // STS3215 default
#define ID_YAW       1        // base_yaw
#define ID_BPITCH    2        // base_pitch   (reach)
#define ID_ELBOW     3        // elbow_pitch  (reach)
#define ID_WPITCH    4        // wrist_pitch
// Positions: 0-4095 = one full turn, 2048 = middle (after lelamp calibrate).
// Angles, joint limits, home and sleep poses are in lamp_control.c.
#define STEPS_PER_DEG (4096.0f / 360.0f)
#define STARTUP_SPEED 300     // steps/s for the first (slow) move to the sleep pose
#define STARTUP_MS    4000    // time allowed for that move
#define SERVO_ACC_START 20    // servo acceleration during the startup move (0 = max)
// SERVO_ACC_TRACK (acceleration after startup) is in LAMP CONTROLLER TUNING below

// System test (TRACKING 0): the base swings left and right
#define SWEEP_DEG    30.0f    // how far left/right the base turns (deg)
#define SWEEP_MS     4000     // time for one full left-right-left swing

// =====================================================================
// TOUCH, LAMP LIGHT, ON/OFF SIGNALS
// =====================================================================
// LAMP_SIGNAL 1: the touch pads are on a SECOND board (archive/touch_board_main.c).
//   Its GP33 = HIGH while the lamp is on -> wire -> our PIN_LAMP_SIGNAL (+ shared GND).
//   HIGH -> lamp on (arm wakes), LOW -> lamp off (arm sleeps). Our own CAP1203 code is off.
#define LAMP_SIGNAL     0
#define TOUCH_ENABLE (!LAMP_SIGNAL)   // CAP1203 on this board only when there's no touch board
// TFT_SIGNAL 1: tell the OTHER RP2350 (the one with the TFT display) that the lamp is on.
//   PIN_TFT_SIGNAL = HIGH (3.3 V) while the lamp is on (touch pad 1), LOW while off.
//   Wire: our PIN_TFT_SIGNAL -> an input pin on the TFT board, plus GND to GND.
#define TFT_SIGNAL      1

#define CAP_ADDR     0x28     // CAP1203 I2C address
#define CAP_HALF_US  5        // 5 us half-period -> ~100 kHz
#define TOUCH_POLL_MS 20
#define BUTTON_DEBOUNCE_MS 250

#define LED_PWM_WRAP 999
#define COMMON_ANODE 0        // 1 = long pin on 3.3V (GPIO LOW = on), 0 = long pin on GND
#define R_SCALE      100      // white balance 0-100: lower R if pink, lower B if blue
#define G_SCALE      100
#define B_SCALE      100
#define BRIGHT_START 50       // % at power-up
#define BRIGHT_STEP  10
// light color per state: R, G, B in % (then scaled by brightness and R/G/B_SCALE)
#define COLOR_FOLLOW_OFF 100, 100, 100   // white: normal lamp
#define COLOR_SEARCH      50, 100,  50   // pale green: waiting for a finger. Was pure green
                                         //   (0,100,0): skin reflects little green, so the finger
                                         //   looked dark right when it has to be found to lock on
#define COLOR_LOCKED     100,   0,   0   // red: following

// =====================================================================
// FINGER FINDING + FOLLOWING
// =====================================================================
#define SMOOTH       0.5f     // 0..1: higher = follows faster, lower = smoother
                              //   (only for the near-search / jump filter; the controller
                              //    gets the raw fingertip and filters it itself)
#define JUMP_CONFIRM 2        // a far jump must repeat this many answers in a row before we believe it
#define HOLD_FRAMES  8        // keep the last fingertip this many frames when the finger pauses
#if USE_ML
// The model answers ~3-4 times a second (not every frame), so these count ANSWERS
#define LOCK_FRAMES  4        // finger found in the same spot in this many answers (~1 s) -> lock on
#define LOCK_RADIUS  24       // px: "same spot". Was 16: the model's dot jumps ~13 px (its grid)
                              //   even for a still finger, so 16 kept restarting the count
#define LOCK_GAP     2        // missed answers allowed while locking (was 1)
#define UNLOCK_FRAMES 8       // answers in a row without the finger (~2 s) while locked -> SEARCH
#define ML_CONF      0.55f    // ignore answers less sure than this. = the model's own exported
                              //   threshold. Was 0.55: threw away real but weaker fingers
#define ML_NEAR_PX   80       // locked: prefer answers this close (px) to the last fingertip.
                              //   Was 45: a moving hand (+ the lamp turning) landed farther
                              //   than that, counted as "missing", and the lamp unlocked
#define ML_CONF_FAR  0.70f    // locked, nothing near: still accept an answer this sure anywhere
                              //   (your hand moved fast). Lower = sticks better, but may jump
                              //   to someone else's hand
#define ML_REACQUIRE 2        // ...and search the whole picture after this many missed answers
// Between model answers: follow the fingertip on EVERY camera frame (finger_track.c).
// The model's answer saves a small picture patch around the finger; each new frame finds
// that patch again near where it was (~30 positions/s instead of ~4, only ~33 ms old).
#define USE_TRACKER  1        // 0 = only the model's answers move the lamp
#define TRK_PATCH_HALF 8      // patch = 16 x 16 px around the fingertip
#define TRK_PX_PER_S 60       // how fast the finger may move in the picture (px/s): the search grows with time
#define TRK_SEARCH_MAX 24     // px: biggest search radius
#define TRK_MAX_DIFF 20       // best match still differs more than this (avg, 0-255 per pixel) -> lost
#define TRK_MIN_CONTRAST 6    // patch needs this much detail (avg, 0-255), else it's a blank spot: don't track
#define TRK_MAX_MS   1000     // no model answer confirming the finger this long -> stop tracking
#define TRACK_LOG    1        // 1 = print one line per model answer while LOCKED (for tuning)
#define JUMP_PX      60       // answers are ~0.3 s apart, so a real hand moves farther between them
#define ML_ON_CORE1  1        // 1 = model runs on the 2nd core (servo control never pauses)
                              // 0 = runs on this core (simpler, but servos pause ~1/4 s per answer)
#else
#define LOCK_FRAMES  12       // finger seen in the same spot this many frames (~1 s) -> lock on
#define LOCK_RADIUS  12       // px: how far the finger may wander and still count as "same spot"
#define LOCK_GAP     3        // missed frames allowed while locking
#define UNLOCK_FRAMES 30      // finger missing this many still frames (~2 s) while locked -> SEARCH
#define JUMP_PX      30       // a detection this far (px) from the last fingertip is a "jump"
#endif

// Old motion detector (USE_MOTION 1 only)
#define ARM_STILL_MS 60       // arm must be still this long before a frame is used for detection
#define CELL         4        // image split into 4x4-pixel cells -> 40 x 30 grid
#define GW           (W / CELL)
#define GH           (H / CELL)
#define DIFF_THRESH  15       // cell brightness change (0-255) that counts as motion
#define MIN_CELLS    2        // smallest moving blob that counts (2 cells = a finger)
#define GLOBAL_FRAC  35       // % of cells changing at once = camera/lighting moved -> ignore that frame
#define NEAR_RADIUS  10       // cells (40 px): prefer the blob near the last hand position
#define TRACK_TIP    1        // 1 = fingertip (farthest from where the arm enters), 0 = blob center
#define MAX_CELLS    200      // moving blobs bigger than this (a person walking by) are ignored
#define TIP_REFINE   1        // 1 = sharpen the fingertip to the exact pixel (not just the 4x4 cell)
#define PIX_THRESH   20       // per-pixel change that counts as finger motion when sharpening
#define REACQUIRE    10       // while we have the finger, ONLY look near it (frames)
#define SHOW_MOTION  1        // laptop view: gray dots = motion, white dots = chosen blob

// =====================================================================
// LAMP CONTROLLER TUNING (src/lamp_control.c)
// =====================================================================
// Every number you tune while the lamp follows a finger is here. Geometry and servo
// calibration (HOME/SLEEP poses, lamp_cal offsets/signs) stay in lamp_control.c.
// Joint order in the {..} lists: { yaw, base pitch, elbow, wrist }. Angles = "model degrees"
// (see lamp_control.h): yaw + = turn left, pitch + = up. head pitch = base + elbow + wrist.
//
// Path of one finger answer:
//   pixel -> One Euro filter -> error from the picture center -> deadband -> new target
//   (only when a NEW camera answer arrives) -> 100 Hz: spring smoothing per joint -> sync write
// WHICH CONTROLLER (pick one):
//   CTRL_SIMPLE 1                 -> simple: pixel error from the center -> yaw + wrist, nothing else
//   CTRL_SIMPLE 0, CTRL_SPRING 1  -> One Euro filter + deadband + posture + springs (below)
//   CTRL_SIMPLE 0, CTRL_SPRING 0  -> the old controller (SIMPLE_YAW in lamp_control.c, yaw only)
#define CTRL_SIMPLE      1
#define CTRL_SPRING      1        // only used when CTRL_SIMPLE is 0

// CTRL_SIMPLE settings. Each NEW answer: target = where the joint WAS when that picture was
// taken - GAIN * error. Yaw = left/right, SIMPLE_TILT_SERVO = up/down, the rest stay at HOME.
// Also uses YAW_DIR/TILT_DIR, CTRL_TILT, CTRL_LIM_MIN/MAX, SERVO_ACC_TRACK.
#define SIMPLE_GAIN        0.5f   // fraction of the error fixed per answer. Overshoots -> lower
#define SIMPLE_DEADBAND_PX 12.0f  // finger this close to the center (px, ~4 px per deg): don't move.
                                  //   The model's answers jump ~13 px even for a still finger
#define SIMPLE_MAX_STEP_DEG 8.0f  // one answer moves a joint at most this far (deg)
#define SIMPLE_TILT_SERVO  3      // which servo does up/down: 4 = wrist pitch, 3 = elbow pitch.
                                  //   The other one holds HOME. Elbow range = CTRL_LIM_MIN/MAX
                                  //   (elbow -51..-16, HOME -35.0): widen there if it stops early
#define SIMPLE_GLIDE       0.05f  // every 10 ms the joint moves this fraction of the way to its
                                  //   target. Higher = snappier, lower = smoother (0.05 ~ 0.2 s)
#define CTRL_TILT        1        // 1 = follow up/down too. 0 = yaw only, arm holds HOME (test this first)
                                  //   (used by CTRL_SIMPLE and CTRL_SPRING)
#define CTRL_POSTURE     1        // 1 = base pitch + elbow slowly move so the wrist stays near
                                  //     CTRL_WRIST_CENTER_DEG. 0 = they stay at HOME (wrist does all tilt)

// Directions. YAW_DIR +1 was checked on the lamp (Dec 3). TILT_DIR +1 is what the math says for an
// upright picture in the viewer (CAM_FLIP_Y correct). If the head tilts AWAY from the finger: -1.
#define YAW_DIR          (-1)     // was +1 with CAM_FLIP_X 1; CAM_FLIP_X 0 mirrors x -> flipped
#define TILT_DIR         (+1)

// 1) One Euro filter on the finger pixel (x and y separately). Units: Hz and pixels.
//    The model answers only ~3-4 times a second, so these are low numbers.
#define CTRL_EURO_MINCUTOFF 0.8f  // Hz. Lower = steadier when the finger is still (but more lag)
#define CTRL_EURO_BETA      0.02f // how fast the filter opens up when the finger moves fast.
                                  //   Higher = less lag on fast moves (but more jitter)
#define CTRL_EURO_DCUTOFF   1.0f  // Hz, smoothing of the speed estimate. Usually leave at 1.0
#define CTRL_EURO_RESET_MS  1000  // no answer for this long -> filter starts fresh
#define CTRL_PREDICT        0.0f  // 0..1: aim ahead of a moving finger by this much of the
                                  //   answer's delay (~0.3 s). 0 = off. Try 0.5 once it's stable

// 2) Target update (once per NEW answer) + deadband with hysteresis
#define CTRL_KP_YAW      0.8f     // fraction of the left/right error removed per answer (0..1)
#define CTRL_KP_TILT     0.6f     // fraction of the up/down error removed per answer (0..1)
#define CTRL_MAX_STEP_DEG 15.0f   // one answer moves a target at most this far (deg)
#define CTRL_DB_IN_PX    5.0f     // finger this close to the center (px, ~4 px per deg) -> SETTLED:
                                  //   targets stop changing
#define CTRL_DB_OUT_PX   LOCK_RADIUS // SETTLED -> follow again only when the finger leaves the same
                                  //   "same spot" circle the lock-on uses (16 px ~ 4 deg)...
                                  //   ...or when the finger is HELD still off-center (inside that
                                  //   circle) for LOCK_FRAMES answers (~1 s, like lock-on): re-center

// 3) Tilt split: the wrist does the fast aiming; base pitch + elbow slowly take over so the
//    wrist drifts back to CTRL_WRIST_CENTER_DEG (keeps it away from its end stops)
// HOME_TABLE picks the pose the lamp starts in / returns to (HOME_DEG in lamp_control.c):
//   1 = the measured calibrate_tracking HOME {-2.4, 91.1, -67.6} with elbow -85 + wrist -12: head ~59 deg lower,
//       camera looks DOWN at the table. Head hangs further forward -> more load on base servo ID 2.
//   0 = the Dec 9 "steadier" HOME {-2.4, 100.0, -35.0, -12.0}: camera looks up (toward the ceiling).
#define HOME_TABLE       1
#if HOME_TABLE
#define CTRL_WRIST_CENTER_DEG -12.0f // where the wrist likes to be (= HOME wrist, its limit is -12.2)
#else
#define CTRL_WRIST_CENTER_DEG -12.0f // where the wrist likes to be (HOME wrist = -12.0; its limit is -12.2)
#endif
#define CTRL_POSTURE_DB_DEG   5.0f  // wrist within this of its center: base/elbow stay put
#define CTRL_POSTURE_TAU_S    3.0f  // seconds for base/elbow to take over most of the wrist offset
#define CTRL_POSTURE_VMAX     8.0f  // base+elbow posture speed limit (deg/s). Slow on purpose
#define CTRL_BASE_SHARE       0.4f  // part of the posture change done by the base (rest: elbow)

// 4) Smoothing: a critically damped spring per joint (moves to the target as fast as possible
//    without overshooting). Smooth time = seconds to cover ~90% of a jump in the target.
#define CTRL_SMOOTH_S    { 0.35f, 1.00f, 1.00f, 0.25f }
#define CTRL_VMAX_DPS    { 45.0f, 20.0f, 20.0f, 120.0f }   // speed limit per joint (deg/s)
#define SERVO_ACC_TRACK  50       // STS3215 register 41 (0x29) acceleration while running, 1-254.
                                  //   Unit = 100 steps/s^2 ~ 8.8 deg/s^2: 50 ~ 440 deg/s^2.
                                  //   Lower = softer starts/stops (more lag). 0 = no ramp (max)

// 5) Joint limits while following (model deg). Also clamped to the calibrated limits in
//    lamp_cal (lamp_control.c), so these can only make the range SMALLER.
//    HOME = { -2.4, 100.0, -35.0, -12.0 } (Dec 9 calibration, base leaned back + elbow folded up).
//    Same room around HOME as on control-upgrade (elbow -16/+19, wrist -79/+53), but the base
//    may only go 15 deg FORWARD and 5 deg BACK: 111 overloaded the base servo (ID 2).
//    lamp_cal narrows the base to >= 83.7 and the wrist to -12.2..42.9.
#if HOME_TABLE                    // same elbow room around the table HOME (-85: -16/+19)
#define CTRL_LIM_MIN     { -80.0f,  85.0f, -101.0f, -91.0f }
#define CTRL_LIM_MAX     {  80.0f, 105.0f, -66.0f,  41.0f }
#else
#define CTRL_LIM_MIN     { -80.0f,  85.0f, -51.0f, -91.0f }
#define CTRL_LIM_MAX     {  80.0f, 105.0f, -16.0f,  41.0f }
#endif
#define CTRL_TILT_RANGE_DEG 50.0f // head pitch may move at most this far up/down from HOME

#endif
