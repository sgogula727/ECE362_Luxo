// main.c - Autonomous finger-following lamp (Purdue Proton, RP2350B)
//
// The RP2350 does everything: it captures camera pictures, finds the fingertip with an
// ML model, and moves 4 servos so the lamp head follows the finger. The laptop is only
// used to upload code and to watch the camera view (tools/viewer.py).
//
// Peripherals (one file each):
//   camera.c           UART0 + DMA : status text + camera pictures -> laptop
//   uart_servos.c      UART1       : 4 STS3215 bus servos
//   i2c_touch.c        I2C         : CAP1203 touch pads (lamp on/off, brightness)
//   i2c_camera_sccb.c  I2C (SCCB)  : camera register settings
//   pio_camera.c       PIO + DMA   : OV7670 picture capture (+ PWM camera clock)
//   pwm_leds.c         PWM         : 2 RGB lamp LEDs
//   gpio_io.c          GPIO        : on-board button, signal to the TFT board
// Processing:
//   ml_finger.c        Edge Impulse finger/hand model, on the 2nd core
//   lamp_control.c     100 Hz controller: fingertip pixel -> joint angles
//
// LAMP + FOLLOWING (TRACKING 1):
//   Touch pad 1      : lamp on/off (light + wake/sleep), pads 2/3 brightness.
//   GP21 button      : following on/off while the lamp is on.
//   following OFF    : white light, no tracking.
//   SEARCH           : green light, lamp waits for a finger.
//   LOCKED           : red light, lamp follows the finger.
//   SEARCH -> LOCKED : finger stays in the same small spot for ~1 s.
//   LOCKED -> SEARCH : finger not seen for ~2 s.
//   Every time the light changes, exposure re-adjusts for ~1 s, then freezes again.
//
// TRACKING 0    : system test: picture + center mark, and the base swings left/right.
// COLLECT_MODE 1: photos for ML training (tools/capture.py). Clean picture, no
//                 tracking, the lamp turns on by itself, light color set from the laptop.
// All settings and pins: include/config.h. Tests: tests/.

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "config.h"
#include "lamp_control.h"
#include "camera.h"
#include "uart_servos.h"
#include "i2c_touch.h"
#include "pio_camera.h"
#include "pwm_leds.h"
#include "gpio_io.h"
#include "ml_finger.h"
#include "finger_track.h"
#include "motion_detect.h"

static uint8_t gray[W * H];                  // 160x120 grayscale picture
__attribute__((unused)) static char msg[96];   // (only used with USE_ML)

// ---- Lamp state ----
enum { FOLLOW_OFF, FOLLOW_SEARCH, FOLLOW_LOCKED };
static bool lamp_on = false;
static int  brightness = BRIGHT_START;
static int  follow = FOLLOW_OFF;
static bool track_reset = false;             // main loop: forget the finger
static bool touch_ok = false;
static uint32_t next_ctrl_ms = 0, next_touch_ms = 0;
__attribute__((unused)) static int collect_r = 0, collect_g = 100, collect_b = 0;   // COLLECT_MODE color

// Show the right light for the current lamp/following state
static void light_update(void) {
    bool changed;
    if (!lamp_on) changed = led_rgb(0, 0, 0, 0);
#if COLLECT_MODE
    else changed = led_rgb(brightness, collect_r, collect_g, collect_b);
#elif !TRACKING
    else changed = led_rgb(brightness, COLOR_FOLLOW_OFF);       // system test: always white
#else
    else if (follow == FOLLOW_SEARCH) changed = led_rgb(brightness, COLOR_SEARCH);
    else if (follow == FOLLOW_LOCKED) changed = led_rgb(brightness, COLOR_LOCKED);
    else                              changed = led_rgb(brightness, COLOR_FOLLOW_OFF);
#endif
    // Light changed -> picture brightness changes -> let auto exposure run again briefly
    if (changed) camera_relearn_exposure();
}

static void lamp_set_on(bool on) {
    lamp_on = on;
    tft_signal_set(on);                              // tell the TFT board
    follow = (on && START_FOLLOWING) ? FOLLOW_SEARCH : FOLLOW_OFF;
    track_reset = true;
    light_update();
    if (on) lamp_wake();                             // sleep -> home -> look for a finger
    else    lamp_sleep();                            // back to the sleep pose
    say(on ? "Lamp ON (waking)\r\n" : "Lamp OFF (sleeping)\r\n");
}

// Touch pads: pad 1 on/off, pad 2 brighter, pad 3 dimmer (light only)
__attribute__((unused)) static void handle_touch(int pressed) {
    if (pressed & PAD1) lamp_set_on(!lamp_on);
    if (lamp_on && (pressed & PAD2)) {
        brightness = brightness + BRIGHT_STEP > 100 ? 100 : brightness + BRIGHT_STEP;
        light_update();
    }
    if (lamp_on && (pressed & PAD3)) {
        brightness = brightness - BRIGHT_STEP < 10 ? 10 : brightness - BRIGHT_STEP;
        light_update();
    }
}

// Run from every wait loop: 100 Hz controller (catches up if a frame took long),
// touch pads every 20 ms.
static void control_tick(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if ((int32_t)(now - next_ctrl_ms) > 200) next_ctrl_ms = now;   // don't replay a long stall
#if !TRACKING && !COLLECT_MODE
    // System test: once awake and at home, swing the base yaw left and right
    static uint32_t sweep_t0 = 0;
    if (lamp_on && lamp_state() == LAMP_SEARCH) {
        if (!sweep_t0) sweep_t0 = now ? now : 1;
        float ph = (float)((now - sweep_t0) % SWEEP_MS) / SWEEP_MS;
        lamp_test_offset(J_YAW, SWEEP_DEG * sinf(6.2831853f * ph));
    } else {
        sweep_t0 = 0;
        lamp_test_offset(J_YAW, 0.0f);        // off / waking / sleeping: no swing
    }
#endif
    while ((int32_t)(now - next_ctrl_ms) >= 0) {
        lamp_control_step(next_ctrl_ms);
        servos_send(next_ctrl_ms);
        next_ctrl_ms += 10;
    }
    if ((int32_t)(now - next_touch_ms) >= 0) {   // touch pads / on-off signal every 20 ms
        next_touch_ms = now + TOUCH_POLL_MS;
#if LAMP_SIGNAL
#if !COLLECT_MODE                                // collect mode keeps the lamp on by itself
        int s = lamp_signal_poll();
        if (s >= 0 && s != lamp_on) lamp_set_on(s);
#endif
#else
        if (touch_ok) handle_touch(touch_poll());
#endif
    }
}

// Controller starts at the SLEEP pose; move the arm there slowly
static void arm_start(void) {
    lamp_init();
    lamp_control_step(to_ms_since_boot(get_absolute_time()));   // -> servo command = sleep pose
    servos_init();
    next_ctrl_ms = to_ms_since_boot(get_absolute_time());
    // stays in the SLEEP pose: lamp_set_on(true) (touch pad 1) wakes it
}

// After arm_start: wait for pad 1, or turn on straight away if there are no touch pads
static void lamp_start(void) {
#if LAMP_SIGNAL
    say("Lamp asleep. Touch pad 1 on the touch board to turn it on (signal on GP16).\r\n");
#else
    if (touch_ok) say("Lamp asleep. Touch pad 1 to turn it on.\r\n");
    else          lamp_set_on(true);
#endif
}

// Draw a cross (for the laptop view)
__attribute__((unused)) static void draw_cross(uint8_t *g, int cx, int cy, int size, uint8_t v) {
    for (int d = -size; d <= size; d++) {
        int x = cx + d, y = cy + d;
        if (x >= 0 && x < W && cy >= 0 && cy < H) g[cy * W + x] = v;
        if (y >= 0 && y < H && cx >= 0 && cx < W) g[y * W + cx] = v;
    }
}

int main(void) {
    pc_link_init();
    pc_link_set_idle(control_tick);                // keep the servos running while sending
    sleep_ms(500);
    say("\r\nProton OV7670 test starting\r\n");

    tft_signal_init();                             // GP17 LOW until the lamp turns on
    leds_init();                                   // LEDs off first
    touch_ok = touch_init();                       // then the touch pads
    button_init();                                 // GP21: following on/off
    lamp_signal_init();                            // GP16: on/off from a touch board

    if (!camera_init()) {
        // No camera: the lamp still turns on/off and wakes/sleeps from the pads
        arm_start();
        lamp_start();
        for (;;) control_tick();
    }
#if USE_ML && TRACKING && !COLLECT_MODE
    ml_start();                                    // model on the 2nd core
#endif
    camera_capture_init();                         // PIO program + capture DMA
    pc_link_frame_init();                          // DMA for sending pictures

    arm_start();
#if ENABLE_SERVOS
    say("7) Servos on\r\n");
#else
    say("7) ENABLE_SERVOS = 0: controller runs, servos not driven\r\n");
#endif
#if CTRL_SIMPLE
    say(!CTRL_TILT ? "   Controller: SIMPLE, yaw only (ID 1)\r\n"
        : SIMPLE_TILT_SERVO == 3 ? "   Controller: SIMPLE, yaw (ID 1) + elbow (ID 3)\r\n"
                                 : "   Controller: SIMPLE, yaw (ID 1) + wrist (ID 4)\r\n");
#elif CTRL_SPRING
    say(CTRL_TILT ? (CTRL_POSTURE ? "   Controller: One Euro + spring, yaw + tilt + posture\r\n"
                                  : "   Controller: One Euro + spring, yaw + tilt (wrist only)\r\n")
                  : "   Controller: One Euro + spring, yaw only\r\n");
#else
    say("   Controller: old (CTRL_SPRING 0)\r\n");
#endif
    lamp_start();
#if COLLECT_MODE
    if (!lamp_on) lamp_set_on(true);               // light on for photos, no touch needed
    say("6) COLLECT MODE: run tools/capture.py (r/g/w/o = light color)\r\n");
#elif TRACKING
    say("6) Tracking: GP21 = following on/off, hold finger still ~1 s to lock\r\n");
#else
    say("6) Capturing frames (system test)\r\n");
#endif
    sleep_ms(20);

    // Detection state
    float sx = W / 2, sy = H / 2;                 // smoothed fingertip (for near-search only)
    uint32_t s_ms = 0;                            // ...in the picture taken at this time
    bool have_last = false;                       // do we know where the finger was?
    bool was_moving = false;
    int jump_n = 0, hold = HOLD_FRAMES;           // jump confirmation, pause hold
    int miss = 1000;                              // frames since the finger was last seen
    float jump_x = 0, jump_y = 0;
    int lock_n = 0, lock_gap = 0;                 // lock-on progress
    float ax = 0, ay = 0;                         // spot where the lock-on started

    uint32_t next_cam_check = 0;
    int bad_frames = 0;
    for (;;) {
        // 0) Once a second: make sure the camera still has our settings
        uint32_t now0 = to_ms_since_boot(get_absolute_time());
        if ((int32_t)(now0 - next_cam_check) >= 0) {
            next_cam_check = now0 + 1000;
            camera_check(now0);
        }
        // Light changed / camera reloaded a moment ago: freeze exposure once it has settled
        if (camera_freeze_if_due(now0))
            motion_reset();                         // the brightness change is not motion

        // 1) Capture one frame (meanwhile, the last one may still be sending)
        uint32_t frame_start_ms = now0;
        if (!camera_capture(gray, control_tick)) { // runs the 100 Hz controller while waiting
            if (++bad_frames % 4 == 1)
                say("No frame in 500 ms: PCLK (GP10) / HREF (GP11) / VSYNC (GP12) wire loose?\r\n");
            next_cam_check = 0;                     // check the camera right away
            continue;
        }
        bad_frames = 0;
        uint32_t frame_ms = to_ms_since_boot(get_absolute_time());

#if COLLECT_MODE
        // Photos for ML training: clean picture, nothing drawn. Light color from capture.py
        (void)frame_start_ms; (void)frame_ms;
        (void)sx; (void)sy; (void)have_last; (void)was_moving;
        (void)jump_n; (void)hold; (void)miss; (void)jump_x; (void)jump_y;
        (void)lock_n; (void)lock_gap; (void)ax; (void)ay;
        int c;
        while ((c = pc_link_getc()) >= 0) {
            if      (c == 'r') { collect_r = 100; collect_g = 0;   collect_b = 0;   }
            else if (c == 'g') { collect_r = 0;   collect_g = 100; collect_b = 0;   }
            else if (c == 'b') { collect_r = 0;   collect_g = 0;   collect_b = 100; }
            else if (c == 'w') { collect_r = 100; collect_g = 100; collect_b = 100; }
            else if (c == 'o') { collect_r = 0;   collect_g = 0;   collect_b = 0;   }
            else continue;
            light_update();
        }
        control_tick();
#elif !TRACKING
        // System test: no finger detection, just the picture and a center mark
        (void)frame_start_ms; (void)frame_ms;
        (void)sx; (void)sy; (void)have_last; (void)was_moving;
        (void)jump_n; (void)hold; (void)miss; (void)jump_x; (void)jump_y;
        (void)lock_n; (void)lock_gap; (void)ax; (void)ay;
        control_tick();
        draw_cross(gray, W / 2, H / 2, 8, 255);       // white cross = image center
        draw_cross(gray, W / 2, H / 2, 2, 0);
#else
        // GP21: following on/off (only while the lamp is on)
        if (button_pressed()) {
            if (lamp_on) {
                follow = (follow == FOLLOW_OFF) ? FOLLOW_SEARCH : FOLLOW_OFF;
                track_reset = true;
                light_update();
                say_safe(follow == FOLLOW_OFF ? "Button: following OFF\r\n"
                                              : "Button: following ON - hold finger still to lock\r\n");
            }
        }
        if (track_reset) {                            // lamp/following switched: forget the finger
            track_reset = false;
            have_last = false; lock_n = 0; lock_gap = 0;
            miss = 1000; hold = HOLD_FRAMES; jump_n = 0;
            motion_reset();
#if USE_ML
            ml_forget();
#endif
        }

        // Motion detector only: while the arm moves, the whole picture "moves", so it
        // must wait until the arm is still. The ML model looks at one frame at a time,
        // so it keeps detecting while the lamp follows (no stop-and-look).
#if USE_MOTION
        bool moving = (int32_t)(servos_moved_ms() + ARM_STILL_MS - frame_start_ms) > 0;
#else
        bool moving = false;
        (void)frame_start_ms;                         // (used by the ML path below)
#endif
        bool relearning = camera_relearning();        // exposure re-adjusting after a light change
        // The ML model keeps looking while the exposure re-adjusts (e.g. right after the light
        // turns red at lock-on): it judges one picture at a time, and pausing it left the lamp
        // blind for ~1 s exactly when it had just locked on. Only the motion detector pauses
        // (a brightness change looks like motion to it).
        bool looking = lamp_on && follow != FOLLOW_OFF && (USE_ML || !relearning);

        int hx = 0, hy = 0, size = 0;
        float best_f = 0.0f, best_h = 0.0f;           // strongest finger / hand dot this answer (for the log)
        (void)best_f; (void)best_h;
        bool found = false;
        bool ml_give = false;                         // give this frame to the model (after the tracker
                                                      //   has used the model's last picture)
        bool send_model = false;                      // a model answer to hand to the controller
        vision_meas_t mm = { 0 };
        float rx = sx, ry = sy;                       // last fingertip, moved along with the lamp's turn
        bool have_result = false;                     // did the finder give an answer this frame?
        uint32_t meas_ms = frame_ms;                  // when the picture behind that answer was taken
        if (moving || !looking) {
            motion_reset();                           // old frames show a different view
#if USE_MOTION
            motion_forget_frame();
#endif
            if (moving) { was_moving = true; hold = HOLD_FRAMES; }
        } else {
            if (was_moving) {
                // arm just stopped: it was aiming at the finger, so expect it near the center
                was_moving = false;
                sx = W / 2; sy = H / 2;
                hold = HOLD_FRAMES;
            }
#if USE_ML
            // Collect a finished answer (for an earlier picture), then give core 1 this one
            static ml_det_t dets[ML_MAX_DETS];
            uint32_t meas_start = 0;
            int nd = ml_take(dets, &meas_start, &meas_ms);
            ml_give = true;                           // ml_submit below, once the tracker is done
            if (nd >= 0) {
                have_result = true;
                for (int i = 0; i < nd; i++) {        // strongest dot of each kind, for the log
                    if (dets[i].label == ML_FINGER) { if (dets[i].conf > best_f) best_f = dets[i].conf; }
                    else                            { if (dets[i].conf > best_h) best_h = dets[i].conf; }
                }
                // The lamp turned since the picture of the last fingertip, so a still finger
                // moved in the picture: move the "where it was" point the same way
                if (have_last) {
                    float rdx, rdy;
                    lamp_view_shift(s_ms, meas_ms, &rdx, &rdy);
                    rx = sx + rdx; ry = sy + rdy;
                }
                found = ml_pick(dets, nd,
                                follow == FOLLOW_LOCKED && have_last && miss < ML_REACQUIRE,
                                rx, ry, &hx, &hy);
                if (ml_answer_count() % 20 == 1) {    // now and then: how fast is the model?
                    snprintf(msg, sizeof msg, "ML: %d detections, model %lu ms\r\n",
                             nd, (unsigned long)ml_model_ms());
                    say_safe(msg);
                }
            }
#elif USE_MOTION
            found = find_hand(gray, &hx, &hy, &size, have_last, sx, sy,
                              follow == FOLLOW_LOCKED && have_last && miss < REACQUIRE);
            motion_remember_frame(gray);              // clean copy for next frame (before drawing)
            have_result = true;
#else
            found = false;                            // no finger finder switched on
#endif
        }
        (void)size;

        bool fresh = false;                          // a real detection this frame
        if (follow == FOLLOW_SEARCH && have_result) {
            // ----- Lock-on: finger stays in one small spot for ~1 s -----
            int lock_before = lock_n;                 // (for the log)
            float lock_dist = 0.0f;
            (void)lock_before; (void)lock_dist;
            if (found) {
                float dx = hx - ax, dy = hy - ay;
                lock_dist = sqrtf(dx * dx + dy * dy);
                if (lock_n > 0 && dx * dx + dy * dy <= LOCK_RADIUS * LOCK_RADIUS) lock_n++;
                else { lock_n = 1; ax = hx; ay = hy; }   // start counting at a new spot
                lock_gap = 0;
                if (lock_n >= LOCK_FRAMES) {
                    follow = FOLLOW_LOCKED;
                    light_update();                   // red (exposure re-adjusts ~1 s)
                    have_last = true; sx = hx; sy = hy; s_ms = meas_ms;
                    miss = 0; jump_n = 0; hold = 0; lock_n = 0;
                    mm = (vision_meas_t){ .valid = true, .cx = (float)hx, .cy = (float)hy,
                                          .vx = 0, .vy = 0, .t_ms = meas_ms };
                    send_model = true;
#if USE_ML && USE_TRACKER
                    track_anchor(ml_picture(), meas_ms, hx, hy);   // patch from the picture the model saw
#endif
                    say_safe("LOCKED - following\r\n");
                }
            } else if (++lock_gap > LOCK_GAP) {
                lock_n = 0;
            }
#if TRACK_LOG && USE_ML
            // SEARCH: one line per answer saying how the lock-on is going, and if it
            // restarted, WHY. "f" / "h" = the strongest finger / hand dot the model gave
            // (0.00 = none). A dot only counts if it is >= ML_CONF.
            if (follow == FOLLOW_SEARCH) {
                if (found && lock_n > lock_before)
                    snprintf(msg, sizeof msg, "search x=%3d y=%3d %s f=%.2f  lock %d/%d\r\n",
                             hx, hy, best_f >= ML_CONF ? "finger" : "hand", (double)best_f, lock_n, LOCK_FRAMES);
                else if (found)       // counted from 1 again: the dot was too far from the spot
                    snprintf(msg, sizeof msg, "search x=%3d y=%3d %s f=%.2f  RESTART: moved %.0f px (> %d)\r\n",
                             hx, hy, best_f >= ML_CONF ? "finger" : "hand", (double)best_f, (double)lock_dist, LOCK_RADIUS);
                else if (lock_before > 0 && lock_n == 0)
                    snprintf(msg, sizeof msg, "search no finger (f=%.2f h=%.2f, need %.2f)  RESTART: %d misses\r\n",
                             (double)best_f, (double)best_h, (double)ML_CONF, lock_gap);
                else
                    snprintf(msg, sizeof msg, "search no finger (f=%.2f h=%.2f, need %.2f)  lock %d/%d\r\n",
                             (double)best_f, (double)best_h, (double)ML_CONF, lock_n, LOCK_FRAMES);
                say_safe(msg);
            }
#endif
            fresh = found;
        } else if (follow == FOLLOW_LOCKED && have_result) {
            // ----- LOCKED: follow the finger -----
            // Ignore one-frame jumps (e.g. someone else moving): a detection far from the
            // last fingertip only counts once it shows up there JUMP_CONFIRM times in a row.
            if (found && have_last) {
                float jx = hx - rx, jy = hy - ry;
                if (jx * jx + jy * jy > JUMP_PX * JUMP_PX) {
                    float cx = hx - jump_x, cy = hy - jump_y;
                    if (jump_n > 0 && cx * cx + cy * cy < JUMP_PX * JUMP_PX) jump_n++;
                    else jump_n = 1;
                    jump_x = hx; jump_y = hy;
                    if (jump_n < JUMP_CONFIRM) found = false;
                    else { jump_n = 0; have_last = false; }   // confirmed: jump straight there
                } else {
                    jump_n = 0;
                }
            }
            fresh = found;
            miss = fresh ? 0 : (miss < 1000 ? miss + 1 : miss);
#if TRACK_LOG && USE_ML
            // one line per answer: where the finger is (80,60 = center) and where the lamp aims (yaw deg)
            if (found)
                snprintf(msg, sizeof msg, "track x=%3d y=%3d  yaw=%6.1f\r\n",
                         hx, hy, (double)lamp_joint_cmd_deg()[J_YAW]);
            else
                snprintf(msg, sizeof msg, "track miss %d  yaw=%6.1f\r\n",
                         miss, (double)lamp_joint_cmd_deg()[J_YAW]);
            say_safe(msg);
#endif

            if (found) {
                if (!have_last) { rx = hx; ry = hy; }
                have_last = true;
                sx = (1.0f - SMOOTH) * rx + SMOOTH * hx;  // (rx, ry: the old spot, moved with the lamp)
                sy = (1.0f - SMOOTH) * ry + SMOOTH * hy;
                s_ms = meas_ms;

                // The RAW fingertip goes to the controller (below, unless the tracker has a newer one)
                mm = (vision_meas_t){ .valid = true, .cx = (float)hx, .cy = (float)hy,
                                      .vx = 0, .vy = 0, .t_ms = meas_ms };
                send_model = true;
#if USE_ML && USE_TRACKER
                track_anchor(ml_picture(), meas_ms, hx, hy);   // fresh patch from the model's picture
#endif
            }

            // Finger gone ~2 s: unlock, stay where we are, wait for a new lock-on
            if (miss > UNLOCK_FRAMES) {
                follow = FOLLOW_SEARCH;
                light_update();                       // green
                have_last = false; lock_n = 0; lock_gap = 0; found = false;
#if USE_ML && USE_TRACKER
                track_stop();
#endif
                say_safe("Lost finger - SEARCH\r\n");
            }
        }

        // ----- Between model answers: find the patch in THIS frame (~33 ms old) -----
        bool trk_ok = false;
        int tkx = 0, tky = 0;
#if USE_ML && USE_TRACKER
        if (follow == FOLLOW_LOCKED && looking) trk_ok = track_update(gray, frame_ms, &tkx, &tky);
        else                                    track_stop();
#endif
        (void)tkx; (void)tky;
        {
            uint32_t now_v = to_ms_since_boot(get_absolute_time());
            if (trk_ok) {                             // the newest position wins
                vision_meas_t m = { .valid = true, .cx = (float)tkx, .cy = (float)tky,
                                    .vx = 0, .vy = 0, .t_ms = frame_ms };
                lamp_vision_update(&m, now_v);
            } else if (send_model) {
                lamp_vision_update(&mm, now_v);
            }
        }
#if USE_ML
        if (ml_give) ml_submit(gray, frame_start_ms, frame_ms);   // clean picture (nothing drawn yet)
#else
        (void)ml_give;
#endif
        control_tick();

        // Overlay for the laptop view
#if SHOW_MOTION && USE_MOTION && !USE_ML
        if (looking && !moving) draw_motion(gray);    // gray dots = motion, white = chosen blob
#endif
#if USE_ML
        // the model answers every few frames: keep showing its last answer in between
        static bool shown = false; static int shx = 0, shy = 0;
        if (trk_ok) { found = true; hx = tkx; hy = tky; }   // tracker: the newest position
        if (have_result || trk_ok) { shown = found; shx = hx; shy = hy; }
        else if (shown && looking) { found = true; hx = shx; hy = shy; }
        if (!looking || follow == FOLLOW_OFF) shown = false;
        (void)hold; (void)relearning;
#else
        // finger paused (no motion): keep showing where it was for a moment
        if (fresh) hold = 0;
        else if (follow == FOLLOW_LOCKED && have_last && hold < HOLD_FRAMES) {
            hold++;
            hx = (int)sx; hy = (int)sy;
            found = true;
        }
#endif
        if (found) draw_cross(gray, hx, hy, follow == FOLLOW_LOCKED ? 6 : 3, 255);  // big = locked
        draw_cross(gray, W / 2, H / 2, 2, 0);         // black dot = image center
        {   // state box, top-left: black = following off, gray = SEARCH, white = LOCKED
            uint8_t v = follow == FOLLOW_OFF ? 0 : (follow == FOLLOW_SEARCH ? 128 : 255);
            for (int y = 1; y < 7; y++) for (int x = 1; x < 7; x++) gray[y * W + x] = v;
        }
#endif

        // 2) Send this picture in the background (waits for the previous one first)
        pc_link_send_frame(gray);
    }
}
