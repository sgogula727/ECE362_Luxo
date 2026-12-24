/*
 * lamp_control.c — finger-tracking controller for the 4-servo LeLamp variant
 *
 * How it works:
 *   1. Fingertip pixel = center + vector from the ML model.
 *   2. Pixel → 3-D ray, using the head pose AT THE MOMENT THE FRAME WAS TAKEN
 *      (pose history buffer). This cancels camera/ML latency, the #1 cause of a
 *      tracking lamp oscillating.
 *   3. Ray ∩ desk plane → 3-D finger point (fixes parallax: the camera is far
 *      from the yaw axis, so aiming along a pure direction overshoots).
 *   4. Exact look-at angles for that point: yaw, and head pitch phi.
 *   5. Alpha-beta filter on (yaw, phi): smooths ML jitter and estimates finger
 *      velocity, so the target is predicted forward past the latency.
 *   6. Yaw → yaw servo (left/right). REACH (REACH_ENABLE 1): base + elbow move the
 *      wrist forward/down when the finger is farther than rho_ref and back/up when it
 *      is closer (2-link inverse kinematics). The wrist takes the rest of the aim,
 *      phi - base - elbow, computed from where base/elbow ARE, so it cancels arm motion.
 *      (REACH_ENABLE 0: old fixed "lean" map of phi instead.)
 *   7. Every joint is velocity + acceleration limited (no step commands).
 *
 * CTRL_SPRING 1 (config.h): steps 2-7 are replaced by the simpler controller in the
 * "CTRL_SPRING" section below (One Euro filter, deadband, wrist + slow posture, springs).
 * Its tuning numbers are all in config.h, "LAMP CONTROLLER TUNING".
 *
 * Everything marked TODO must be measured on your lamp.
 *
 * Integration notes (Proton + OV7670):
 *   - The fingertip comes from the Edge Impulse model (ml_finger.c, USE_ML 1), vx = vy = 0.
 *     The model runs on core 1 and answers ~4x/s, ~0.25-0.4 s after the picture was
 *     taken; main.c passes that capture time as t_ms, so pose_at() looks up where the
 *     head was then. HIST must cover that delay (see HIST below).
 *   - main.c calls lamp_control_step() every 10 ms; uart_servos.c implements servo_write_deg().
 *   - Only the config block below was changed from the original file.
 */
#include "lamp_control.h"
#include "config.h"          /* YAW_DIR, TILT_DIR and all CTRL_* tuning (LAMP CONTROLLER TUNING) */
#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ config */

/* SIMPLE LEFT/RIGHT MODE (start here). Only the base yaw follows the finger; base pitch,
   elbow and wrist stay in the HOME pose. Each model answer turns the yaw a FRACTION of the
   way toward the finger (no 3-D math, no prediction), slowly.                          */
#define SIMPLE_YAW       1
/* YAW_DIR is in config.h, next to TILT_DIR (-1 with CAM_FLIP_X 0, +1 with CAM_FLIP_X 1) */
#define SY_GAIN          0.8f   /* fraction of the REMAINING error aimed for per answer */
#define SY_DEADBAND_DEG  3.0f   /* finger this close to center (about 12 px): don't move */
#define SY_MAX_STEP_DEG  15.0f  /* one answer moves the target at most this far */
#define SY_GLIDE_S       0.15f  /* light extra smoothing of the target (s). 0.01 = off */
#define SY_VMAX          25.0f  /* yaw speed limit, deg/s (full mode: 180). Lower = calmer */
#define SY_AMAX          60.0f  /* yaw acceleration limit, deg/s^2 (full mode: 900).
                                   Lower = softer starts and stops */
#define CTRL_HZ          100.0f
#define CTRL_DT          (1.0f / CTRL_HZ)

/* camera: OV7670 in QQVGA mode (pio_camera.c captures 160x120) */
#define IMG_W            160.0f
#define IMG_H            120.0f
#define CAM_HFOV_DEG     38.6f  /* measured with a ruler on the wall */
#define LATENCY_MS       120u   /* used when t_ms == 0: capture → result arrives */
#define SERVO_LAG_MS     50u    /* how far real servo position trails the command */

/* geometry, metres — measured on our lamp */
#define L1               0.245f /* base pitch axis → elbow axis   (24.5 cm) */
#define L2               0.245f /* elbow axis → wrist axis        (24.5 cm) */
#define L_HEAD           0.145f /* wrist axis → lamp face         (14.5 cm) */
#define H0               0.100f /* table → base pitch axis        (10 cm)   */
#define Z_MIN            0.040f /* head must stay this far above table */

/* TEMPORARY: wrist_pitch servo not connected. 0 = wrist held at WRIST_FIXED_DEG
   (only yaw aims the camera, plus base/elbow if LEAN_K* > 0). Set 1 when it's back.
   Must match HAS_WRIST in lelamp/calibrate_tracking.py.                       */
#define HAS_WRIST        1
#define WRIST_FIXED_DEG  0.0f   /* head angle relative to the upper arm while the wrist is missing */

/* camera tilt: the camera is NOT aimed along the head link (base+elbow+wrist angle).
   camera pitch (deg above horizontal) = base + elbow + wrist + CAM_PITCH_OFFSET_DEG.
   TODO measure: put the lamp in HOME, measure the camera's real tilt with a level app
   (negative = looking down), then CAM_PITCH_OFFSET_DEG = measured - 53.0
   (53.0 = 100.0 - 35.0 - 12.0, the HOME joint sum, Dec 9 calibration + folded HOME).
   Examples: 45 deg down -> -98.0, 60 deg down -> -113.0, 70 deg down -> -123.0.
   (Only the full 3-D controller uses this; CTRL_SIMPLE does not.)                   */
#define CAM_PITCH_OFFSET_DEG  (-113.0f)   /* = 60 deg down at HOME. TODO: measured - 53.0 */

/* tracking */
#define DEADBAND_DEG     2.5f   /* ignore errors smaller than this (stops hunting) */
#define AB_ALPHA         0.50f  /* alpha-beta filter on target: position gain      */
#define AB_BETA          0.12f  /*                              velocity gain      */
#define PREDICT_MAX_MS   250u   /* never extrapolate the finger further than this */
#define HOLD_MS          800u   /* finger lost → freeze this long. Was 600: the ML model
                                   answers only every ~0.25-0.3 s, so 600 ms = 2 answers */
#define LOST_MS          0u     /* finger lost → go home after this long.
                                   0 = NEVER go home: the lamp stays pointed where the
                                   finger was last seen (it follows you and stays there).
                                   It only goes home/sleep when the lamp is switched off. */
#define FINGER_Z         0.015f /* finger height above table when touching/pointing (m) */
#define RANGE_DEFAULT    0.50f  /* range used when the ray doesn't hit the desk (m) */
#define RANGE_MAX        1.20f  /* was 0.80: our lamp is ~2x the original size */
#define PITCH_MIN_DEG    (-80.0f) /* look-at limits (avoid straight up/down)    */
#define PITCH_MAX_DEG    ( 60.0f)

/* posture ("lean in"): base/elbow follow a fixed map of where the head looks.
   Looking further down than home → arm leans forward/down; up → arm rises.
   The wrist covers whatever is left, so aiming is always exact.
   Set both to 0.0f for first tests: then only yaw + wrist move.              */
#define LEAN_KB          0.0f     /* deg of base pitch per deg of head pitch. 0 for first test; 0.30 after */
#define LEAN_KE          0.0f     /* deg of elbow per deg of head pitch.      0 for first test; 0.30 after */

/* reach: the arm follows the finger's DISTANCE (all 4 servos used).
   Finger farther than rho_ref -> wrist moves forward (and a bit down); closer -> back/up.
   Uses the finger's 3-D point on the desk, so it only updates when the camera's ray hits
   the desk (a finger held up in the air keeps the current reach).                    */
#define REACH_ENABLE     1
/* the arm stays at HOME for a finger where the camera looks at HOME (rho_ref, worked out
   in lamp_init from the geometry + CAM_PITCH_OFFSET_DEG, about 0.5 m for 60 deg down) */
#define REACH_GAIN       0.60f  /* wrist moves this many m per m the finger is farther */
#define REACH_DROP       0.00f  /* ...and this many m DOWN per m forward. Was 0.50: the whole
                                   arm leaned down whenever a hand was seen (Dec 3 test) */
#define REACH_MIN_M     -0.06f  /* furthest the wrist may pull back from home (m) */
#define REACH_MAX_M      0.15f  /* furthest the wrist may reach forward from home (m) */
#define REACH_MIN_DOWN_DEG 30.0f /* only trust the finger's distance when the camera's ray points
                                    at least this far DOWN. One camera can't see depth: the
                                    distance assumes the finger is ON the desk. A hand held up in
                                    the air, seen at a shallow angle, would look much farther away
                                    than it is (the ray hits the desk behind it) and the arm
                                    would reach for nothing. Steep rays: error is small.       */
#define REACH_DEADBAND_M 0.03f  /* finger distance changes smaller than this: arm stays */
#define REACH_SMOOTH     0.30f  /* 0..1 per answer: higher = reach follows faster */

/* measured with calibrate_tracking (2026-12-09). Yaw and wrist signs flipped to match the
   directions checked on the lamp (see lamp_cal below), so yaw and wrist are the NEGATIVE of the
   script's numbers: script printed HOME {2.4, 91.1, -67.6, -3.0}, SLEEP {2.6, 91.3, -128.4, -3.0}.
   HOME then changed on Dec 9 so the lamp stands steadier:
     base 91.1 -> 100.0 (leans BACK 9 deg; bigger base = further back. 111 and 125 overloaded
       the base servo ID 2: red blinking + beeping),
     elbow -67.6 -> -35.0 (folded UP 32.6 deg: the head hangs much less far forward, so the
       base servo carries less),
     wrist 3.0 -> -12.0 (tilts the head back down a bit; -12.2 is the wrist's limit).
   The camera now points ~26 deg higher than the measured HOME. */
#if HOME_TABLE   /* config.h: measured HOME, camera looks down at the table */
static const float HOME_DEG[NJ]  = {  -2.4f,  91.1f,  -85.0f, -12.0f }; /* head pitch = -5.9 deg (elbow folded down, wrist at its down limit) */
#else            /* Dec 9 "steadier" HOME, camera looks up */
static const float HOME_DEG[NJ]  = {  -2.4f, 100.0f,  -35.0f, -12.0f }; /* head pitch = +53.0 deg */
#endif
static const float SLEEP_DEG[NJ] = {  -2.6f,  91.3f, -128.4f,   3.0f }; /* head pitch = -34.1 deg */

/* per-joint motion limits: deg/s and deg/s^2 */
static const float VMAX[NJ] = { 180.0f,  60.0f,  80.0f, 200.0f };
static const float AMAX[NJ] = { 900.0f, 250.0f, 300.0f, 1200.0f };

/* calibration: servo_deg = offset + sign * model_deg, clamped to [min,max] model deg
   servo_deg 90 = raw position 2048 (see servo_write_deg in uart_servos.c).
   From  uv run -m lelamp.calibrate_tracking  (2026-12-09, tracking_calibration.txt), with:
     yaw   sign   : script said +1, the Nov 24 run said -1. -1 kept: with YAW_DIR +1 that is
                    the direction this controller was checked with on the lamp.
     yaw   min/max: measured -173.5 .. 175.8 (almost a full turn) -> limited to +/-90 so
                    the cables can't twist. Widen carefully if it needs to turn further.
     elbow min    : script -125.6 (5 deg margin), but SLEEP is -128.4 -> -130.0
                    (inside the measured range, which went to -130.6).
     wrist sign   : script said -1 again; flipped to +1 like on 2026-11-25 (the wrist moved
                    the wrong way with -1). HOME/SLEEP/limits negated: same physical poses.
   Re-run the script if the arm is rebuilt or lelamp.calibrate is run again. */
typedef struct { float offset, sign, min, max; } joint_cal_t;
static const joint_cal_t lamp_cal[NJ] = {
    /* offset  sign    min      max  (model deg) */
    {   89.0f, -1.0f,  -90.0f,   90.0f },  /* yaw   */
    {  181.7f, -1.0f,   83.7f,  125.5f },  /* base  */
    {   57.7f, -1.0f, -130.0f,   57.8f },  /* elbow */
    {   38.7f,  1.0f,  -12.2f,   42.9f },  /* wrist */
};

/* ------------------------------------------------------------------ state */
#define DEG   (3.14159265f / 180.0f)
#define HIST  128                     /* 1.28 s of pose history at 100 Hz. Was 64 (640 ms):
                                         the ML answer can arrive ~0.4 s after its picture,
                                         and pose_at() looks back SERVO_LAG_MS more */

typedef struct { uint32_t t; float q[NJ]; } pose_t;

static lamp_state_t st;
static float q[NJ], qd[NJ];           /* commanded angle & velocity (model deg) */
static float lean_b, lean_e;          /* posture targets for base & elbow      */
static float tgt_yaw, tgt_phi;        /* look-at target predicted to "now" (deg) */
static float ab_yaw, ab_phi, ab_vyaw, ab_vphi; /* alpha-beta state at ab_t (deg, deg/s) */
static uint32_t ab_t;
static bool  have_tgt;
static uint32_t last_seen_ms, state_t0;
static pose_t hist[HIST];
static int    hist_i;
static float  focal_px;
static float  home_wr, home_wz;         /* wrist point (horizontal, height) at HOME, m */
static float  reach_rho;                /* smoothed finger distance the arm reaches for, m */
static float  rho_ref;                  /* finger distance that keeps the arm at HOME, m */
static float  yaw_glide;                /* SIMPLE_YAW: smoothed yaw command, deg */
static float  reach_b, reach_e;         /* base/elbow angles for that reach (model deg) */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float wrap180(float a) { while (a > 180.f) a -= 360.f; while (a < -180.f) a += 360.f; return a; }

/* head height above table for given base/elbow/wrist, from planar FK */
static float head_z(float b, float e, float w)
{
    return H0 + L1 * sinf(b * DEG) + L2 * sinf((b + e) * DEG) + L_HEAD * sinf((b + e + w) * DEG);
}

/* head (camera) position in the arm's vertical plane: rho = horizontal, z = height */
static void head_rz(float b, float e, float w, float *rho, float *z)
{
    *rho = L1 * cosf(b * DEG) + L2 * cosf((b + e) * DEG) + L_HEAD * cosf((b + e + w) * DEG);
    *z   = head_z(b, e, w);
}

/* posture map: where base/elbow go for a given head pitch (see LEAN_K*) */
__attribute__((unused)) static void lean_for(float phi, float *nb, float *ne)
{
    float phi_home = HOME_DEG[J_BASE] + HOME_DEG[J_ELBOW] + HOME_DEG[J_WRIST] + CAM_PITCH_OFFSET_DEG;
    float dphi = phi - phi_home;
    float b = clampf(HOME_DEG[J_BASE]  + LEAN_KB * dphi, lamp_cal[J_BASE].min,  lamp_cal[J_BASE].max);
    float e = clampf(HOME_DEG[J_ELBOW] + LEAN_KE * dphi, lamp_cal[J_ELBOW].min, lamp_cal[J_ELBOW].max);
    for (int k = 0; k < 10 && head_z(b, e, phi - CAM_PITCH_OFFSET_DEG - b - e) < Z_MIN; k++) {   /* table clearance */
        b += 0.1f * (HOME_DEG[J_BASE]  - b);
        e += 0.1f * (HOME_DEG[J_ELBOW] - e);
    }
    *nb = b; *ne = e;
}

/* 2-link inverse kinematics: base/elbow angles that put the wrist axis at (wr, wz).
   Same angle convention as head_rz(); "elbow up" solution (elbow negative), like HOME.
   Out-of-reach points are pulled onto the edge of the reachable circle. */
static void ik_wrist(float wr, float wz, float *b, float *e)
{
    float dx = wr, dz = wz - H0;
    float d = sqrtf(dx * dx + dz * dz);
    float dmax = L1 + L2 - 0.005f, dmin = fabsf(L1 - L2) + 0.02f;
    if (d > dmax) { dx *= dmax / d; dz *= dmax / d; d = dmax; }
    if (d < dmin) { dx *= dmin / d; dz *= dmin / d; d = dmin; }
    float c = clampf((d * d - L1 * L1 - L2 * L2) / (2.0f * L1 * L2), -1.0f, 1.0f);
    float er = -acosf(c);
    float br = atan2f(dz, dx) - atan2f(L2 * sinf(er), L1 + L2 * cosf(er));
    *b = br / DEG; *e = er / DEG;
}

/* reach map: finger distance rho_f (m) -> base/elbow angles */
static void reach_for(float rho_f, float *nb, float *ne)
{
    float ext = clampf(REACH_GAIN * (rho_f - rho_ref), REACH_MIN_M, REACH_MAX_M);
    float wr = home_wr + ext;
    float wz = home_wz - REACH_DROP * ext;
    if (wz < Z_MIN + L_HEAD) wz = Z_MIN + L_HEAD;       /* head can't hit the table */
    float b, e;
    ik_wrist(wr, wz, &b, &e);
    *nb = clampf(b, lamp_cal[J_BASE].min,  lamp_cal[J_BASE].max);
    *ne = clampf(e, lamp_cal[J_ELBOW].min, lamp_cal[J_ELBOW].max);
}

/* joint pose at time t, from history; nearest sample */
static pose_t pose_at(uint32_t t)
{
    pose_t best = hist[(hist_i + HIST - 1) % HIST];
    uint32_t best_dt = 0xFFFFFFFFu;
    for (int k = 0; k < HIST; k++) {
        uint32_t d = (hist[k].t > t) ? hist[k].t - t : t - hist[k].t;
        if (d < best_dt) { best_dt = d; best = hist[k]; }
    }
    return best;
}

/* move joint j toward target with velocity + acceleration limit */
static void slew(int j, float target)
{
    const joint_cal_t *c = &lamp_cal[j];
    target = clampf(target, c->min, c->max);
    /* velocity that would stop exactly at the target under AMAX (v^2 = 2 a d) */
    float vmax = VMAX[j], amax = AMAX[j];
#if SIMPLE_YAW
    if (j == J_YAW) { vmax = SY_VMAX; amax = SY_AMAX; }
#endif
    float err   = target - q[j];
    float v_des = copysignf(sqrtf(2.0f * amax * fabsf(err)), err);
    v_des = clampf(v_des, -vmax, vmax);
    float dv = clampf(v_des - qd[j], -amax * CTRL_DT, amax * CTRL_DT);
    qd[j] += dv;
    float step = qd[j] * CTRL_DT;
    if (fabsf(step) > fabsf(err)) { step = err; qd[j] = 0.0f; }   /* don't overshoot */
    q[j] = clampf(q[j] + step, c->min, c->max);
}

static void go_state(lamp_state_t s, uint32_t now) { st = s; state_t0 = now; }

/* ------------------------------------------------------------------ API */
void lamp_init(void)
{
    memcpy(q, SLEEP_DEG, sizeof q);
#if !HAS_WRIST
    q[J_WRIST] = WRIST_FIXED_DEG;
#endif
    memset(qd, 0, sizeof qd);
    lean_b = HOME_DEG[J_BASE]; lean_e = HOME_DEG[J_ELBOW];
    have_tgt = false;
    focal_px = (IMG_W * 0.5f) / tanf(0.5f * CAM_HFOV_DEG * DEG);
    home_wr = L1 * cosf(HOME_DEG[J_BASE] * DEG) + L2 * cosf((HOME_DEG[J_BASE] + HOME_DEG[J_ELBOW]) * DEG);
    home_wz = H0 + L1 * sinf(HOME_DEG[J_BASE] * DEG) + L2 * sinf((HOME_DEG[J_BASE] + HOME_DEG[J_ELBOW]) * DEG);
    {   /* where the camera hits the desk at HOME = the "no reach" finger distance */
        float rh, zh, cp = HOME_DEG[J_BASE] + HOME_DEG[J_ELBOW] + HOME_DEG[J_WRIST] + CAM_PITCH_OFFSET_DEG;
        head_rz(HOME_DEG[J_BASE], HOME_DEG[J_ELBOW], HOME_DEG[J_WRIST], &rh, &zh);
        rho_ref = (cp < -5.0f) ? clampf(rh + (zh - FINGER_Z) / tanf(-cp * DEG), 0.15f, RANGE_MAX) : 0.40f;
    }
    reach_rho = rho_ref; reach_b = HOME_DEG[J_BASE]; reach_e = HOME_DEG[J_ELBOW];
    for (int k = 0; k < HIST; k++) { hist[k].t = 0; memcpy(hist[k].q, q, sizeof q); }
    hist_i = 0;
    st = LAMP_SLEEP;
}

void lamp_wake(void)  { if (st == LAMP_SLEEP) go_state(LAMP_WAKING, state_t0); }
void lamp_sleep(void) { st = LAMP_SLEEP; have_tgt = false; }
lamp_state_t lamp_state(void)        { return st; }
const float *lamp_joint_cmd_deg(void) { return q; }

/* Servo test (tests/test_servos.c): extra offset on one joint's target, in model deg.
   Still goes through slew(), so speed/accel/joint limits all apply. */
static float test_off[NJ];
void lamp_test_offset(int j, float deg) { if (j >= 0 && j < NJ) test_off[j] = deg; }

/* ================================================================ CTRL_SPRING
 * The controller used with CTRL_SPRING 1. Tuning numbers: config.h, "LAMP CONTROLLER TUNING".
 *
 *  vs_vision()  runs once per NEW camera answer (~3-4 per second):
 *      1. fingertip pixel -> One Euro filter (x and y)
 *      2. error from the picture center, as it is NOW (the answer is ~0.3 s old)
 *      3. deadband with hysteresis -> maybe a new target: tgt_yaw, tgt_phi (head pitch)
 *  vs_step()    runs every 10 ms:
 *      4. base/elbow posture slowly takes over the tilt from the wrist
 *      5. every joint follows its target through a critically damped spring
 *
 * Camera motion: while the lamp turns, a still finger slides across the picture. So the filter
 * does not use the raw pixel, but the pixel MINUS how far the head had turned when that picture
 * was taken ("where the finger would be if the head were at yaw 0 / pitch 0"). That number only
 * changes when the FINGER moves, which is what the filter should smooth.
 */
typedef struct { bool init; float x, dx; } euro_t;   /* One Euro filter state (px, px/s) */

static euro_t   eu_x, eu_y;
static uint32_t vs_last_t;            /* capture time of the last answer used */
static bool     vs_settled;           /* inside the deadband: targets frozen */
static int      vs_hold_n;            /* answers the finger has been held off-center (settled) */
static float    vs_hold_x, vs_hold_y; /* where that hold started (filtered px) */
static float    post_b, post_e;       /* posture targets for base pitch / elbow */

static const float ctrl_smooth_s[NJ] = CTRL_SMOOTH_S;
static const float ctrl_vmax[NJ]     = CTRL_VMAX_DPS;
static const float ctrl_lim_min[NJ]  = CTRL_LIM_MIN;
static const float ctrl_lim_max[NJ]  = CTRL_LIM_MAX;

/* joint limit while following: the tighter of CTRL_LIM_* and the calibrated lamp_cal limit */
static float lim_lo(int j) { return fmaxf(ctrl_lim_min[j], lamp_cal[j].min); }
static float lim_hi(int j) { return fminf(ctrl_lim_max[j], lamp_cal[j].max); }

static float head_pitch(const float *qq) { return qq[J_BASE] + qq[J_ELBOW] + qq[J_WRIST]; }

/* The picture moves when the lamp turns. Same signs as the controllers: they turn
   yaw by -YAW_DIR * (deg right of centre) to bring a finger to the centre, so turning
   yaw by d moves things YAW_DIR * d * (px per deg) in x. Same for pitch with TILT_DIR. */
void lamp_view_shift(uint32_t t_from_ms, uint32_t t_to_ms, float *dx, float *dy)
{
    pose_t a = pose_at(t_from_ms > SERVO_LAG_MS ? t_from_ms - SERVO_LAG_MS : 0);
    pose_t b = pose_at(t_to_ms   > SERVO_LAG_MS ? t_to_ms   - SERVO_LAG_MS : 0);
    const float px_per_deg = IMG_W / CAM_HFOV_DEG;
    *dx = YAW_DIR  * (b.q[J_YAW] - a.q[J_YAW]) * px_per_deg;
    *dy = TILT_DIR * (head_pitch(b.q) - head_pitch(a.q)) * px_per_deg;
}

/* One Euro filter: a low-pass filter whose cutoff rises when the input moves fast.
   Still finger -> strong smoothing (no jitter). Fast finger -> light smoothing (little lag). */
static float euro_alpha(float cutoff_hz, float dt)
{
    float tau = 1.0f / (2.0f * 3.14159265f * cutoff_hz);
    return 1.0f / (1.0f + tau / dt);
}
static float euro_filter(euro_t *f, float x, float dt)
{
    if (!f->init) { f->init = true; f->x = x; f->dx = 0.0f; return x; }
    float dx = (x - f->x) / dt;                                   /* raw speed, px/s */
    f->dx += euro_alpha(CTRL_EURO_DCUTOFF, dt) * (dx - f->dx);    /* smoothed speed */
    float cutoff = CTRL_EURO_MINCUTOFF + CTRL_EURO_BETA * fabsf(f->dx);
    f->x += euro_alpha(cutoff, dt) * (x - f->x);
    return f->x;
}

/* Critically damped spring: q[j] accelerates toward the target and arrives without overshoot.
   w = 3.9 / smooth time -> ~90% of a jump is covered in CTRL_SMOOTH_S. Speed limited to
   CTRL_VMAX_DPS. Uses the same q/qd as slew(), so switching between them is seamless. */
static void spring(int j, float target)
{
    target = clampf(target, lim_lo(j), lim_hi(j));
    float w = 3.9f / ctrl_smooth_s[j];
    float a = w * w * (target - q[j]) - 2.0f * w * qd[j];
    qd[j] = clampf(qd[j] + a * CTRL_DT, -ctrl_vmax[j], ctrl_vmax[j]);
    q[j]  = clampf(q[j] + qd[j] * CTRL_DT, lim_lo(j), lim_hi(j));
}

static void vs_vision(const vision_meas_t *m, uint32_t now_ms)
{
    uint32_t t_cap = m->t_ms ? m->t_ms : (now_ms > LATENCY_MS ? now_ms - LATENCY_MS : 0);
    if (have_tgt && t_cap == vs_last_t) return;      /* same picture again: nothing new to do */

    float dt = (float)(int32_t)(t_cap - vs_last_t) * 0.001f;
    if (!have_tgt) {                                  /* first answer: start from where we are */
        tgt_yaw = q[J_YAW]; tgt_phi = head_pitch(q);
        post_b = q[J_BASE]; post_e = q[J_ELBOW];
        vs_settled = false; vs_hold_n = 0;
        have_tgt = true;
        eu_x.init = eu_y.init = false;
    }
    if (dt * 1000.0f > CTRL_EURO_RESET_MS || dt <= 0.0f) {   /* long gap: speed estimate is stale */
        eu_x.init = eu_y.init = false;
        dt = 0.25f;
    }
    if (dt < 0.02f) dt = 0.02f;
    vs_last_t = t_cap;

    /* 1. finger angle from the picture center (+x = right, +y = down), camera motion removed */
    float px_per_deg = focal_px * DEG;                 /* ~4 px per degree */
    float ax = atanf((m->cx + m->vx - 0.5f * IMG_W) / focal_px) / DEG;
    float ay = atanf((m->cy + m->vy - 0.5f * IMG_H) / focal_px) / DEG;
    pose_t p = pose_at(t_cap > SERVO_LAG_MS ? t_cap - SERVO_LAG_MS : 0);   /* head when the picture was taken */
    float ux = euro_filter(&eu_x, (ax - YAW_DIR  * p.q[J_YAW])     * px_per_deg, dt);
    float uy = euro_filter(&eu_y, (ay - TILT_DIR * head_pitch(p.q)) * px_per_deg, dt);
    float lead = CTRL_PREDICT * clampf((float)(int32_t)(now_ms - t_cap) * 0.001f, 0.0f, 0.4f);
    ux += eu_x.dx * lead;                              /* optional: aim ahead of a moving finger */
    uy += eu_y.dx * lead;

    /* 2. error NOW, in pixels from the center (the head has moved since that picture) */
    float ex = ux + YAW_DIR  * q[J_YAW]     * px_per_deg;
    float ey = uy + TILT_DIR * head_pitch(q) * px_per_deg;
#if !CTRL_TILT
    ey = 0.0f;                                         /* yaw only */
#endif
    float e = sqrtf(ex * ex + ey * ey);

    /* 3. deadband with hysteresis */
    bool move = false;
    if (!vs_settled) {
        if (e < CTRL_DB_IN_PX) { vs_settled = true; vs_hold_n = 0; }   /* centered: stop */
        else move = true;
    } else if (e > CTRL_DB_OUT_PX) {
        vs_settled = false; move = true;               /* finger left the "same spot": follow */
    } else if (e > CTRL_DB_IN_PX) {
        /* a little off-center: re-center only once it's HELD there ~1 s (like lock-on) */
        float dx = ux - vs_hold_x, dy = uy - vs_hold_y;
        if (vs_hold_n > 0 && dx * dx + dy * dy <= (float)(LOCK_RADIUS * LOCK_RADIUS)) vs_hold_n++;
        else { vs_hold_n = 1; vs_hold_x = ux; vs_hold_y = uy; }
        if (vs_hold_n >= LOCK_FRAMES) { vs_settled = false; vs_hold_n = 0; move = true; }
    } else {
        vs_hold_n = 0;
    }

    if (move) {   /* new targets, from where the joints are NOW */
        float sx = clampf(CTRL_KP_YAW * ex / px_per_deg, -CTRL_MAX_STEP_DEG, CTRL_MAX_STEP_DEG);
        tgt_yaw = clampf(q[J_YAW] - YAW_DIR * sx, lim_lo(J_YAW), lim_hi(J_YAW));
#if CTRL_TILT && HAS_WRIST
        float phi_home = head_pitch(HOME_DEG);
        float sy = clampf(CTRL_KP_TILT * ey / px_per_deg, -CTRL_MAX_STEP_DEG, CTRL_MAX_STEP_DEG);
        tgt_phi = clampf(head_pitch(q) - TILT_DIR * sy,
                         phi_home - CTRL_TILT_RANGE_DEG, phi_home + CTRL_TILT_RANGE_DEG);
#endif
    }
    last_seen_ms = now_ms;
    if (st != LAMP_TRACK) go_state(LAMP_TRACK, now_ms);
}

static void vs_step(void)
{
#if CTRL_TILT && CTRL_POSTURE && HAS_WRIST
    /* 4. posture: if the wrist has to sit far from its center to aim, slowly move base + elbow
          the same way, so the wrist (which keeps the head pitch) drifts back to its center */
    float dw = (tgt_phi - post_b - post_e) - CTRL_WRIST_CENTER_DEG;
    float over = fabsf(dw) - CTRL_POSTURE_DB_DEG;
    if (over > 0.0f) {
        float rate = clampf(copysignf(over, dw) / CTRL_POSTURE_TAU_S, -CTRL_POSTURE_VMAX, CTRL_POSTURE_VMAX);
        float nb = clampf(post_b + CTRL_BASE_SHARE * rate * CTRL_DT, lim_lo(J_BASE), lim_hi(J_BASE));
        float ne = clampf(post_e + (1.0f - CTRL_BASE_SHARE) * rate * CTRL_DT, lim_lo(J_ELBOW), lim_hi(J_ELBOW));
        if (head_z(nb, ne, tgt_phi - nb - ne) >= Z_MIN) { post_b = nb; post_e = ne; }   /* not into the table */
    }
#endif
    /* 5. springs: yaw, base, elbow first ... */
    spring(J_YAW,   tgt_yaw + test_off[J_YAW]);
    spring(J_BASE,  post_b  + test_off[J_BASE]);
    spring(J_ELBOW, post_e  + test_off[J_ELBOW]);
    /* ... then the wrist aims the head from where base/elbow are NOW, so it cancels their motion */
#if !HAS_WRIST
    spring(J_WRIST, WRIST_FIXED_DEG);
#elif CTRL_TILT
    spring(J_WRIST, tgt_phi - q[J_BASE] - q[J_ELBOW] + test_off[J_WRIST]);
#else
    spring(J_WRIST, HOME_DEG[J_WRIST] + test_off[J_WRIST]);
#endif
}

/* ================================================================ CTRL_SIMPLE
 * The simplest controller. Settings: config.h, "CTRL_SIMPLE settings".
 *   Once per NEW answer: error = finger pixel - picture center, converted to degrees
 *   (the camera sees CAM_HFOV_DEG across IMG_W pixels, ~0.24 deg per pixel).
 *   Yaw fixes the left/right error; wrist OR elbow (SIMPLE_TILT_SERVO) the up/down error.
 *   The other pitch joints stay at HOME.
 *   Every 10 ms: each joint glides SIMPLE_GLIDE of the way to its target.
 */
static float    simple_tgt[NJ];
static uint32_t simple_last_t;

#if SIMPLE_TILT_SERVO == 4
#define SIMPLE_TJ  J_WRIST          /* joint that does up/down */
#elif SIMPLE_TILT_SERVO == 3
#define SIMPLE_TJ  J_ELBOW
#else
#error "SIMPLE_TILT_SERVO must be 3 (elbow) or 4 (wrist)"
#endif

static void simple_vision(const vision_meas_t *m, uint32_t now_ms)
{
    if (have_tgt && m->t_ms == simple_last_t) return;    /* same picture again: ignore */
    simple_last_t = m->t_ms;
    if (!have_tgt) {                                      /* start from where we are */
        memcpy(simple_tgt, q, sizeof simple_tgt);
        simple_tgt[J_BASE] = HOME_DEG[J_BASE]; simple_tgt[J_ELBOW] = HOME_DEG[J_ELBOW];
        have_tgt = true;
    }
    const float deg_per_px = CAM_HFOV_DEG / IMG_W;
    float err_x = m->cx + m->vx - 0.5f * IMG_W;           /* + = finger right of center */
    float err_y = m->cy + m->vy - 0.5f * IMG_H;           /* + = finger below center */

    /* The answer is ~0.3 s old and the lamp has moved since. So start from where the joints
       WERE when the picture was taken, not where they are now (that would correct the same
       error twice -> overshoot). */
    uint32_t t_cap = m->t_ms ? m->t_ms : (now_ms > LATENCY_MS ? now_ms - LATENCY_MS : 0);
    pose_t p = pose_at(t_cap > SERVO_LAG_MS ? t_cap - SERVO_LAG_MS : 0);

    if (fabsf(err_x) > SIMPLE_DEADBAND_PX) {
        float step = clampf(SIMPLE_GAIN * err_x * deg_per_px, -SIMPLE_MAX_STEP_DEG, SIMPLE_MAX_STEP_DEG);
        simple_tgt[J_YAW] = p.q[J_YAW] - YAW_DIR * step;
    }
#if CTRL_TILT && (SIMPLE_TJ == J_ELBOW || HAS_WRIST)      /* CTRL_TILT 0: yaw only */
    /* up/down: wrist or elbow (SIMPLE_TILT_SERVO). Both tilt the head the same way (+ = up). */
    if (fabsf(err_y) > SIMPLE_DEADBAND_PX) {
        float step = clampf(SIMPLE_GAIN * err_y * deg_per_px, -SIMPLE_MAX_STEP_DEG, SIMPLE_MAX_STEP_DEG);
        float t = clampf(p.q[SIMPLE_TJ] - TILT_DIR * step, lim_lo(SIMPLE_TJ), lim_hi(SIMPLE_TJ));
        float e = (SIMPLE_TJ == J_ELBOW) ? t : simple_tgt[J_ELBOW];
        float w = (SIMPLE_TJ == J_WRIST) ? t : simple_tgt[J_WRIST];
        if (head_z(simple_tgt[J_BASE], e, w) >= Z_MIN)    /* never into the table */
            simple_tgt[SIMPLE_TJ] = t;
    }
#else
    (void)err_y;
#endif
    last_seen_ms = now_ms;
    if (st != LAMP_TRACK) go_state(LAMP_TRACK, now_ms);
}

static void simple_step(void)
{
    for (int j = 0; j < NJ; j++) {
        float t = clampf(simple_tgt[j] + test_off[j], lim_lo(j), lim_hi(j));   /* joint limits */
        if (j == J_WRIST && !HAS_WRIST) t = WRIST_FIXED_DEG;
        float nq = q[j] + SIMPLE_GLIDE * (t - q[j]);
        qd[j] = (nq - q[j]) / CTRL_DT;    /* speed, so a later sleep/home move starts smoothly */
        q[j] = nq;
    }
}

void lamp_vision_update(const vision_meas_t *m, uint32_t now_ms)
{
    if (st == LAMP_SLEEP || st == LAMP_WAKING) return;
    if (!m->valid) return;                 /* loss is handled by timeout in step() */
    if (CTRL_SIMPLE) { simple_vision(m, now_ms); return; }   /* simple controller (config.h) */
    if (CTRL_SPRING) { vs_vision(m, now_ms); return; }       /* spring controller (config.h) */

#if SIMPLE_YAW
    {
        /* how far right of center the finger is, as an angle (+ = right) */
        float err = atanf((m->cx - 0.5f * IMG_W) / focal_px) / DEG;
        uint32_t t_cap = m->t_ms ? m->t_ms : (now_ms > LATENCY_MS ? now_ms - LATENCY_MS : 0);
        /* where the yaw WAS when the picture was taken (the answer is ~0.3 s old) */
        pose_t p = pose_at(t_cap > SERVO_LAG_MS ? t_cap - SERVO_LAG_MS : 0);
        if (!have_tgt) { tgt_yaw = q[J_YAW]; yaw_glide = q[J_YAW]; have_tgt = true; }
        /* the lamp has kept turning since that picture: take that off the error */
        float turned = -YAW_DIR * (q[J_YAW] - p.q[J_YAW]);       /* deg turned toward "right" */
        float err_now = err - turned;
        if (fabsf(err_now) > SY_DEADBAND_DEG) {
            float step = clampf(SY_GAIN * err_now, -SY_MAX_STEP_DEG, SY_MAX_STEP_DEG);
            tgt_yaw = q[J_YAW] - YAW_DIR * step;     /* YAW_DIR +1: finger right -> yaw decreases */
        }
        tgt_phi = 0.0f;                    /* not used in this mode */
        last_seen_ms = now_ms;
        if (st != LAMP_TRACK) go_state(LAMP_TRACK, now_ms);
        return;
    }
#endif

    /* 1. fingertip pixel → normalised camera ray (x right, y down, z forward = 1) */
    float px = m->cx + m->vx, py = m->cy + m->vy;
    float xn = (px - 0.5f * IMG_W) / focal_px;
    float yn = (py - 0.5f * IMG_H) / focal_px;

    /* 2. rotate ray into base frame using the head pose WHEN THE FRAME WAS TAKEN */
    uint32_t t_cap = m->t_ms ? m->t_ms : (now_ms > LATENCY_MS ? now_ms - LATENCY_MS : 0);
    pose_t p = pose_at(t_cap > SERVO_LAG_MS ? t_cap - SERVO_LAG_MS : 0); /* servos trail commands */
    float yaw_c = p.q[J_YAW], phi_c = p.q[J_BASE] + p.q[J_ELBOW] + p.q[J_WRIST] + CAM_PITCH_OFFSET_DEG;
    float cy = cosf(yaw_c * DEG), sy = sinf(yaw_c * DEG);
    float cp = cosf(phi_c * DEG), sp = sinf(phi_c * DEG);
    float f[3] = {  cp * cy,  cp * sy, sp };      /* camera forward / right / up */
    float r[3] = {  sy,      -cy,      0.0f };
    float u[3] = { -sp * cy, -sp * sy, cp };
    float d[3];
    for (int i = 0; i < 3; i++) d[i] = f[i] + xn * r[i] - yn * u[i];
    float dn = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    for (int i = 0; i < 3; i++) d[i] /= dn;

    /* 3. ray → 3-D finger point. The camera is far from the yaw axis, so a pure
          direction overshoots on close fingers (parallax). Assume the finger is
          near the desk plane; fall back to a fixed range if the ray misses it. */
    float rho_c, z_c;
    head_rz(p.q[J_BASE], p.q[J_ELBOW], p.q[J_WRIST], &rho_c, &z_c);
    float C[3] = { rho_c * cy, rho_c * sy, z_c };
    float range = RANGE_DEFAULT;
    bool on_desk = d[2] < -0.05f;                 /* ray hits the desk: distance is real */
    if (on_desk) range = clampf((FINGER_Z - z_c) / d[2], 0.05f, RANGE_MAX);
    float P[3] = { C[0] + range * d[0], C[1] + range * d[1], C[2] + range * d[2] };

    /* 4. look-at angles for that point. All pitch joints swing in the yaw plane,
          so yaw is exact; head pitch depends on the lean → iterate a few times. */
    float yaw_new = atan2f(P[1], P[0]) / DEG;
    float rho_p = sqrtf(P[0] * P[0] + P[1] * P[1]);
    float phi_new = phi_c;
#if REACH_ENABLE
    /* reach: follow the finger's distance (smoothed, with a deadband) */
    bool reach_ok = on_desk && (-d[2] >= sinf(REACH_MIN_DOWN_DEG * DEG));   /* steep enough */
    if (reach_ok && fabsf(rho_p - reach_rho) > REACH_DEADBAND_M)
        reach_rho += REACH_SMOOTH * (rho_p - reach_rho);
    reach_for(reach_rho, &reach_b, &reach_e);
    for (int it = 0; it < 4; it++) {              /* head pitch from where the head WILL be */
        float rh, zh;
        head_rz(reach_b, reach_e, phi_new - CAM_PITCH_OFFSET_DEG - reach_b - reach_e, &rh, &zh);
        phi_new = atan2f(P[2] - zh, rho_p - rh) / DEG;
    }
#else
    for (int it = 0; it < 4; it++) {
        float nb, ne, rh, zh;
        lean_for(phi_new, &nb, &ne);
        head_rz(nb, ne, phi_new - CAM_PITCH_OFFSET_DEG - nb - ne, &rh, &zh);
        phi_new = atan2f(P[2] - zh, rho_p - rh) / DEG;
    }
#endif
    yaw_new = yaw_c + wrap180(yaw_new - yaw_c);          /* no 360° jumps */
    phi_new = clampf(phi_new, PITCH_MIN_DEG, PITCH_MAX_DEG);

    /* 5. alpha-beta filter (smooths ML jitter AND estimates finger velocity,
          so the controller can predict past the camera latency)              */
    if (!have_tgt) {
        ab_yaw = yaw_new; ab_phi = phi_new; ab_vyaw = ab_vphi = 0.0f; ab_t = t_cap;
        tgt_yaw = yaw_new; tgt_phi = phi_new;
        have_tgt = true;
    } else {
        float dtm = (float)(int32_t)(t_cap - ab_t) * 0.001f;
        if (dtm < 0.005f) dtm = 0.005f;
        float py_ = ab_yaw + ab_vyaw * dtm, pp_ = ab_phi + ab_vphi * dtm;
        float ry = yaw_new - py_, rp = phi_new - pp_;
        ab_yaw = py_ + AB_ALPHA * ry;            ab_phi = pp_ + AB_ALPHA * rp;
        ab_vyaw += AB_BETA * ry / dtm;           ab_vphi += AB_BETA * rp / dtm;
        ab_vyaw = clampf(ab_vyaw, -VMAX[J_YAW], VMAX[J_YAW]);
        ab_vphi = clampf(ab_vphi, -VMAX[J_WRIST], VMAX[J_WRIST]);
        ab_t = t_cap;
    }
    last_seen_ms = now_ms;
    if (st != LAMP_TRACK) go_state(LAMP_TRACK, now_ms);
}

void lamp_control_step(uint32_t now_ms)
{
    float want[NJ];
    memcpy(want, q, sizeof want);
    bool sprung = false;                   /* CTRL_SPRING: joints already moved by vs_step() */

    switch (st) {
    case LAMP_SLEEP:
        memcpy(want, SLEEP_DEG, sizeof want);
        break;

    case LAMP_WAKING:
    case LAMP_HOMING:
        memcpy(want, HOME_DEG, sizeof want);
        {   /* arrived? → wait for a finger */
            float e = 0; for (int j = 0; j < (HAS_WRIST ? NJ : J_WRIST); j++) e += fabsf(HOME_DEG[j] - q[j]);
            if (e < 2.0f) {
                lean_b = HOME_DEG[J_BASE]; lean_e = HOME_DEG[J_ELBOW];
                reach_rho = rho_ref; reach_b = HOME_DEG[J_BASE]; reach_e = HOME_DEG[J_ELBOW];
                have_tgt = false;
                go_state(LAMP_SEARCH, now_ms);
            }
        }
        break;

    case LAMP_SEARCH:
        memcpy(want, HOME_DEG, sizeof want);   /* idle "breathing" animation could go here */
        break;

    case LAMP_TRACK:
        if (now_ms - last_seen_ms > HOLD_MS) { go_state(LAMP_HOLD, now_ms); }
        /* fall through: keep converging on the last target while holding */
        /* FALLTHROUGH */
        __attribute__((fallthrough));
    case LAMP_HOLD:
        if (st == LAMP_HOLD && LOST_MS > 0 && now_ms - last_seen_ms > LOST_MS) { go_state(LAMP_HOMING, now_ms); break; }
        if (!have_tgt) break;
        if (CTRL_SIMPLE) { simple_step(); sprung = true; break; }
        if (CTRL_SPRING) { vs_step(); sprung = true; break; }
        {
#if !SIMPLE_YAW   /* simple mode: tgt_yaw is set directly in lamp_vision_update */
            /* predict the finger to now (velocity fades out once it's lost) */
            uint32_t ahead = now_ms - ab_t;
            if (ahead > PREDICT_MAX_MS) ahead = PREDICT_MAX_MS;
            float fade = (st == LAMP_HOLD) ? 0.0f : 1.0f;
            float cy_ = ab_yaw + fade * ab_vyaw * ahead * 0.001f;
            float cp_ = clampf(ab_phi + fade * ab_vphi * ahead * 0.001f, PITCH_MIN_DEG, PITCH_MAX_DEG);
            /* deadband: a still finger + small change → don't move (no hunting) */
            bool still = fabsf(ab_vyaw) < 8.0f && fabsf(ab_vphi) < 8.0f;
            if (!still || fabsf(cy_ - tgt_yaw) > DEADBAND_DEG || fabsf(cp_ - tgt_phi) > DEADBAND_DEG) {
                tgt_yaw = cy_; tgt_phi = cp_;
            }
#endif

#if REACH_ENABLE
            /* posture: base/elbow reach toward the finger's distance */
            lean_b = reach_b; lean_e = reach_e;
#else
            /* posture: lean base/elbow toward where the head is looking */
            float nb, ne;
            lean_for(tgt_phi, &nb, &ne);
            lean_b = nb; lean_e = ne;
#endif

#if SIMPLE_YAW
            lean_b = HOME_DEG[J_BASE]; lean_e = HOME_DEG[J_ELBOW];   /* arm holds HOME */
#endif
#if REACH_ENABLE && HAS_WRIST && !SIMPLE_YAW
            /* wrist out of range for this look angle (e.g. looking steeply down at a close
               finger)? the elbow tilts the upper arm to cover what the wrist can't */
            {
                float w_need = tgt_phi - CAM_PITCH_OFFSET_DEG - lean_b - lean_e;
                float w_lo = lamp_cal[J_WRIST].min + 3.0f, w_hi = lamp_cal[J_WRIST].max - 3.0f;
                if (w_need < w_lo) lean_e -= (w_lo - w_need);
                if (w_need > w_hi) lean_e += (w_need - w_hi);
                lean_e = clampf(lean_e, lamp_cal[J_ELBOW].min, lamp_cal[J_ELBOW].max);
                for (int k = 0; k < 10 && head_z(lean_b, lean_e, w_need) < Z_MIN; k++)
                    lean_e += 0.1f * (reach_e - lean_e);          /* never into the table */
            }
#endif
#if SIMPLE_YAW
            /* glide: move a small fraction of the way every 10 ms -> continuous, smooth motion */
            yaw_glide += (tgt_yaw - yaw_glide) * (CTRL_DT / SY_GLIDE_S);
            want[J_YAW]   = yaw_glide;
#else
            want[J_YAW]   = tgt_yaw;
#endif
            want[J_BASE]  = lean_b;
            want[J_ELBOW] = lean_e;
        }
        break;
    }

    if (sprung) goto send;

    /* yaw, base, elbow first ... */
    slew(J_YAW, want[J_YAW] + test_off[J_YAW]);
    slew(J_BASE, want[J_BASE] + test_off[J_BASE]);
    slew(J_ELBOW, want[J_ELBOW] + test_off[J_ELBOW]);
    /* ... then the wrist aims the head using where base/elbow actually are now,
       so it cancels their motion (keeps the camera steady on the finger) */
#if SIMPLE_YAW
    if (st == LAMP_TRACK || st == LAMP_HOLD) want[J_WRIST] = HOME_DEG[J_WRIST];   /* head holds */
#else
    if ((st == LAMP_TRACK || st == LAMP_HOLD) && have_tgt)
        want[J_WRIST] = tgt_phi - CAM_PITCH_OFFSET_DEG - q[J_BASE] - q[J_ELBOW];
#endif
#if !HAS_WRIST
    want[J_WRIST] = WRIST_FIXED_DEG;          /* no wrist servo: head is fixed */
#endif
    slew(J_WRIST, want[J_WRIST] + test_off[J_WRIST]);

send:
    /* log pose for latency compensation */
    hist[hist_i].t = now_ms; memcpy(hist[hist_i].q, q, sizeof q);
    hist_i = (hist_i + 1) % HIST;

    for (int j = 0; j < NJ; j++)
        servo_write_deg(j, lamp_cal[j].offset + lamp_cal[j].sign * q[j]);
}