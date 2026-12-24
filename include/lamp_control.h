/*
 * lamp_control.h - interface for lamp_control.c (finger-tracking controller)
 *
 * Joint angles are "model degrees" (see lamp_control.c):
 *   yaw   : turn about the vertical axis, + = turn to the lamp's LEFT (seen from above)
 *   base  : lower arm angle from horizontal-forward, + = up/back (90 = straight up)
 *   elbow : upper arm angle relative to the lower arm, + = rotates up
 *   wrist : head angle relative to the upper arm, + = tilts up
 *   head pitch phi = base + elbow + wrist (0 = looking level, negative = looking down)
 */
#ifndef LAMP_CONTROL_H
#define LAMP_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

#define NJ 4
enum { J_YAW = 0, J_BASE = 1, J_ELBOW = 2, J_WRIST = 3 };   /* servo ID = index + 1 */

typedef enum {
    LAMP_SLEEP,     /* folded, not tracking */
    LAMP_WAKING,    /* moving sleep -> home */
    LAMP_HOMING,    /* moving back to home after the finger was lost */
    LAMP_SEARCH,    /* at home, waiting for a finger */
    LAMP_TRACK,     /* following the finger */
    LAMP_HOLD,      /* finger briefly lost: hold the last target */
} lamp_state_t;

/* One detection from the camera. Fingertip pixel = (cx + vx, cy + vy). */
typedef struct {
    bool     valid;     /* false = nothing detected this frame */
    float    cx, cy;    /* pixel, x right, y down */
    float    vx, vy;    /* offset to the fingertip (0 if cx,cy already is the tip) */
    uint32_t t_ms;      /* time the frame was captured (0 = use LATENCY_MS) */
} vision_meas_t;

void          lamp_init(void);
void          lamp_wake(void);
void          lamp_sleep(void);
lamp_state_t  lamp_state(void);
const float  *lamp_joint_cmd_deg(void);   /* current commanded model angles [NJ] */
void          lamp_test_offset(int joint, float deg);  /* servo test: offset one joint's target */

void lamp_vision_update(const vision_meas_t *m, uint32_t now_ms);
/* How far (pixels) a still object moved in the picture between two picture times, because
   the lamp turned (yaw) and tilted (head pitch) in between. Uses the pose history (~1.28 s). */
void lamp_view_shift(uint32_t t_from_ms, uint32_t t_to_ms, float *dx, float *dy);
void lamp_control_step(uint32_t now_ms);  /* call at exactly CTRL_HZ (100 Hz) */

/* Provided by uart_servos.c: command servo `joint` to `deg` servo degrees.
   Servo degrees: 90 = raw position 2048 (the middle), 360 deg = 4096 steps. */
void servo_write_deg(int joint, float deg);

#endif
