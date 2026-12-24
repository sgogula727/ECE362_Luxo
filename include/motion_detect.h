// motion_detect.h - the old finger finder (frame differencing, no ML). Switched off
// (USE_MOTION 0): it can't see a finger that holds still. Kept for comparison.
#ifndef MOTION_DETECT_H
#define MOTION_DETECT_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#if USE_MOTION
void motion_reset(void);                          // forget old frames (the view changed)
bool find_hand(const uint8_t *g, int *hx, int *hy, int *size,
               bool have_last, float last_x, float last_y, bool only_near);
void motion_remember_frame(const uint8_t *g);     // clean copy for sharpening next frame
void motion_forget_frame(void);
void draw_motion(uint8_t *g);                     // gray dots = motion, white = chosen blob
#else
static inline void motion_reset(void) {}          // nothing to forget without the detector
#endif

#endif
