// finger_track.h - follows the fingertip on EVERY camera frame, between model answers.
//
// The ML model answers only ~3-4 times a second, and each answer is ~0.3 s old. In between,
// this tracker keeps the fingertip: when the model finds the finger, it saves a small
// patch of the picture around it (the "template"); every new camera frame it looks for
// that patch again near where it was. That gives a fresh, only ~33 ms old fingertip
// position every frame. The next model answer replaces the patch (so it can't drift away
// for long), and with no model answer for TRK_MAX_MS it stops.
#ifndef FINGER_TRACK_H
#define FINGER_TRACK_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#if USE_ML && USE_TRACKER
// New patch around (x, y) in pic, the picture the model looked at (taken at pic_ms).
void track_anchor(const uint8_t *pic, uint32_t pic_ms, int x, int y);
// Find the patch in this frame (taken at frame_ms). true + its position if found.
bool track_update(const uint8_t *gray, uint32_t frame_ms, int *x, int *y);
void track_stop(void);
int  track_last_diff(void);       // how different the best match was (0-255 per pixel, for the log)
#endif

#endif
