// ml_finger.h - runs the Edge Impulse finger/hand model (lib/ei_model) on the RP2350's
// second core, and reduces its answer to one target.
#ifndef ML_FINGER_H
#define ML_FINGER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#if USE_ML
#include "ei_finger.h"            // ml_det_t, ML_FINGER, ML_HAND, ML_MAX_DETS

void ml_start(void);              // start core 1 (ML_ON_CORE1)
// Give core 1 this picture (copied), if it's free. start_ms/ms = when it was taken.
void ml_submit(const uint8_t *gray, uint32_t start_ms, uint32_t ms);
// A finished answer? Returns the number of detections (0 = nothing found) and when
// its picture was taken, or -1 if there is no new answer yet.
int  ml_take(ml_det_t *d, uint32_t *start_ms, uint32_t *ms);
// Forget answers for pictures taken before now (lamp/following just switched)
void ml_forget(void);
// Reduce the answer to ONE target (see ml_finger.c). Returns false if nothing usable.
bool ml_pick(const ml_det_t *d, int n, bool near_only, float lx, float ly, int *x, int *y);

// The picture the last answer was for (valid until the next ml_submit)
const uint8_t *ml_picture(void);

int      ml_answer_count(void);   // answers so far
uint32_t ml_model_ms(void);       // how long the model took last time
#endif

#endif
