// ei_finger.h - C interface to the Edge Impulse finger/hand model (FOMO, 96x96 grayscale).
// main.c is plain C, the Edge Impulse SDK is C++: this header is the bridge between them.
#ifndef EI_FINGER_H
#define EI_FINGER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ML_SRC_W   160          // size of the camera picture we pass in
#define ML_SRC_H   120
#define ML_FINGER  0            // label numbers (same order as in Edge Impulse)
#define ML_HAND    1
#define ML_MAX_DETS 10

typedef struct {
    int   label;                // ML_FINGER or ML_HAND
    float x, y;                 // center, in 160x120 picture pixels
    float conf;                 // 0..1 how sure the model is
} ml_det_t;

// Runs the model on one 160x120 grayscale picture.
// Writes up to max detections into out and returns how many (0 = nothing found),
// or -1 if the model failed. *time_ms = how long it took (can be NULL).
int ml_detect(const uint8_t *gray160x120, ml_det_t *out, int max, uint32_t *time_ms);

#ifdef __cplusplus
}
#endif
#endif
