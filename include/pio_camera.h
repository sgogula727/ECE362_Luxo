// pio_camera.h - OV7670 camera: start-up checks, settings, and picture capture with PIO + DMA.
#ifndef PIO_CAMERA_H
#define PIO_CAMERA_H

#include <stdint.h>
#include <stdbool.h>
#include "camera.h"         // idle_fn_t

// Power-up, numbered diagnostics 1) - 5), load the register settings, settle exposure.
// Returns false if the camera doesn't answer (the lamp then runs without the camera).
bool camera_init(void);

// Set up the PIO program and the capture DMA channel (after camera_init).
void camera_capture_init(void);

// Capture one 160x120 grayscale picture into gray (W*H bytes), flipped per
// CAM_FLIP_X/Y. idle() runs while waiting. Returns false if no picture came in 500 ms.
bool camera_capture(uint8_t *gray, idle_fn_t idle);

// Watchdog, once a second: reload our settings if the camera was reset by a glitch.
void camera_check(uint32_t now_ms);

// The lamp light changed: let auto exposure run again for RELEARN_MS.
void camera_relearn_exposure(void);
// Freeze exposure again once it has settled. Returns true if it froze just now.
bool camera_freeze_if_due(uint32_t now_ms);
// Exposure is still adjusting (don't trust the picture brightness yet)
bool camera_relearning(void);

#endif
