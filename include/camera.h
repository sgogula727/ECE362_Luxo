// camera.h - UART0 link to the laptop (through the debugger's UART bridge, GP0/GP1).
// Status text and camera pictures share this one port; tools/viewer.py shows both.
#ifndef CAMERA_H
#define CAMERA_H

#include <stdint.h>
#include <stdbool.h>

// Called while waiting for a picture to finish sending (main.c passes its control_tick,
// so the servo controller keeps running during long waits). NULL = just wait.
typedef void (*idle_fn_t)(void);

void pc_link_init(void);                  // UART0 at CAM_BAUD on GP0/GP1
void pc_link_set_idle(idle_fn_t fn);
void say(const char *s);                  // send text now
void say_safe(const char *s);             // send text, but never in the middle of a picture
int  pc_link_getc(void);                  // one received byte, or -1 if none

void pc_link_frame_init(void);            // claim the DMA channel for sending pictures
// Pack a 160x120 grayscale picture into a packet (AA 55 AA 55 + mode byte + pixels)
// and start sending it in the background with DMA. Returns right away; the next call
// waits for this one to finish first (two buffers: packing overlaps sending).
void pc_link_send_frame(const uint8_t *gray);

#endif
