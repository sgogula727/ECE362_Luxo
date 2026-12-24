// i2c_touch.h - CAP1203 capacitive touch sensor, 3 pads (software I2C on GP20 SDA / GP22 SCL).
//   Pad 1 = lamp on/off, pad 2 = brighter, pad 3 = dimmer (handled in main.c).
#ifndef I2C_TOUCH_H
#define I2C_TOUCH_H

#include <stdbool.h>

#define PAD1 0x01
#define PAD2 0x02
#define PAD3 0x04

// Finds and calibrates the sensor (~2.5 s; don't touch the pads meanwhile).
// Returns false if it isn't found (or TOUCH_ENABLE is 0).
bool touch_init(void);

// Call every TOUCH_POLL_MS. Returns the pads that were NEWLY touched since the last
// call (PAD1 | PAD2 | PAD3 bits), 0 if none.
int touch_poll(void);

#endif
