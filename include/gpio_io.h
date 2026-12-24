// gpio_io.h - simple digital signals:
//   GP21 on-board button (input, interrupt)  : following on/off
//   GP17 TFT signal (output)                  : HIGH while the lamp is on -> the TFT board
//   GP16 lamp signal (input, LAMP_SIGNAL 1)   : on/off from a separate touch board
#ifndef GPIO_IO_H
#define GPIO_IO_H

#include <stdbool.h>

void button_init(void);
bool button_pressed(void);        // true once per press (debounced in the interrupt)

void tft_signal_init(void);       // LOW at startup, so the TFT board never sees "on" while we boot
void tft_signal_set(bool on);

void lamp_signal_init(void);
// Call every TOUCH_POLL_MS. Returns the new level (0/1) once a change has held for
// 2 polls (a glitch on the wire can't switch the lamp), otherwise -1.
int  lamp_signal_poll(void);

#endif
