// pwm_leds.h - the lamp's two RGB LEDs (PWM, 150 kHz). LED 2 always shows the same color as LED 1.
#ifndef PWM_LEDS_H
#define PWM_LEDS_H

#include <stdbool.h>
#include "pico/types.h"

void leds_init(void);                     // all 6 color pins (off) + the 2 GPIO grounds

// percent = brightness 0-100, cr/cg/cb = color in % (e.g. 100,100,100 = white).
// Returns true if the light actually changed.
bool led_rgb(int percent, int cr, int cg, int cb);

// Low level (tests): set one color pin to level 0..LED_PWM_WRAP+1
void led_write(uint pin, int level);

#endif
