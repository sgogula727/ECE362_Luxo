// test_touch.c - CAP1203 touch sensor test (I2C) + LEDs + TFT signal. No camera, no servos.
//   pio run -e test_touch -t upload, then:  pio device monitor -b 3000000
//
// Pad 1 = LEDs + GP17 (TFT signal) on/off, pad 2 = brighter, pad 3 = dimmer.
// Every touch is printed. Don't touch the pads during the 2.5 s calibration at startup.
#include <stdio.h>
#include "pico/stdlib.h"
#include "config.h"
#include "camera.h"
#include "i2c_touch.h"
#include "pwm_leds.h"
#include "gpio_io.h"

int main(void) {
    char msg[80];
    pc_link_init();
    sleep_ms(500);
    say("\r\nTOUCH TEST\r\n");
    tft_signal_init();
    leds_init();
    if (!touch_init()) {
        say("CAP1203 not found: check SDA GP20, SCL GP22, 3.3V, GND.\r\n");
        for (;;) tight_loop_contents();
    }
    bool on = false;
    int bright = BRIGHT_START;
    for (;;) {
        int pressed = touch_poll();
        if (pressed & PAD1) on = !on;
        if (on && (pressed & PAD2)) bright = bright + BRIGHT_STEP > 100 ? 100 : bright + BRIGHT_STEP;
        if (on && (pressed & PAD3)) bright = bright - BRIGHT_STEP < 10 ? 10 : bright - BRIGHT_STEP;
        if (pressed) {
            snprintf(msg, sizeof msg, "pads 0x%X -> lamp %s, brightness %d%%, GP17 = %d\r\n",
                     pressed, on ? "ON" : "OFF", bright, on);
            say(msg);
            tft_signal_set(on);
            led_rgb(on ? bright : 0, 100, 100, 100);
        }
        sleep_ms(TOUCH_POLL_MS);
    }
}
