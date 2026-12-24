// test_leds.c - RGB lamp LED test (PWM). Nothing else runs.
//   pio run -e test_leds -t upload
//
// MODE 1: white for 3 s, then red, green, blue for 1.5 s each, then white, forever.
//         Both LEDs must show the same color at every step.
// MODE 2: one color pin at a time for 3 s, so you can see which color each pin really is.
//         Watch the messages: pio device monitor -b 3000000
// If one color never lights: check that color's wire + resistor.
// If nothing lights: check the long pin (GP35 / GP36, or 3.3V with COMMON_ANODE 1).
#include <stdio.h>
#include "pico/stdlib.h"
#include "config.h"
#include "camera.h"
#include "pwm_leds.h"

#define MODE 1

int main(void) {
    char msg[80];
    pc_link_init();
    sleep_ms(500);
    say("\r\nLED TEST\r\n");
    leds_init();

#if MODE == 2
    const uint pins[6] = {LED_R_PIN, LED_G_PIN, LED_B_PIN, LED2_R_PIN, LED2_G_PIN, LED2_B_PIN};
    const char *names[6] = {"LED 1 red", "LED 1 green", "LED 1 blue",
                            "LED 2 red", "LED 2 green", "LED 2 blue"};
    for (;;) {
        for (int i = 0; i < 6; i++) {
            for (int k = 0; k < 6; k++) led_write(pins[k], k == i ? LED_PWM_WRAP + 1 : 0);
            snprintf(msg, sizeof msg, "PIN TEST: %d of 6: GP%u should be %s\r\n", i + 1, pins[i], names[i]);
            say(msg);
            sleep_ms(3000);
        }
        for (int k = 0; k < 6; k++) led_write(pins[k], 0);
        say("PIN TEST: all off, starting again\r\n");
        sleep_ms(2000);
    }
#else
    (void)msg;
    say("LED TEST: all on (white)\r\n");
    led_rgb(100, 100, 100, 100);
    sleep_ms(3000);
    for (;;) {
        say("LED TEST: red\r\n");   led_rgb(100, 100, 0, 0);       sleep_ms(1500);
        say("LED TEST: green\r\n"); led_rgb(100, 0, 100, 0);       sleep_ms(1500);
        say("LED TEST: blue\r\n");  led_rgb(100, 0, 0, 100);       sleep_ms(1500);
        say("LED TEST: white\r\n"); led_rgb(100, 100, 100, 100);   sleep_ms(3000);
    }
#endif
}
