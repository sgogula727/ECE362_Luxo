// pwm_leds.c - RGB lamp LEDs driven by PWM.
//
// 150 kHz PWM (150 MHz / 1000): at 1 kHz the camera saw the LED blinking as
// dark/bright stripes across the picture.
// Brightness uses a squared curve, because the eye sees light non-linearly.
#include "pwm_leds.h"
#include "config.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"

static int lit_r = -1, lit_g = -1, lit_b = -1;      // what the LEDs show now

void led_write(uint pin, int level) {
#if COMMON_ANODE
    level = (LED_PWM_WRAP + 1) - level;              // inverted: pin high = LED off
#endif
    pwm_set_gpio_level(pin, level);
}

static void led_pin_init(uint pin) {
    gpio_init(pin);                                  // OFF level first, so it's dark at boot
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, COMMON_ANODE ? 1 : 0);
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_set_clkdiv(slice, 1.0f);                     // 150 MHz
    pwm_set_wrap(slice, LED_PWM_WRAP);               // 150 kHz PWM
    led_write(pin, 0);
    pwm_set_enabled(slice, true);
    gpio_set_function(pin, GPIO_FUNC_PWM);
}

// GPIO used as GND for an LED's long pin: output LOW, strongest drive.
static void led_gnd_init(int pin) {
    if (pin < 0) return;
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_put(pin, COMMON_ANODE ? 1 : 0);             // LOW = ground (HIGH = 3.3V if common anode)
}

void leds_init(void) {
    led_pin_init(LED_R_PIN);
    led_pin_init(LED_G_PIN);
    led_pin_init(LED_B_PIN);
    led_pin_init(LED2_R_PIN);
    led_pin_init(LED2_G_PIN);
    led_pin_init(LED2_B_PIN);
    led_gnd_init(LED_GND_PIN);
    led_gnd_init(LED2_GND_PIN);
}

bool led_rgb(int percent, int cr, int cg, int cb) {
    int duty = percent * percent * (LED_PWM_WRAP + 1) / 10000;   // perceptual curve, 0..1000
    int r = duty * cr / 100 * R_SCALE / 100;
    int g = duty * cg / 100 * G_SCALE / 100;
    int b = duty * cb / 100 * B_SCALE / 100;
    if (r == lit_r && g == lit_g && b == lit_b) return false;
    lit_r = r; lit_g = g; lit_b = b;
    led_write(LED_R_PIN, r);
    led_write(LED_G_PIN, g);
    led_write(LED_B_PIN, b);
    led_write(LED2_R_PIN, r);                        // second LED mirrors the first
    led_write(LED2_G_PIN, g);
    led_write(LED2_B_PIN, b);
    return true;
}
