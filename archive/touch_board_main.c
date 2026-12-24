// TOUCH BOARD (second RP2350B board, NOT the Proton running src/main.c)
// Not built by this PlatformIO project: put it in the touch board's own project as main.c.
//
// CAP1203 touch pads + 2 groups of RGB lamp LEDs.
//   Pad 1 = lamp on/off, pad 2 = brighter, pad 3 = dimmer.
// GP33 (STATUS_PIN) = HIGH while the lamp is on. Wire it to the Proton's GP16
// (and connect GND between the two boards): the Proton then wakes the arm when
// the lamp turns on and puts it to sleep when it turns off.

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"

#define I2C_PORT i2c1
#define SDA_PIN 14
#define SCL_PIN 15
#define CAP_ADDR 0x28

// RGB LEDs: long pin -> 3.3V, short pins -> resistor -> these GPIOs
// Group 1 (2 LEDs)
#define LED_R_PIN 16
#define LED_G_PIN 17
#define LED_B_PIN 18

// Group 2 (2 more LEDs, same wiring)
#define LED2_R_PIN 30
#define LED2_G_PIN 31
#define LED2_B_PIN 32

// Status pin: HIGH (3.3V) when lamp is ON, LOW (0V) when OFF -> Proton GP16
#define STATUS_PIN 33

// GP30+ only exist on the 48-pin RP2350B. GP33 needs at least 34 GPIOs
// (was "< 33", which would let a 33-GPIO build through without GP33).
#if NUM_BANK0_GPIOS <= STATUS_PIN
#error "This board build doesn't have GP30-GP33. Use the RP2350B (48-pin) board."
#endif

#define PWM_WRAP 999

#define COMMON_ANODE 1   // long pin on 3.3V

// White balance (0-100). Lower R if it looks pink, lower B if it looks blue.
#define R_SCALE 100
#define G_SCALE 100
#define B_SCALE 100

int read_reg(uint8_t reg)
{
    uint8_t value = 0;

    if (i2c_write_blocking(I2C_PORT, CAP_ADDR,
                           &reg, 1, true) != 1)
        return -1;

    if (i2c_read_blocking(I2C_PORT, CAP_ADDR,
                          &value, 1, false) != 1)
        return -1;

    return value;
}

void write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};

    i2c_write_blocking(I2C_PORT, CAP_ADDR,
                       data, 2, false);
}

void clear_int(void)
{
    int control = read_reg(0x00);

    if (control >= 0)
        write_reg(0x00, control & 0xFE);
}

static void led_write(uint pin, int level)
{
#if COMMON_ANODE
    level = (PWM_WRAP + 1) - level;   // inverted: pin high = LED off
#endif
    pwm_set_gpio_level(pin, level);
}

static void led_pin_init(uint pin)
{
    gpio_set_function(pin, GPIO_FUNC_PWM);

    uint slice = pwm_gpio_to_slice_num(pin);

    pwm_set_clkdiv(slice, 150.0f);   // 150 MHz / 150 = 1 MHz
    pwm_set_wrap(slice, PWM_WRAP);   // 1 MHz / 1000 = 1 kHz PWM
    led_write(pin, 0);               // start OFF
    pwm_set_enabled(slice, true);
}

void led_set(int brightness)
{
    int duty = brightness * brightness * (PWM_WRAP + 1) / 10000;   // 0..1000

    int r = duty * R_SCALE / 100;
    int g = duty * G_SCALE / 100;
    int b = duty * B_SCALE / 100;

    // Group 1
    led_write(LED_R_PIN, r);
    led_write(LED_G_PIN, g);
    led_write(LED_B_PIN, b);

    // Group 2
    led_write(LED2_R_PIN, r);
    led_write(LED2_G_PIN, g);
    led_write(LED2_B_PIN, b);
}

int main(void)
{
    stdio_init_all();

    // Status pin LOW first, so the Proton never sees "on" during startup
    gpio_init(STATUS_PIN);
    gpio_set_dir(STATUS_PIN, GPIO_OUT);
    gpio_put(STATUS_PIN, 0);

    sleep_ms(3000);

    // Set up PWM first so the LED is off during startup
    led_pin_init(LED_R_PIN);
    led_pin_init(LED_G_PIN);
    led_pin_init(LED_B_PIN);

    led_pin_init(LED2_R_PIN);
    led_pin_init(LED2_G_PIN);
    led_pin_init(LED2_B_PIN);

    // Set up I2C
    i2c_init(I2C_PORT, 100000);

    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);

    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    printf("\nLuxo Lamp\n");

    // Check sensor connection
    int product = -1;

    for (int i = 0; i < 5; i++)
    {
        product = read_reg(0xFD);

        if (product == 0x6D)
            break;

        sleep_ms(10);
    }

    if (product != 0x6D)
    {
        printf("CAP1203 not connected\n");

        while (true)
            sleep_ms(1000);
    }

    printf("CAP1203 connected\n");

    // Set up touch sensor
    write_reg(0x1F, 0x6F);
    write_reg(0x27, 0x07);
    clear_int();

    sleep_ms(500);

    // Calibrate all three pads
    write_reg(0x00, 0x00);
    write_reg(0x21, 0x07);
    write_reg(0x26, 0x07);

    sleep_ms(2000);
    clear_int();

    printf("Calibration: 0x%02X\n", read_reg(0x26));

    bool lamp_on = false;
    int brightness = 50;
    int last_touch = 0;

    printf("Touch the pads\n");

    while (true)
    {
        int touch = read_reg(0x03);

        if (touch < 0)
        {
            sleep_ms(200);
            continue;
        }

        if (touch)
            clear_int();

        int pressed = touch & ~last_touch;

        // Pad 1: ON/OFF -> also tells the Proton (GP33 -> Proton GP16)
        if (pressed & 0x01)
        {
            lamp_on = !lamp_on;
            gpio_put(STATUS_PIN, lamp_on);   // 1 = on: Proton wakes the arm
            printf("Lamp %s\n", lamp_on ? "ON" : "OFF");
        }

        // Pad 2: Brightness UP
        if (lamp_on && (pressed & 0x02))
        {
            brightness += 10;

            if (brightness > 100)
                brightness = 100;

            printf("Brightness: %d%%\n", brightness);
        }

        // Pad 3: Brightness DOWN
        if (lamp_on && (pressed & 0x04))
        {
            brightness -= 10;

            if (brightness < 10)
                brightness = 10;

            printf("Brightness: %d%%\n", brightness);
        }

        // Update LED
        if (lamp_on)
            led_set(brightness);
        else
            led_set(0);

        last_touch = touch;

        sleep_ms(20);
    }
}
