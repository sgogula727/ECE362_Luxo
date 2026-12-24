// i2c_touch.c - CAP1203 touch sensor over software (bit-banged) I2C.
//
// Software I2C so any two free pins work. Open drain, like real I2C:
//   "1" = release the pin (input) -> the pull-up makes it high
//   "0" = drive the pin low
// Register reads use a repeated start: START, addr+W, reg, START, addr+R, data, NACK, STOP.
#include "i2c_touch.h"
#include "config.h"
#include "camera.h"
#include <stdio.h>
#include "pico/stdlib.h"

static int last_touch = 0;

// pin = 1 (pull-up)
static void cap_release(uint pin) { gpio_set_dir(pin, GPIO_IN); }
// pin = 0
static void cap_low(uint pin)     { gpio_set_dir(pin, GPIO_OUT); }
// wait half a clock tick
static void cap_delay(void) { sleep_us(CAP_HALF_US); }

// clock high (waits if the chip holds it low)
static void cap_scl_high(void) {
    cap_release(CAP_SCL_PIN); // make scl high
    for (int t = 0; t < 1000 && !gpio_get(CAP_SCL_PIN); t++) sleep_us(1);   // check if its actually high // clock stretching
    cap_delay(); // delay to hold scl high, to register a start bit
}

// clock low, ready for the next bit
static void cap_scl_low(void) { cap_low(CAP_SCL_PIN); cap_delay(); }

// set up pins and reset the bus
__attribute__((unused)) static void cap_i2c_init(void) {
    gpio_init(CAP_SDA_PIN); gpio_init(CAP_SCL_PIN); // makr pins input 
    gpio_put(CAP_SDA_PIN, 0); gpio_put(CAP_SCL_PIN, 0);
    gpio_pull_up(CAP_SDA_PIN); gpio_pull_up(CAP_SCL_PIN);
    cap_release(CAP_SDA_PIN); cap_release(CAP_SCL_PIN);  
    for (int i = 0; i < 9; i++) { cap_scl_low(); cap_scl_high(); }   // bus recovery
    cap_low(CAP_SDA_PIN); cap_delay();  // SDA falls while SCL is high: START
    cap_scl_high();  // SCL is already high, so this just waits briefly
    cap_release(CAP_SDA_PIN); cap_delay(); // SDA rises while SCL is high: STOP, which resets every device to idle
}

// START: message begins
static void cap_start(void) {
    cap_release(CAP_SDA_PIN);
    cap_scl_high();
    cap_low(CAP_SDA_PIN); cap_delay();
    cap_scl_low();
}

// STOP: message ends
static void cap_stop(void) {
    cap_low(CAP_SDA_PIN); cap_delay();
    cap_scl_high();
    cap_release(CAP_SDA_PIN); cap_delay();
}

// send a byte; true if the chip ACKs
static bool cap_write_byte(uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        if (b & (1 << i)) cap_release(CAP_SDA_PIN); else cap_low(CAP_SDA_PIN);
        cap_scl_high();
        cap_scl_low();
    }
    cap_release(CAP_SDA_PIN);
    cap_scl_high();
    bool ack = !gpio_get(CAP_SDA_PIN);
    cap_scl_low();
    return ack;
}

// read a byte, then ACK or NACK
static uint8_t cap_read_byte(bool ack) {
    uint8_t b = 0;
    cap_release(CAP_SDA_PIN);
    for (int i = 0; i < 8; i++) {
        cap_scl_high();
        b = (b << 1) | gpio_get(CAP_SDA_PIN);
        cap_scl_low();
    }
    if (ack) cap_low(CAP_SDA_PIN); else cap_release(CAP_SDA_PIN);
    cap_scl_high();
    cap_scl_low();
    cap_release(CAP_SDA_PIN);
    return b;
}

// read a register (-1 = failed)
static int cap_read_reg(uint8_t reg) {
    cap_start();
    if (!cap_write_byte(CAP_ADDR << 1) || !cap_write_byte(reg)) { cap_stop(); return -1; }
    cap_start();                                     // repeated start
    if (!cap_write_byte((CAP_ADDR << 1) | 1)) { cap_stop(); return -1; }
    uint8_t v = cap_read_byte(false);
    cap_stop();
    return v;
}

// write a register
static void cap_write_reg(uint8_t reg, uint8_t val) {
    cap_start();
    if (cap_write_byte(CAP_ADDR << 1) && cap_write_byte(reg)) cap_write_byte(val);
    cap_stop();
}

// clear the old touch so a new one can show
static void cap_clear_int(void) {
    int c = cap_read_reg(0x00);
    if (c >= 0) cap_write_reg(0x00, c & 0xFE);
}

// find the chip and calibrate the pads
bool touch_init(void) {
#if TOUCH_ENABLE
    char msg[80];
    cap_i2c_init();
    int product = -1;
    for (int i = 0; i < 5 && product != 0x6D; i++) { product = cap_read_reg(0xFD); sleep_ms(10); }
    if (product != 0x6D) {
        snprintf(msg, sizeof msg, "Touch: CAP1203 not found (0xFD -> %d, expect 0x6D)\r\n", product);
        say(msg);
        return false;
    }
    cap_write_reg(0x1F, 0x6F);                       // sensitivity
    cap_write_reg(0x27, 0x07);                       // interrupts on pads 1-3
    cap_clear_int();
    sleep_ms(500);
    cap_write_reg(0x00, 0x00);                       // calibrate all three pads
    cap_write_reg(0x21, 0x07);
    cap_write_reg(0x26, 0x07);
    sleep_ms(2000);                                  // don't touch the pads during this
    cap_clear_int();
    say("Touch: CAP1203 ready (pad 1 = on/off, 2 = brighter, 3 = dimmer)\r\n");
    return true;
#else
    return false;
#endif
}

// return newly pressed pads (bit 0 = pad 1)
int touch_poll(void) {
    int touch = cap_read_reg(0x03);                  // which pads are touched now
    if (touch < 0) return 0;
    if (touch) cap_clear_int();
    int pressed = touch & ~last_touch;               // newly touched pads only
    last_touch = touch;
    return pressed;
}
