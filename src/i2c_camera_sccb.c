// SCCB for the OV7670, bit banged. basically i2c but the camera might not ack
// so hw i2c on the RP2350 would just abort, thats why its done by hand
// write addr 0x42, read 0x43 (0x21 7 bit)
// 0 = drive pin low, 1 = let go and the 4.7k pulls it up
#include "i2c_camera_sccb.h"
#include "config.h"
#include "pico/stdlib.h"

#define SCCB_W 0x42
#define SCCB_R 0x43
#define SCCB_HALF_US 5  // 100kHz, max is 400

// Drive the clock line low.
static inline void scl_low(void) { 
    gpio_set_dir(PIN_SCL, GPIO_OUT); 
}
// Drive the data line low.
static inline void sda_low(void) { 
    gpio_set_dir(PIN_SDA, GPIO_OUT); 
}
// Release the data line.
static inline void sda_rel(void) { 
    gpio_set_dir(PIN_SDA, GPIO_IN);
 }
// Wait one bus half-period.
static inline void dly(void) { 
    sleep_us(SCCB_HALF_US); 
}

// Release the clock line and allow for clock stretching.
static void scl_rel(void) {
    gpio_set_dir(PIN_SCL, GPIO_IN);
    // slave can stretch the clock, give it 1ms
    absolute_time_t t = make_timeout_time_us(1000);
    while (!gpio_get(PIN_SCL) && !time_reached(t)) tight_loop_contents();
}

// Initialize both bus lines with pull-ups.
void sccb_init(void) {
    gpio_init(PIN_SDA);
    gpio_put(PIN_SDA, 0);
    gpio_set_dir(PIN_SDA, GPIO_IN);
    gpio_pull_up(PIN_SDA);

    gpio_init(PIN_SCL);
    gpio_put(PIN_SCL, 0);
    gpio_set_dir(PIN_SCL, GPIO_IN);
    gpio_pull_up(PIN_SCL);
}

// Signal START by pulling SDA low while SCL is high.
static void sccb_start(void) {
    sda_rel();
    scl_rel();
    dly();
    sda_low(); dly();
    scl_low(); dly();
}

// Signal STOP by releasing SDA while SCL is high.
static void sccb_stop(void) {
    sda_low(); dly();
    scl_rel(); dly();
    sda_rel(); dly();
}

// Send one byte and sample its acknowledgement.
static int sccb_write_byte(uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        if (b & (1u << i)) sda_rel(); else sda_low();
        dly();
        scl_rel(); dly();
        scl_low();
    }

    sda_rel(); dly();  // 9th bit, dont care
    scl_rel(); dly();
    int ack = !gpio_get(PIN_SDA);
    scl_low(); dly();
    return ack;
}

// Read one byte and end it with a non-acknowledgement.
static uint8_t sccb_read_byte(void) {
    uint8_t b = 0;
    sda_rel();
    for (int i = 0; i < 8; i++) {
        dly();
        scl_rel(); dly();
        b = (b << 1) | (gpio_get(PIN_SDA) ? 1 : 0);
        scl_low();
    }

    sda_rel(); dly();  // NA = 1
    scl_rel(); dly();
    scl_low(); dly();
    return b;
}

// Write a value to a camera register.
int sccb_write(uint8_t reg, uint8_t val) {
    sccb_start();
    int a1 = sccb_write_byte(SCCB_W);
    int a2 = sccb_write_byte(reg);
    int a3 = sccb_write_byte(val);
    sccb_stop();
    sleep_ms(1);
    return a1 && a2 && a3;
}

// Read a camera register and optionally report acknowledgements.
uint8_t sccb_read(uint8_t reg, int *acked) {
    sccb_start();
    int a1 = sccb_write_byte(SCCB_W);
    int a2 = sccb_write_byte(reg);
    sccb_stop();
    dly();

    sccb_start();
    int a3 = sccb_write_byte(SCCB_R);
    uint8_t v = sccb_read_byte();
    sccb_stop();

    if (acked) *acked = a1 && a2 && a3;
    return v;
}
