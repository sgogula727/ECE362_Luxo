// gpio_io.c - button, TFT signal output and lamp signal input.
#include <stdio.h>
#include "gpio_io.h"
#include "config.h"
#include "camera.h"
#include "pico/stdlib.h"

// ---- GP21 button (interrupt, debounced) ----
static volatile bool     btn_flag = false;
static volatile uint32_t btn_last = 0;

static void btn_irq(uint gpio, uint32_t events) {
    if (gpio != PIN_BUTTON) return;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    // any edge restarts the quiet time, so bounces on press AND release are ignored
    if ((events & GPIO_IRQ_EDGE_RISE) && now - btn_last > BUTTON_DEBOUNCE_MS) btn_flag = true;
    btn_last = now;
}

void button_init(void) {
    gpio_init(PIN_BUTTON);
    gpio_set_dir(PIN_BUTTON, GPIO_IN);
    gpio_disable_pulls(PIN_BUTTON);                  // the board already has a 10k pull-down
    gpio_set_irq_enabled_with_callback(PIN_BUTTON, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                       true, &btn_irq);
}

bool button_pressed(void) {
    if (!btn_flag) return false;
    btn_flag = false;
    return true;
}

// ---- GP17: lamp on/off -> the TFT board ----
void tft_signal_init(void) {
#if TFT_SIGNAL
    char msg[64];
    gpio_init(PIN_TFT_SIGNAL);
    gpio_set_dir(PIN_TFT_SIGNAL, GPIO_OUT);
    gpio_put(PIN_TFT_SIGNAL, 0);
    snprintf(msg, sizeof msg, "TFT signal: GP%d = HIGH while the lamp is on\r\n", PIN_TFT_SIGNAL);
    say(msg);
#endif
}

void tft_signal_set(bool on) {
#if TFT_SIGNAL
    gpio_put(PIN_TFT_SIGNAL, on);                    // 1 -> TFT board turns its display on
#else
    (void)on;
#endif
}

// ---- GP16: on/off from a separate touch board ----
static bool sig_state = false;     // accepted level of the signal
static int  sig_cnt = 0;           // polls in a row that disagree with sig_state

void lamp_signal_init(void) {
    gpio_init(PIN_LAMP_SIGNAL);
    gpio_set_dir(PIN_LAMP_SIGNAL, GPIO_IN);
    gpio_pull_down(PIN_LAMP_SIGNAL);   // wire unplugged / touch board off = lamp off
}

int lamp_signal_poll(void) {
    bool v = gpio_get(PIN_LAMP_SIGNAL);
    if (v == sig_state) { sig_cnt = 0; return -1; }
    if (++sig_cnt < 2) return -1;
    sig_cnt = 0;
    sig_state = v;
    return v;
}
