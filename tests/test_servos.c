// test_servos.c - servo test (UART1), no camera needed.
//   pio run -e test_servos -t upload      (servo power on, hand on the power switch)
//
// Sleep pose -> home pose -> moves each joint +TEST_DEG and -TEST_DEG around home,
// one at a time, and prints what you should see (pio device monitor -b 3000000).
// Uses the real controller (lamp_control.c), so speed and joint limits apply.
#include <stdio.h>
#include "pico/stdlib.h"
#include "config.h"
#include "lamp_control.h"
#include "camera.h"
#include "uart_servos.h"

#define TEST_DEG 15.0f        // how far each joint moves from home (model deg)

static uint32_t next_ctrl_ms = 0;

// 100 Hz controller
static void control_tick(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    while ((int32_t)(now - next_ctrl_ms) >= 0) {
        lamp_control_step(next_ctrl_ms);
        servos_send(next_ctrl_ms);
        next_ctrl_ms += 10;
    }
}

static void run_for_ms(uint32_t ms) {
    uint32_t end = to_ms_since_boot(get_absolute_time()) + ms;
    while ((int32_t)(to_ms_since_boot(get_absolute_time()) - end) < 0) control_tick();
}

int main(void) {
    static const char *name[NJ] = { "YAW (ID 1)", "BASE (ID 2)", "ELBOW (ID 3)", "WRIST (ID 4)" };
    static const char *plus[NJ] = { "head turns to the lamp's LEFT",
                                    "lower arm tilts BACK / up",
                                    "upper arm rotates UP",
                                    "head tilts UP" };
    char msg[96];
    pc_link_init();
    sleep_ms(500);
    say("\r\nSERVO TEST\r\n");
#if !ENABLE_SERVOS
    say("ENABLE_SERVOS is 0 in config.h: nothing will move. Set it to 1.\r\n");
#endif
    say("Moving SLOWLY to the SLEEP pose...\r\n");
    lamp_init();
    lamp_control_step(to_ms_since_boot(get_absolute_time()));
    servos_init();
    next_ctrl_ms = to_ms_since_boot(get_absolute_time());

    lamp_wake();
    say("Moving to the HOME pose...\r\n");
    uint32_t t0 = to_ms_since_boot(get_absolute_time());
    while (lamp_state() != LAMP_SEARCH &&
           to_ms_since_boot(get_absolute_time()) - t0 < 15000) control_tick();
    say(lamp_state() == LAMP_SEARCH ? "At HOME.\r\n" : "HOME not reached in 15 s (joint limit?)\r\n");
    run_for_ms(2000);

    for (int j = 0; j < NJ; j++) {
        snprintf(msg, sizeof msg, "\r\n%s +%d deg: expect %s\r\n", name[j], (int)TEST_DEG, plus[j]);
        say(msg);
        lamp_test_offset(j, +TEST_DEG); run_for_ms(2500);
        lamp_test_offset(j, 0);         run_for_ms(2000);
        snprintf(msg, sizeof msg, "%s -%d deg: expect the OPPOSITE\r\n", name[j], (int)TEST_DEG);
        say(msg);
        lamp_test_offset(j, -TEST_DEG); run_for_ms(2500);
        lamp_test_offset(j, 0);         run_for_ms(2000);
    }
    say("\r\nServo test done. Holding HOME. Press reset to run again.\r\n");
    for (;;) control_tick();
}
