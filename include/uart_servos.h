// uart_servos.h - 4 Feetech STS3215 bus servos on UART1 (GP24, 1 Mbaud, write-only),
// through the Waveshare bus servo driver.
#ifndef UART_SERVOS_H
#define UART_SERVOS_H

#include <stdint.h>

// Turn the servos on and move them SLOWLY to the pose lamp_control.c last commanded
// (call lamp_init() + lamp_control_step() first, so that is the sleep pose).
// Takes STARTUP_MS. With ENABLE_SERVOS 0 nothing is sent.
void servos_init(void);

// Send the latest command from lamp_control.c (one SYNC WRITE packet for all 4 servos).
// Call after every lamp_control_step().
void servos_send(uint32_t now_ms);

// Last time a command actually changed (the arm moving blurs the picture)
uint32_t servos_moved_ms(void);

// servo_write_deg() (called by lamp_control.c) is declared in lamp_control.h.

#endif
