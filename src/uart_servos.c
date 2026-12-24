

#include <math.h>
#include "uart_servos.h"
#include "config.h"
#include "lamp_control.h"
#include "pico/stdlib.h"
#include "hardware/uart.h"      
#define STS_WRITE  0x03     // write data into a  servo's memory
#define STS_SYNC_WRITE 0x83     // write the same address in all 4 servos 

// Addresses in the servo's memory table 
#define STS_TORQUE_EN  0x28     
#define STS_ACC 0x29     
#define STS_GOAL_POS  0x2A     
#define STS_GOAL_SPEED 0x2E    

static const uint8_t servo_ids[NJ] = { ID_YAW, ID_BPITCH, ID_ELBOW, ID_WPITCH };
static int servo_raw[NJ]  = { 2048, 2048, 2048, 2048 };   
static int servo_sent[NJ] = { 2048, 2048, 2048, 2048 };   
                                
static uint32_t arm_moved_ms = 0;                


// Send one command to one servo over UART.
static void sts_write(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len) {
  
    uint8_t pkt[16];
    int n = 0;
    pkt[n++] = 0xFF; pkt[n++] = 0xFF;    // header
    pkt[n++] = id;         // which servo
    pkt[n++] = len + 3;                  // Lngth = data + INSTR + ADDR + CHECKSUM
    pkt[n++] = STS_WRITE;                // instruction
    pkt[n++] = addr;                     // where in the servo's memory
    for (int i = 0; i < len; i++) pkt[n++] = data[i];

   
    uint8_t sum = 0;
    for (int i = 2; i < n; i++) sum += pkt[i];
    pkt[n++] = (uint8_t)~sum;

    
    uart_write_blocking(SERVO_UART, pkt, n);
    sleep_us(200);                     
}

// Send one UART packet that moves all 4 servos at the same time.
 static void servos_move_all(const uint8_t ids[4], const int pos[4]) {
    uint8_t pkt[4 + 3 + 4 * 3 + 1];
    int n = 0;
    pkt[n++] = 0xFF; pkt[n++] = 0xFF;    // header
    pkt[n++] = 0xFE;                     // broadcast: every servo reads this packet
    pkt[n++] = (2 + 1) * 4 + 4;          // LEN = (data_len + 1) * N + 4
    pkt[n++] = STS_SYNC_WRITE;
    pkt[n++] = STS_GOAL_POS;             // start address
    pkt[n++] = 2;                        // bytes per servo
    for (int i = 0; i < 4; i++) {
        int p = pos[i] < 0 ? 0 : (pos[i] > 4095 ? 4095 : pos[i]);
        pkt[n++] = ids[i];               // this servo's ID, then its 2 position bytes
        pkt[n++] = (uint8_t)(p & 0xFF);  // UART sends bytes, so split the 12-bit number:
        pkt[n++] = (uint8_t)(p >> 8);    //   low byte first, then high (2048 -> 00 08)
    }
    uint8_t sum = 0;
    for (int i = 2; i < n; i++) sum += pkt[i];
    pkt[n++] = (uint8_t)~sum;
    uart_write_blocking(SERVO_UART, pkt, n);   // one UART transfer moves the whole arm
}

// Tell every servo how fast to move.
 static void servos_set_speed_acc(int speed, uint8_t acc) {
    for (int i = 0; i < NJ; i++) {
        uint8_t sp[2] = { (uint8_t)(speed & 0xFF), (uint8_t)(speed >> 8) };
        sts_write(servo_ids[i], STS_ACC, &acc, 1);
        sts_write(servo_ids[i], STS_GOAL_SPEED, sp, 2);
    }
}


void servo_write_deg(int joint, float deg) {
    if (joint < 0 || joint >= NJ) return;
    int raw = (int)lroundf(2048.0f + (deg - 90.0f) * STEPS_PER_DEG);
    servo_raw[joint] = raw < 0 ? 0 : (raw > 4095 ? 4095 : raw);
}

void servos_init(void) {
#if ENABLE_SERVOS
    uart_init(SERVO_UART, SERVO_BAUD);             // turn on UART1 
    // GP24 up to UART1 TX
    gpio_set_function(PIN_SERVO_TX, (PIN_SERVO_TX % 4 == 2) ? GPIO_FUNC_UART_AUX : GPIO_FUNC_UART);
    sleep_ms(100);                                

    
    servos_set_speed_acc(STARTUP_SPEED, SERVO_ACC_START);
    for (int i = 0; i < NJ; i++) {                 // one UART packet per servo: torque on
        uint8_t on = 1;
        sts_write(servo_ids[i], STS_TORQUE_EN, &on, 1);
    }
    servos_move_all(servo_ids, servo_raw);         // one UART packet
    sleep_ms(STARTUP_MS);
    // full speed; acceleration = SERVO_ACC_TRACK with the simple or spring controller,
    // 0 = no ramp with the old one (it limits acceleration itself)
    servos_set_speed_acc(0, (CTRL_SIMPLE || CTRL_SPRING) ? SERVO_ACC_TRACK : 0);
#endif
    for (int i = 0; i < NJ; i++) servo_sent[i] = servo_raw[i];
}

// Send the newest servo positions over UART 
void servos_send(uint32_t now_ms) {
    bool moved = false;
    for (int i = 0; i < NJ; i++) {
        int d = servo_raw[i] - servo_sent[i];
        if (d > 1 || d < -1) moved = true;
        servo_sent[i] = servo_raw[i];
    }
#if ENABLE_SERVOS
    if (moved) arm_moved_ms = now_ms;    
    servos_move_all(servo_ids, servo_raw);
#else
    (void)moved;                        
    (void)now_ms;
#endif
}

uint32_t servos_moved_ms(void) { return arm_moved_ms; }
