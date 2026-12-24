// camera.c - UART0 link to the laptop: status text + camera pictures.
//
// Pictures are sent by DMA (DMA channel -> UART0 TX FIFO, paced by DREQ_UART0_TX),
// so the CPU can capture and process the next picture while this one is going out.
// Packet format (tools/viewer.py and tools/capture.py depend on it):
//   AA 55 AA 55 | mode byte | pixels
//   mode 0 = 160x120, 8 bits/pixel (19,200 bytes)
//   mode 5 = 160x120, 4 bits/pixel, 2 pixels/byte (9,600 bytes)
// Raw UART writes are used on purpose: stdio's CR/LF translation would corrupt pictures.
#include "camera.h"
#include "config.h"
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/dma.h"

#define HDR 5                                   // 4 magic bytes + 1 mode byte
#define OUT_MAX (HDR + W * H)
#define MODE_GRAY8_160  0
#define MODE_GRAY4_160  5

static uint8_t   out[2][OUT_MAX];               // two send buffers (ping-pong)
static int       k = 0;                         // which buffer to fill next
static int       tx_ch = -1;                    // DMA channel (-1 = not set up yet)
static dma_channel_config tcfg;
static idle_fn_t idle = NULL;

void pc_link_init(void) {
    uart_init(uart0, CAM_BAUD);
    gpio_set_function(PIN_PC_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_PC_RX, GPIO_FUNC_UART);
}

void pc_link_set_idle(idle_fn_t fn) { idle = fn; }

void say(const char *s) { uart_puts(uart0, s); }

static void wait_send(void) {
    while (tx_ch >= 0 && dma_channel_is_busy(tx_ch)) {
        if (idle) idle();
    }
}

void say_safe(const char *s) {                  // don't mix text into a picture being sent
    wait_send();
    say(s);
}

int pc_link_getc(void) {
    return uart_is_readable(uart0) ? (int)(uint8_t)uart_getc(uart0) : -1;
}

void pc_link_frame_init(void) {
    tx_ch = dma_claim_unused_channel(true);
    tcfg = dma_channel_get_default_config(tx_ch);
    channel_config_set_transfer_data_size(&tcfg, DMA_SIZE_8);
    channel_config_set_read_increment(&tcfg, true);
    channel_config_set_write_increment(&tcfg, false);
    channel_config_set_dreq(&tcfg, DREQ_UART0_TX);
}

void pc_link_send_frame(const uint8_t *gray) {
    uint8_t *o = out[k];                        // not in use: the OTHER buffer may be sending
    o[0] = 0xAA; o[1] = 0x55; o[2] = 0xAA; o[3] = 0x55;
    int n = HDR;
#if PIXEL_BITS == 4
    o[4] = MODE_GRAY4_160;
    for (int i = 0; i < W * H; i += 2) {        // 2 pixels per byte
        int a = (gray[i] + 8) >> 4;     if (a > 15) a = 15;
        int b = (gray[i + 1] + 8) >> 4; if (b > 15) b = 15;
        o[n++] = (uint8_t)((a << 4) | b);
    }
#else
    o[4] = MODE_GRAY8_160;
    for (int i = 0; i < W * H; i++) o[n++] = gray[i];
#endif
    // Wait for the previous picture to finish, then send this one in the background
    wait_send();
    dma_channel_configure(tx_ch, &tcfg, &uart_get_hw(uart0)->dr, o, n, true);
    k ^= 1;
}
