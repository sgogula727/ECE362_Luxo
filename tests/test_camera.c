// test_camera.c - camera only (PIO + SCCB + UART0 streaming). No servos, no ML.
//   pio run -e test_camera -t upload, then:  python tools/viewer.py
//
// Startup must show  4) PID=0x76 VER=0x73 MID=0x7FA2 ack=1, then the picture appears in
// the viewer with a cross in the middle.
// No viewer window = no pictures reach the laptop: check GP0 -> debugger RX first.
#include "pico/stdlib.h"
#include "config.h"
#include "camera.h"
#include "pio_camera.h"

static uint8_t gray[W * H];

static void draw_cross(uint8_t *g, int cx, int cy, int size, uint8_t v) {
    for (int d = -size; d <= size; d++) {
        int x = cx + d, y = cy + d;
        if (x >= 0 && x < W) g[cy * W + x] = v;
        if (y >= 0 && y < H) g[y * W + cx] = v;
    }
}

int main(void) {
    pc_link_init();
    sleep_ms(500);
    say("\r\nCAMERA TEST\r\n");
    if (!camera_init()) {
        say("No camera: check 3V3/GND, SIOD GP18, SIOC GP19 and their 4.7k pull-ups.\r\n");
        for (;;) tight_loop_contents();
    }
    camera_capture_init();
    pc_link_frame_init();
    say("6) Capturing frames: run tools/viewer.py\r\n");

    uint32_t next_check = 0;
    int bad = 0;
    for (;;) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if ((int32_t)(now - next_check) >= 0) { next_check = now + 1000; camera_check(now); }
        camera_freeze_if_due(now);
        if (!camera_capture(gray, NULL)) {
            if (++bad % 4 == 1) say("No frame in 500 ms: PCLK (GP10) / HREF (GP11) / VSYNC (GP12)?\r\n");
            continue;
        }
        bad = 0;
        draw_cross(gray, W / 2, H / 2, 8, 255);
        pc_link_send_frame(gray);
    }
}
