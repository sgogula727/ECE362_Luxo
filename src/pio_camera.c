// OV7670 camera (18 pin, no FIFO), QQVGA 160x120 YUV422
// XCLK is PWM on GP15 (25MHz), registers go over SCCB (i2c_camera_sccb.c)
// PIO (ov7670.pio) waits for VSYNC, then reads 320 bytes per HREF on PCLK
// syncing every line means a missed edge only wrecks that line
// DMA moves it into frame[], then we keep only the Y bytes for grayscale
#include <stdio.h>
#include "pio_camera.h"
#include "config.h"
#include "i2c_camera_sccb.h"
#include "camera.h"
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "ov7670.pio.h"

#define FRAME_BYTES (W * H * 2)

static uint32_t frame[FRAME_BYTES / 4];  // raw YUYV
static bool cam_ok = false;
static uint32_t cam_lock_at_ms = 0;  // when to refreeze exposure, 0 = already frozen

static PIO pio = pio0;
static uint sm = 0, offset = 0;
static int ch = -1;  // dma channel
static dma_channel_config cfg;

// quick checks that the camera has power + clock before trying SCCB

// count pin changes over n reads
static int count_toggles(uint pin, int samples) {
    int t = 0, last = gpio_get(pin);
    for (int i = 0; i < samples; i++) {
        int v = gpio_get(pin);
        if (v != last) { t++; last = v; }
    }
    return t;
}

// same but over some ms
static int count_toggles_ms(uint pin, int ms) {
    int t = 0, last = gpio_get(pin);
    absolute_time_t end = make_timeout_time_ms(ms);
    while (!time_reached(end)) {
        int v = gpio_get(pin);
        if (v != last) { t++; last = v; }
    }
    return t;
}

// XCLK = 150MHz / (XCLK_WRAP + 1)
// if the picture has stripes its probably PCLK edges getting lost on noisy wires
static void xclk_init(void) {
    gpio_set_function(PIN_XCLK, GPIO_FUNC_PWM);
    gpio_set_drive_strength(PIN_XCLK, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(PIN_XCLK, GPIO_SLEW_RATE_FAST);
    uint slice = pwm_gpio_to_slice_num(PIN_XCLK);
    pwm_set_clkdiv(slice, 1.0f);
    pwm_set_wrap(slice, XCLK_WRAP);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(PIN_XCLK), (XCLK_WRAP + 1) / 2);  // 50% duty
    pwm_set_enabled(slice, true);
}

// register settings for QQVGA YUV422
static const uint8_t cam_regs[][2] = {
    {0x11, 0x00},  // CLKRC, no divide so frames are faster
    {0x12, 0x00},  // COM7 yuv
    {0x0C, 0x04},  // COM3 DCW on
    {0x3E, 0x1A},  // COM14 pclk /4, manual scaling
    {0x70, 0x3A},  // XSC
    {0x71, 0x35},  // YSC
    {0x72, 0x22},  // downsample by 4 both ways
    {0x73, 0xF2},  // pclk div /4
    {0xA2, 0x02},  // pclk delay
    {0x17, 0x16},  // HSTART
    {0x18, 0x04},  // HSTOP
    {0x32, 0xA4},  // HREF
    {0x19, 0x02},  // VSTRT
    {0x1A, 0x7A},  // VSTOP
    {0x03, 0x0A},  // VREF
    {0x3A, 0x04},  // TSLB, YUYV order
    {0x15, 0x20},  // COM10, no pclk during hblank
    {0x40, 0xC0},  // COM15 full 00-FF range
    {0x13, 0xE7},  // COM8 fast auto exposure at startup
    // color matrix
    {0x4F, 0x80}, {0x50, 0x80}, {0x51, 0x00},
    {0x52, 0x22}, {0x53, 0x5E}, {0x54, 0x80},
    {0x58, 0x9E},  // matrix signs
    {0x3D, 0xC0},  // COM13 gamma + uv auto sat
    {0x41, 0x38},  // COM16 awb gain, edge/denoise
    // brightness stuff
    {0x24, 0x95},  // AEW upper target
    {0x25, 0x33},  // AEB lower target
    {0x26, 0xE3},  // VPT fast zone
    {0x14, 0x38},  // COM9 max gain 16x
    {0x55, BRIGHTNESS},
    {0x56, 0x48},  // contrast, bumped a bit
};

// start camera, check ID, load settings
bool camera_init(void) {
    char msg[96];

    // power up: PWDN low, hold reset, start clock, release reset
    gpio_init(PIN_PWDN);  
    gpio_set_dir(PIN_PWDN,  GPIO_OUT); 
    gpio_put(PIN_PWDN, 0);
    gpio_init(PIN_RESET); 
    gpio_set_dir(PIN_RESET, GPIO_OUT); 
    gpio_put(PIN_RESET, 0);

    xclk_init();
    sleep_ms(10);
    gpio_put(PIN_RESET, 1);
    sleep_ms(100);  // needs at least 1ms

    // 1: is XCLK actually coming out
    int xt = count_toggles(PIN_XCLK, 2000);
    snprintf(msg, sizeof msg, "1) XCLK toggles: %d (expect hundreds; 0 = no clock)\r\n", xt);
    say(msg);

    // 2: is the camera alive (pclk/vsync run on their own after reset)
    gpio_init(PIN_PCLK);  
    gpio_set_dir(PIN_PCLK,  GPIO_IN);
    gpio_init(PIN_VSYNC); 
    gpio_set_dir(PIN_VSYNC, GPIO_IN);
    gpio_init(PIN_HREF);  
    gpio_set_dir(PIN_HREF,  GPIO_IN);
    int pt = count_toggles_ms(PIN_PCLK, 10);
    int vt = count_toggles_ms(PIN_VSYNC, 300);
    snprintf(msg, sizeof msg, "2) PCLK toggles in 10ms: %d (expect 1000s), VSYNC in 300ms: %d (expect ~8)\r\n", pt, vt);
    say(msg);

    // 3: SCCB
    sccb_init();
    sleep_ms(10);
    snprintf(msg, sizeof msg, "3) Bus idle: SDA=%d SCL=%d (expect 1 1)\r\n",
             gpio_get(PIN_SDA), gpio_get(PIN_SCL));
    say(msg);

    int ack_pid = 0, ack_ver = 0;
    uint8_t pid = sccb_read(0x0A, &ack_pid);
    uint8_t ver = sccb_read(0x0B, &ack_ver);
    uint8_t midh = sccb_read(0x1C, NULL);
    uint8_t midl = sccb_read(0x1D, NULL);
    snprintf(msg, sizeof msg, "4) PID=0x%02X VER=0x%02X MID=0x%02X%02X ack=%d (expect 76 73 7FA2)\r\n",
             pid, ver, midh, midl, ack_pid && ack_ver);
    say(msg);

    if (pid != 0x76) {
        say("Camera ID not read: no camera. Servos + touch pads only.\r\n");
        return false;
    }

    sccb_write(0x12, 0x80);  // register reset
    sleep_ms(100);
    for (size_t i = 0; i < sizeof(cam_regs) / 2; i++)
        sccb_write(cam_regs[i][0], cam_regs[i][1]);
    sleep_ms(300);  // ~10 frames to settle

    // give auto exposure time to find the right brightness
    sleep_ms(3000);
#if LOCK_EXPOSURE
    sccb_write(0x14, 0x39);  // freeze it
    sccb_write(0x13, 0xE5);  // COM8: same, but auto white balance OFF (bit 1) -> colour gains frozen too
    say("Exposure + white balance locked\r\n");
#else
    sccb_write(0x13, 0x27);  // slow auto so it doesnt pump
    say("Exposure set to smooth auto\r\n");
#endif

    int ok = 0;
    uint8_t com7 = sccb_read(0x12, &ok);
    snprintf(msg, sizeof msg, "5) Configured. COM7 readback=0x%02X (expect 00)\r\n", com7);
    say(msg);
    cam_ok = true;
    return true;
}

// PIO + DMA setup
void camera_capture_init(void) {
    pio_gpio_init(pio, PIN_PCLK);
    pio_gpio_init(pio, PIN_HREF);
    pio_gpio_init(pio, PIN_VSYNC);
    offset = pio_add_program(pio, &ov7670_cap_program);
    ov7670_cap_program_init(pio, sm, offset, PIN_D0);

    // dma from pio rx fifo into frame
    ch = dma_claim_unused_channel(true);
    cfg = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio, sm, false));
}

// wait for dma, abort if it takes too long
static bool wait_frame(uint32_t timeout_ms, idle_fn_t idle) {
    absolute_time_t end = make_timeout_time_ms(timeout_ms);
    while (dma_channel_is_busy(ch)) {
        if (time_reached(end)) { dma_channel_abort(ch); return false; }
        if (idle) idle();
    }
    return true;
}

// grab one frame as grayscale
bool camera_capture(uint8_t *gray, idle_fn_t idle) {
    // restart pio every frame so errors dont carry over
    pio_sm_set_enabled(pio, sm, false);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_restart(pio, sm);
    pio_sm_exec(pio, sm, pio_encode_jmp(offset));
    dma_channel_configure(ch, &cfg, frame, &pio->rxf[sm], FRAME_BYTES / 4, true);
    pio_sm_set_enabled(pio, sm, true);
    pio_sm_put_blocking(pio, sm, H - 1);      // lines - 1
    pio_sm_put_blocking(pio, sm, W * 2 - 1);  // bytes per line - 1
    if (!wait_frame(500, idle)) return false;

    // only keep Y
    const uint8_t *yuyv = (const uint8_t *)frame;
    for (int i = 0; i < W * H; i++) gray[i] = yuyv[2 * i + Y_OFFSET];
#if CAM_FLIP_X || CAM_FLIP_Y
    for (int y = 0; y < (CAM_FLIP_Y ? H / 2 : H); y++)
        for (int x = 0; x < (CAM_FLIP_Y ? W : W / 2); x++) {
            int x2 = CAM_FLIP_X ? W - 1 - x : x, y2 = CAM_FLIP_Y ? H - 1 - y : y;
            uint8_t t = gray[y * W + x]; gray[y * W + x] = gray[y2 * W + x2]; gray[y2 * W + x2] = t;
        }
#endif
    return true;
}

// watchdog stuff
// a power/gnd glitch resets the camera back to VGA and we get grey stripes forever,
// so check one of our registers and reload everything if it changed
static void camera_reload(uint32_t now_ms) {
    sccb_write(0x12, 0x80);  // reset first
    sleep_ms(5);
    for (size_t i = 0; i < sizeof(cam_regs) / 2; i++)
        sccb_write(cam_regs[i][0], cam_regs[i][1]);
#if LOCK_EXPOSURE
    cam_lock_at_ms = now_ms + 3000;  // settle, then freeze
#else
    (void)now_ms;
    sccb_write(0x13, 0x27);
#endif
}

void camera_check(uint32_t now_ms) {
    int ack = 0;
    uint8_t v = sccb_read(0x3E, &ack);  // COM14, we set 0x1A (default 0x0E)
    if (!ack) { say("Camera not answering on SCCB (GP18/19, power?)\r\n"); return; }
    if (v != 0x1A) {
        char m[80];
        snprintf(m, sizeof m, "Camera was reset (COM14=0x%02X). Reloading settings\r\n", v);
        say(m);
        camera_reload(now_ms);
    }
}

// exposure stays frozen so brightness is steady. when the lamp changes,
// turn auto back on for a bit then freeze again
void camera_relearn_exposure(void) {
#if LOCK_EXPOSURE
    if (!cam_ok) return;
    sccb_write(0x14, 0x38);  // auto back on
    sccb_write(0x13, 0xE7);  // COM8: auto white balance back on too
    cam_lock_at_ms = to_ms_since_boot(get_absolute_time()) + RELEARN_MS;
#endif
}

// freeze once the timer is up
bool camera_freeze_if_due(uint32_t now_ms) {
    if (cam_lock_at_ms && (int32_t)(now_ms - cam_lock_at_ms) >= 0) {
        sccb_write(0x14, 0x39);  // freeze exposure/gain
        sccb_write(0x13, 0xE5);  // COM8: freeze white balance too (AWB bit 1 off)
        cam_lock_at_ms = 0;
        return true;
    }
    return false;
}

// true if a freeze is still pending
bool camera_relearning(void) { return cam_lock_at_ms != 0; }