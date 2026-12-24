// ml_finger.c - model runner.
//
// The model (FOMO, 96x96 grayscale, labels "finger" and "hand") takes ~0.3 s per
// picture. Core 0 hands a COPY of a picture to core 1 and keeps going (camera,
// 100 Hz servo control, sending pictures); core 1 runs the model and hands the
// answer back. The two cores signal each other through the hardware FIFO: one
// word each way per picture.
#include "ml_finger.h"

#if USE_ML
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"       // 2nd core runs the model
#include "hardware/sync.h"        // __dmb(): make memory writes visible to the other core

static uint8_t  ml_img[W * H];                  // picture core 1 is working on
static ml_det_t ml_res[ML_MAX_DETS];            // core 1's answer
static uint32_t ml_img_start, ml_img_ms;        // when that picture was taken
static uint32_t ml_time_ms;                     // how long the model took
static bool     ml_busy = false;                // core 1 has a picture
static uint32_t ml_valid_after = 0;             // ignore answers for pictures older than this
static int      ml_answers = 0;

#if ML_ON_CORE1
static uint32_t core1_stack[4096];              // 16 KB stack for the model (default is only 2 KB)
static void core1_main(void) {
    for (;;) {
        multicore_fifo_pop_blocking();          // wait: "new picture in ml_img"
        __dmb();
        int n = ml_detect(ml_img, ml_res, ML_MAX_DETS, &ml_time_ms);
        __dmb();
        multicore_fifo_push_blocking((uint32_t)(n + 1));   // "done": n + 1 (0 = model error)
    }
}
#endif

void ml_start(void) {
#if ML_ON_CORE1
    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);
#endif
}

void ml_submit(const uint8_t *g, uint32_t start_ms, uint32_t ms) {
    if (ml_busy) return;
    memcpy(ml_img, g, sizeof ml_img);
    ml_img_start = start_ms; ml_img_ms = ms;
    ml_busy = true;
#if ML_ON_CORE1
    __dmb();
    multicore_fifo_push_blocking(1);
#endif
}

int ml_take(ml_det_t *d, uint32_t *start_ms, uint32_t *ms) {
    if (!ml_busy) return -1;
    int n;
#if ML_ON_CORE1
    if (!multicore_fifo_rvalid()) return -1;    // still working
    n = (int)multicore_fifo_pop_blocking() - 1;
    __dmb();
#else
    n = ml_detect(ml_img, ml_res, ML_MAX_DETS, &ml_time_ms);   // runs right here (~1/4 s)
#endif
    ml_busy = false;
    if (n < 0) return -1;                       // model error: treat as no answer
    if ((int32_t)(ml_img_start - ml_valid_after) < 0) return -1;   // picture from before a reset
    memcpy(d, ml_res, sizeof(ml_det_t) * n);
    *start_ms = ml_img_start; *ms = ml_img_ms;
    ml_answers++;
    return n;
}

void ml_forget(void) {
    ml_valid_after = to_ms_since_boot(get_absolute_time());
}

// Reduce the model's answer to ONE target.
//   Anything less sure than ML_CONF is ignored.
//   near_only (locked): the answer closest to the last fingertip, within ML_NEAR_PX;
//                       a fingertip beats a hand (the hand box center is not the tip).
//                       Nothing near: the surest answer anywhere, if >= ML_CONF_FAR.
//   otherwise         : the most confident fingertip; if none, the most confident hand.
bool ml_pick(const ml_det_t *d, int n, bool near_only, float lx, float ly, int *x, int *y) {
    int best = -1; float best_score = 0;
    for (int i = 0; i < n; i++) {
        if (d[i].conf < ML_CONF) continue;
        float bonus = (d[i].label == ML_FINGER) ? 1000.0f : 0.0f;
        float score;
        if (near_only) {
            float dx = d[i].x - lx, dy = d[i].y - ly, dist = sqrtf(dx * dx + dy * dy);
            if (dist > ML_NEAR_PX) continue;    // far away: maybe someone else (see below)
            score = bonus - dist;
        } else {
            score = bonus + d[i].conf;
        }
        if (best < 0 || score > best_score) { best = i; best_score = score; }
    }
    if (best < 0 && near_only) {                // nothing near: your hand probably moved fast.
        for (int i = 0; i < n; i++) {           // take the surest answer, if it's very sure
            if (d[i].conf < ML_CONF_FAR) continue;
            float score = ((d[i].label == ML_FINGER) ? 1000.0f : 0.0f) + d[i].conf;
            if (best < 0 || score > best_score) { best = i; best_score = score; }
        }
    }
    if (best < 0) return false;
    *x = (int)(d[best].x + 0.5f);
    *y = (int)(d[best].y + 0.5f);
    return true;
}

const uint8_t *ml_picture(void) { return ml_img; }
int      ml_answer_count(void) { return ml_answers; }
uint32_t ml_model_ms(void)     { return ml_time_ms; }
#endif
