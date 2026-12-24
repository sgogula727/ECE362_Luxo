// finger_track.c - follows the fingertip on every camera frame (see finger_track.h).
//
// Matching: "zero-mean SAD". For each place the patch could be, add up how different
// every pixel is from the template, after taking out the difference in overall
// brightness (so the camera re-adjusting its exposure doesn't break the match). The
// place with the smallest total wins. Search is coarse (every 2nd pixel), then fine
// (the 8 neighbours of the best one): ~2-4 ms per frame.
#include "finger_track.h"

#if USE_ML && USE_TRACKER
#include <stdlib.h>
#include <limits.h>
#include <math.h>
#include "lamp_control.h"         // lamp_view_shift(): how far the lamp's turning moved the picture

#define P  TRK_PATCH_HALF
#define N  (2 * P)                // patch is N x N pixels, (x, y) = its centre

static uint8_t  tpl[N * N];       // the template
static int      tpl_sum;          // sum of its pixels (for the brightness difference)
static bool     active = false;
static float    tx, ty;           // where the patch was last found...
static uint32_t t_pos_ms;         // ...in the picture taken at this time
static uint32_t anchor_ms;        // picture time of the model answer that made the patch
static int      last_diff = 0;

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

void track_anchor(const uint8_t *pic, uint32_t pic_ms, int x, int y) {
    x = clampi(x, P, W - P);
    y = clampi(y, P, H - P);
    int sum = 0;
    for (int j = 0; j < N; j++)
        for (int i = 0; i < N; i++) {
            uint8_t v = pic[(y - P + j) * W + (x - P + i)];
            tpl[j * N + i] = v;
            sum += v;
        }
    // A blank patch (wall, desk) matches everywhere: don't track it
    int mean = sum / (N * N), dev = 0;
    for (int k = 0; k < N * N; k++) dev += abs(tpl[k] - mean);
    if (dev / (N * N) < TRK_MIN_CONTRAST) { active = false; return; }
    tpl_sum = sum;
    tx = (float)x; ty = (float)y;
    t_pos_ms = anchor_ms = pic_ms;
    active = true;
}

// Difference between the template and the patch centred at (cx, cy). Stops early once it
// is already worse than `best` (it can't win any more).
static int zsad(const uint8_t *g, int cx, int cy, int best) {
    const uint8_t *row0 = g + (cy - P) * W + (cx - P);
    int sum = 0;
    for (int j = 0; j < N; j++) {
        const uint8_t *r = row0 + j * W;
        for (int i = 0; i < N; i++) sum += r[i];
    }
    int off = (sum - tpl_sum) / (N * N);          // brightness difference, taken out below
    int sad = 0;
    for (int j = 0; j < N; j++) {
        const uint8_t *r = row0 + j * W, *t = tpl + j * N;
        for (int i = 0; i < N; i++) sad += abs((int)r[i] - (int)t[i] - off);
        if (sad >= best) return sad;
    }
    return sad;
}

bool track_update(const uint8_t *g, uint32_t frame_ms, int *x, int *y) {
    if (!active) return false;
    if ((int32_t)(frame_ms - anchor_ms) > TRK_MAX_MS) { active = false; return false; }  // no model answer for too long

    // Where it should be now: last position + how far the lamp's turning moved the picture
    float dx, dy;
    lamp_view_shift(t_pos_ms, frame_ms, &dx, &dy);
    int px = (int)lroundf(tx + dx), py = (int)lroundf(ty + dy);

    // Search radius grows with the time since the last position (the finger moves too)
    uint32_t age = frame_ms - t_pos_ms;
    int r = 4 + (int)(age * TRK_PX_PER_S / 1000u);
    if (r > TRK_SEARCH_MAX) r = TRK_SEARCH_MAX;
    int x0 = clampi(px - r, P, W - P), x1 = clampi(px + r, P, W - P);
    int y0 = clampi(py - r, P, H - P), y1 = clampi(py + r, P, H - P);

    int best = INT_MAX, bx = x0, by = y0;
    for (int yy = y0; yy <= y1; yy += 2)            // coarse: every 2nd pixel
        for (int xx = x0; xx <= x1; xx += 2) {
            int s = zsad(g, xx, yy, best);
            if (s < best) { best = s; bx = xx; by = yy; }
        }
    int cx = bx, cy = by;
    for (int yy = cy - 1; yy <= cy + 1; yy++)      // fine: the neighbours of the best one
        for (int xx = cx - 1; xx <= cx + 1; xx++) {
            if (xx < P || xx > W - P || yy < P || yy > H - P || (xx == cx && yy == cy)) continue;
            int s = zsad(g, xx, yy, best);
            if (s < best) { best = s; bx = xx; by = yy; }
        }

    last_diff = best / (N * N);
    if (last_diff > TRK_MAX_DIFF) { active = false; return false; }   // nothing like it nearby: lost
    tx = (float)bx; ty = (float)by; t_pos_ms = frame_ms;
    *x = bx; *y = by;
    return true;
}

void track_stop(void)       { active = false; }
int  track_last_diff(void)  { return last_diff; }
#endif
