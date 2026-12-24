// motion_detect.c - the old finger finder: MOTION (three-frame difference), no ML.
// Switched off (USE_MOTION 0 in config.h): a finger that holds still disappears.
//   1) Average the image into a 40x30 grid of 4x4 cells (removes pixel noise)
//   2) A cell is "moving" only if it changed between frames 1->2 AND 2->3.
//      That keeps where the hand IS (frame 2) and drops the "ghost" where it was.
//   3) Too many changed cells = the camera moved or the light changed -> ignore
//   4) Group touching moving cells into blobs (flood fill)
//   5) Pick the blob near the last hand, else the largest one
//   6) Fingertip = the end of the blob farthest from where the arm enters the picture
#include "motion_detect.h"

#if USE_MOTION
#include <string.h>
#include <math.h>

static uint8_t  cell_now[GW * GH], cell_p1[GW * GH], cell_p2[GW * GH];
static uint8_t  mask[GW * GH];            // 0 = still, 1 = moving, 2 = chosen blob
static uint8_t  joined[GW * GH];          // moving cells grown by 1 cell, so finger/hand/arm pieces join
static uint16_t label[GW * GH];
static uint16_t fstack[GW * GH];
static int      history = 0;              // how many previous frames are stored (0-2)
static uint8_t  prev_gray[W * H];         // clean copy of the previous frame (for sharpening)
static bool     have_prev_gray = false;

// Forget old frames (call after the lamp stops moving: the view has changed)
void motion_reset(void) { history = 0; memset(mask, 0, sizeof mask); }

bool find_hand(const uint8_t *g, int *hx, int *hy, int *size,
                      bool have_last, float last_x, float last_y, bool only_near) {
    // 1) cell averages
    for (int cy = 0; cy < GH; cy++)
        for (int cx = 0; cx < GW; cx++) {
            int s = 0;
            const uint8_t *p = g + (cy * CELL) * W + cx * CELL;
            for (int y = 0; y < CELL; y++, p += W)
                for (int x = 0; x < CELL; x++) s += p[x];
            cell_now[cy * GW + cx] = (uint8_t)(s / (CELL * CELL));
        }

    if (history < 2) {                    // need two older frames first
        memcpy(cell_p2, cell_p1, sizeof cell_p1);
        memcpy(cell_p1, cell_now, sizeof cell_now);
        history++;
        memset(mask, 0, sizeof mask);
        return false;
    }

    // 2) moving = changed in BOTH steps
    int changed = 0;
    for (int i = 0; i < GW * GH; i++) {
        int d2 = (int)cell_now[i] - (int)cell_p1[i]; if (d2 < 0) d2 = -d2;
        int d1 = (int)cell_p1[i]  - (int)cell_p2[i]; if (d1 < 0) d1 = -d1;
        if (d2 > DIFF_THRESH) changed++;
        mask[i]  = (d2 > DIFF_THRESH && d1 > DIFF_THRESH) ? 1 : 0;
        label[i] = 0;
    }
    memcpy(cell_p2, cell_p1, sizeof cell_p1);
    memcpy(cell_p1, cell_now, sizeof cell_now);

    // 3) whole picture changed -> camera or lighting moved
    if (changed * 100 > GLOBAL_FRAC * GW * GH) {
        memset(mask, 0, sizeof mask);
        return false;
    }

    // 4) Join pieces: grow every moving cell by 1 cell, so a finger, hand and arm
    //    that move together become ONE blob instead of several fragments
    for (int i = 0; i < GW * GH; i++) {
        joined[i] = 0;
        int x = i % GW, y = i / GW;
        for (int dy = -1; dy <= 1 && !joined[i]; dy++)
            for (int dx = -1; dx <= 1; dx++) {
                int nx = x + dx, ny = y + dy;
                if (nx >= 0 && nx < GW && ny >= 0 && ny < GH && mask[ny * GW + nx] == 1) { joined[i] = 1; break; }
            }
    }

    // 5) blobs (stats count only the real moving cells): pick the one near the last
    //    fingertip, else the largest
    float lcx = last_x / CELL, lcy = last_y / CELL;
    uint16_t nlab = 0, best_lab = 0;
    int best_n = 0, best_near = 0;
    float best_x = 0, best_y = 0;

    for (int i = 0; i < GW * GH; i++) {
        if (!joined[i] || label[i] != 0) continue;
        nlab++;
        int sp = 0, n = 0, sxs = 0, sys = 0;
        fstack[sp++] = (uint16_t)i;
        label[i] = nlab;
        while (sp > 0) {
            int j = fstack[--sp];
            int x = j % GW, y = j / GW;
            if (mask[j] == 1) { n++; sxs += x; sys += y; }
            bool L = x > 0, R = x < GW - 1, U = y > 0, D = y < GH - 1;
            int nb[8]  = { j - 1, j + 1, j - GW, j + GW,
                           j - GW - 1, j - GW + 1, j + GW - 1, j + GW + 1 };
            bool ok[8] = { L, R, U, D, U && L, U && R, D && L, D && R };
            for (int q = 0; q < 8; q++)
                if (ok[q] && joined[nb[q]] && label[nb[q]] == 0) {
                    label[nb[q]] = nlab;
                    fstack[sp++] = (uint16_t)nb[q];
                }
        }
        if (n < MIN_CELLS || n > MAX_CELLS) continue;     // too small, or a whole person
        float bx = (float)sxs / n, by = (float)sys / n;
        float dx = bx - lcx, dy = by - lcy;
        int near = have_last && (dx * dx + dy * dy <= NEAR_RADIUS * NEAR_RADIUS);
        if (only_near && !near) continue;                // someone else moving elsewhere: ignore
        if ((near && !best_near) || (near == best_near && n > best_n)) {
            best_lab = nlab; best_n = n; best_near = near;
            best_x = bx; best_y = by;
        }
    }
    if (best_lab == 0) return false;

    for (int i = 0; i < GW * GH; i++)
        if (label[i] == best_lab && mask[i] == 1) mask[i] = 2;

    float px = best_x, py = best_y;
    bool refined = false;
#if TRACK_TIP
    // Fingertip = moving cells of the blob farthest from where the ARM ENTERS the
    // picture. The arm side = the part of the blob closest to an image edge (when the
    // blob touches the edge, that's exactly where the arm comes in; otherwise the hand
    // end is still closer to the edge than the fingertip, which reaches into the picture).
    int min_edge = 1000;
    for (int i = 0; i < GW * GH; i++) {
        if (label[i] != best_lab) continue;
        int x = i % GW, y = i / GW, e = x;
        if (y < e) e = y;
        if (GW - 1 - x < e) e = GW - 1 - x;
        if (GH - 1 - y < e) e = GH - 1 - y;
        if (e < min_edge) min_edge = e;
    }
    float ex = 0, ey = 0; int en = 0;
    for (int i = 0; i < GW * GH; i++) {
        if (label[i] != best_lab) continue;
        int x = i % GW, y = i / GW, e = x;
        if (y < e) e = y;
        if (GW - 1 - x < e) e = GW - 1 - x;
        if (GH - 1 - y < e) e = GH - 1 - y;
        if (e <= min_edge + 1) { ex += x; ey += y; en++; }
    }
    float ox = en ? ex / en : best_x, oy = en ? ey / en : best_y;   // where the arm comes from
    float mx_c = ox, my_c = oy;                                      // (used for sharpening too)

    float maxd = -1;
    for (int i = 0; i < GW * GH; i++) {
        if (label[i] != best_lab || mask[i] != 2) continue;
        int x = i % GW, y = i / GW;
        float dx = x - ox, dy = y - oy, d = dx * dx + dy * dy;
        if (d > maxd) maxd = d;
    }
    if (maxd >= 0) {
        float lim = sqrtf(maxd) - 1.5f;                // cells within 1.5 cells of the farthest
        lim = lim > 0 ? lim * lim : 0;
        float tx = 0, ty = 0; int tn = 0;
        for (int i = 0; i < GW * GH; i++) {
            if (label[i] != best_lab || mask[i] != 2) continue;
            int x = i % GW, y = i / GW;
            float dx = x - ox, dy = y - oy;
            if (dx * dx + dy * dy >= lim) { tx += x; ty += y; tn++; }
        }
        px = tx / tn; py = ty / tn;

        // Stay on the same end as last frame: if the OPPOSITE end of the blob is much
        // closer to where the fingertip just was, it's the fingertip (stops flips to the palm)
        if (have_last) {
            float far2 = -1, qx = px, qy = py;
            for (int i = 0; i < GW * GH; i++) {
                if (label[i] != best_lab || mask[i] != 2) continue;
                float dx = (i % GW) - px, dy = (i / GW) - py, d = dx * dx + dy * dy;
                if (d > far2) { far2 = d; qx = i % GW; qy = i / GW; }
            }
            float ax = px - lcx, ay = py - lcy, bx2 = qx - lcx, by2 = qy - lcy;
            float da = ax * ax + ay * ay, db = bx2 * bx2 + by2 * by2;
            if (far2 > 4.0f && sqrtf(db) + 2.0f < sqrtf(da)) {   // 2 cells = 8 px closer
                mx_c = px; my_c = py;          // sharpen away from the other (palm) end
                px = qx; py = qy;
            }
        }
    }
#if TIP_REFINE
    // Sharpen: look at the real pixels around the tip cell. Among pixels that changed
    // since the last frame, take the ones farthest from the blob's middle.
    if (have_prev_gray && maxd >= 0) {
        int cxp = (int)(px * CELL + CELL / 2), cyp = (int)(py * CELL + CELL / 2);
        float mx = mx_c * CELL + CELL / 2, my = my_c * CELL + CELL / 2;   // measure from the arm side
        float bd = -1;
        for (int y = cyp - 6; y <= cyp + 6; y++)
            for (int x = cxp - 6; x <= cxp + 6; x++) {
                if (x < 0 || x >= W || y < 0 || y >= H) continue;
                int d = (int)g[y * W + x] - (int)prev_gray[y * W + x];
                if (d < -PIX_THRESH || d > PIX_THRESH) {
                    float dd = (x - mx) * (x - mx) + (y - my) * (y - my);
                    if (dd > bd) bd = dd;
                }
            }
        if (bd > 0) {
            float lim = sqrtf(bd) - 2.0f;              // pixels within 2 px of the farthest
            lim = lim > 0 ? lim * lim : 0;
            float sx2 = 0, sy2 = 0; int sn = 0;
            for (int y = cyp - 6; y <= cyp + 6; y++)
                for (int x = cxp - 6; x <= cxp + 6; x++) {
                    if (x < 0 || x >= W || y < 0 || y >= H) continue;
                    int d = (int)g[y * W + x] - (int)prev_gray[y * W + x];
                    if (d < -PIX_THRESH || d > PIX_THRESH) {
                        float dd = (x - mx) * (x - mx) + (y - my) * (y - my);
                        if (dd >= lim) { sx2 += x; sy2 += y; sn++; }
                    }
                }
            *hx = (int)(sx2 / sn + 0.5f);
            *hy = (int)(sy2 / sn + 0.5f);
            refined = true;
        }
    }
#endif
#endif
    if (!refined) {
        *hx = (int)(px * CELL + CELL / 2);
        *hy = (int)(py * CELL + CELL / 2);
    }
    *size = best_n;
    return true;
}

// Show detected motion in the laptop view
void draw_motion(uint8_t *g) {
    for (int i = 0; i < GW * GH; i++) {
        if (!mask[i]) continue;
        uint8_t v = (mask[i] == 2) ? 255 : 128;
        int x = (i % GW) * CELL + 1, y = (i / GW) * CELL + 1;
        g[y * W + x] = v; g[y * W + x + 1] = v;
        g[(y + 1) * W + x] = v; g[(y + 1) * W + x + 1] = v;
    }
}

void motion_remember_frame(const uint8_t *g) { memcpy(prev_gray, g, sizeof prev_gray); have_prev_gray = true; }
void motion_forget_frame(void)               { have_prev_gray = false; }
#endif
