// ei_finger.cpp - runs the Edge Impulse model on a camera picture.
//
// 1) Shrink the 160x120 picture to 96x96 exactly the way Edge Impulse did in training
//    ("Squash": the whole picture, stretched, nothing cut off), using the SDK's own resize.
// 2) Hand the pixels to the model. The SDK expects every pixel as a packed RGB number
//    (R<<16 | G<<8 | B); for a gray pixel R = G = B, and the Image block turns it back
//    into the same gray value.
// 3) Turn each detection's box into a center point in 160x120 picture pixels.
#include "ei_finger.h"
#include <string.h>
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include "edge-impulse-sdk/dsp/image/processing.hpp"

#define IN_W EI_CLASSIFIER_INPUT_WIDTH        // 96
#define IN_H EI_CLASSIFIER_INPUT_HEIGHT       // 96

static uint8_t small_img[IN_W * IN_H];         // 96x96 gray copy fed to the model

static int get_pixels(size_t offset, size_t length, float *out) {
    for (size_t i = 0; i < length; i++) {
        uint32_t g = small_img[offset + i];
        out[i] = (float)((g << 16) | (g << 8) | g);
    }
    return 0;
}

extern "C" int ml_detect(const uint8_t *gray, ml_det_t *out, int max, uint32_t *time_ms) {
    // 1) 160x120 -> 96x96, Squash (mode 3), 1 byte per pixel
    ei::image::processing::resize_image_using_mode(gray, ML_SRC_W, ML_SRC_H,
                                                   small_img, IN_W, IN_H,
                                                   1, EI_CLASSIFIER_RESIZE_SQUASH);

    // 2) run the model
    signal_t sig;
    sig.total_length = IN_W * IN_H;
    sig.get_data = &get_pixels;
    static ei_impulse_result_t res;                // static: keeps it off the stack
    memset(&res, 0, sizeof res);
    if (run_classifier(&sig, &res, false) != EI_IMPULSE_OK) return -1;
    if (time_ms) *time_ms = (uint32_t)(res.timing.dsp + res.timing.classification);

    // 3) boxes -> centers in picture pixels
    const float sx = (float)ML_SRC_W / IN_W, sy = (float)ML_SRC_H / IN_H;
    int n = 0;
    for (uint32_t i = 0; i < res.bounding_boxes_count && n < max; i++) {
        const ei_impulse_result_bounding_box_t &b = res.bounding_boxes[i];
        if (b.value <= 0.0f || b.label == NULL) continue;   // empty slot
        out[n].label = (strcmp(b.label, "finger") == 0) ? ML_FINGER : ML_HAND;
        out[n].x = (b.x + b.width  * 0.5f) * sx;
        out[n].y = (b.y + b.height * 0.5f) * sy;
        out[n].conf = b.value;
        n++;
    }
    return n;
}
