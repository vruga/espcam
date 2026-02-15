/*
 * demo_image.c  —  generates a 64×64 grayscale checkerboard test pattern
 *
 * Pattern: 8×8 pixel blocks alternate between luma 220 (light) and 40 (dark),
 * plus a horizontal gradient (+x/8) so each row of blocks has a unique look.
 * This makes partial reconstruction visually obvious during debugging.
 *
 * Memory: 4096 bytes in RAM (BSS).  Generated once on first call.
 */

#include "demo_image.h"
#include <string.h>
#include <stdbool.h>

static uint8_t  s_buf[DEMO_IMAGE_LEN];
static bool     s_ready = false;

const uint8_t *demo_image_get(void)
{
    if (s_ready) return s_buf;

    for (unsigned y = 0; y < DEMO_IMAGE_H; y++) {
        for (unsigned x = 0; x < DEMO_IMAGE_W; x++) {
            /*
             * Checkerboard: block (bx, by) alternates light/dark.
             *   bx = x / 8,   by = y / 8
             *   (bx + by) % 2 == 0  →  light block,  else  dark
             *
             * Gradient: add x/8 (0..7) to make each column of blocks distinct.
             * Clamp to [0, 255].
             */
            unsigned bx  = x / 8u;
            unsigned by  = y / 8u;
            unsigned base = ((bx + by) % 2u == 0u) ? 220u : 40u;
            unsigned val  = base + (x / 8u);
            if (val > 255u) val = 255u;
            s_buf[y * DEMO_IMAGE_W + x] = (uint8_t)val;
        }
    }

    s_ready = true;
    return s_buf;
}
