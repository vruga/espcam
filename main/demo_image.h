#pragma once
/*
 * demo_image.h  —  64×64 grayscale test image (4096 bytes)
 *
 * Used to give the fountain code something concrete to transmit.
 * With CHUNK_SIZE=128, this splits into exactly 32 source chunks.
 *
 * The image is a checkerboard of 16×16 pixel blocks so that
 * corruption / partial decode is visually obvious.
 *
 * At runtime, call demo_image_get() once to get the pointer;
 * the image is generated on first call and cached in RAM.
 */

#include <stdint.h>
#include <stddef.h>

#define DEMO_IMAGE_W    64u
#define DEMO_IMAGE_H    64u
#define DEMO_IMAGE_LEN  (DEMO_IMAGE_W * DEMO_IMAGE_H)   /* 4096 bytes */

/* Returns pointer to the demo image data (generated once, then cached). */
const uint8_t *demo_image_get(void);
