#pragma once
/*
 * camera.h  —  OV3660 capture for ESP32-CAM, 8 KB grayscale frames
 *
 * Captures at 160x120 (QQVGA) and downsamples to 128x64 grayscale = 8192 bytes,
 * matching the fountain code's 64 × 128-byte chunk limit per frame.
 *
 * Requires esp32-camera component (OV3660; same connector/pinout as OV2640).
 */

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#define CAMERA_FRAME_SIZE  (64 * 128)   /* 8192 bytes = 128×64 grayscale */

/* Init camera (ESP32-CAM AI-Thinker pinout). Returns true on success. */
bool camera_init(void);

/*
 * Capture one frame into out[0..CAMERA_FRAME_SIZE-1].
 * Grayscale 128×64. Returns bytes written (CAMERA_FRAME_SIZE) or 0 on error.
 */
size_t camera_capture_frame(uint8_t *out, size_t max_len);
