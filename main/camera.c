/*
 * camera.c  —  OV3660 capture, 128×64 grayscale for fountain-coded video
 *
 * Uses esp32-camera (OV3660). Capture at QQVGA 160×120, convert to grayscale,
 * downsample to 128×64 and copy to out (8192 bytes).
 *
 * ESP32-S3: two presets — set CAMERA_USE_ESP32S3_BREAKOUT to 1 if you have
 * an ESP32-S3 breakout board with OV3660 already on the PCB (camera pre-wired).
 * Otherwise we use "direct wiring" pins. Edit the pins below to match your
 * board's schematic if neither preset fits.
 */

#include "camera.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include <string.h>

static const char *TAG = "camera";

/* Set to 1 if your board is an ESP32-S3 breakout with OV3660 on-board (camera
 * already wired to fixed GPIOs). Check your board's schematic and adjust the
 * #if block below if your pinout differs. */
/* 1 = camera is on the PCB (breakout board).  0 = separate OV3660 module wired by you. */
#ifndef CAMERA_USE_ESP32S3_BREAKOUT
# define CAMERA_USE_ESP32S3_BREAKOUT  0
#endif

#if CONFIG_IDF_TARGET_ESP32S3
# if CAMERA_USE_ESP32S3_BREAKOUT
/* ESP32-S3 breakout board with OV3660 on-board (e.g. ESP32-S3-CAM / Keyestudio MB0184 style).
 * Camera is pre-wired; adjust *_GPIO_NUM below if your board's schematic differs. */
#  define PWDN_GPIO_NUM   -1
#  define RESET_GPIO_NUM  -1
#  define XCLK_GPIO_NUM   15
#  define SIOD_GPIO_NUM   4
#  define SIOC_GPIO_NUM   5
#  define Y9_GPIO_NUM     16
#  define Y8_GPIO_NUM     17
#  define Y7_GPIO_NUM     18
#  define Y6_GPIO_NUM     12
#  define Y5_GPIO_NUM     10
#  define Y4_GPIO_NUM     8
#  define Y3_GPIO_NUM     9
#  define Y2_GPIO_NUM     11
#  define VSYNC_GPIO_NUM  6
#  define HREF_GPIO_NUM   7
#  define PCLK_GPIO_NUM   13
# else
/* ESP32-S3 with raw OV3660 module wired to GPIOs (direct wiring). */
#  define PWDN_GPIO_NUM   2
#  define RESET_GPIO_NUM  1
#  define XCLK_GPIO_NUM   15
#  define SIOD_GPIO_NUM   4
#  define SIOC_GPIO_NUM   5
#  define Y9_GPIO_NUM     16
#  define Y8_GPIO_NUM     17
#  define Y7_GPIO_NUM     18
#  define Y6_GPIO_NUM     19
#  define Y5_GPIO_NUM     20
#  define Y4_GPIO_NUM     21
#  define Y3_GPIO_NUM     22
#  define Y2_GPIO_NUM     23
#  define VSYNC_GPIO_NUM  6
#  define HREF_GPIO_NUM   7
#  define PCLK_GPIO_NUM   13
# endif
#else
/* ESP32: AI-Thinker ESP32-CAM module pinout */
# define PWDN_GPIO_NUM   32
# define RESET_GPIO_NUM  -1
# define XCLK_GPIO_NUM   0
# define SIOD_GPIO_NUM   26
# define SIOC_GPIO_NUM   27
# define Y9_GPIO_NUM     35
# define Y8_GPIO_NUM     34
# define Y7_GPIO_NUM     39
# define Y6_GPIO_NUM     36
# define Y5_GPIO_NUM     21
# define Y4_GPIO_NUM     19
# define Y3_GPIO_NUM     18
# define Y2_GPIO_NUM     5
# define VSYNC_GPIO_NUM  25
# define HREF_GPIO_NUM   23
# define PCLK_GPIO_NUM   22
#endif

#define OUT_W   128
#define OUT_H    64
#define OUT_LEN (OUT_W * OUT_H)

bool camera_init(void)
{
    camera_config_t cfg = {
        .pin_pwdn  = PWDN_GPIO_NUM,
        .pin_reset = RESET_GPIO_NUM,
        .pin_xclk  = XCLK_GPIO_NUM,
        .pin_sccb_sda = SIOD_GPIO_NUM,
        .pin_sccb_scl = SIOC_GPIO_NUM,
        .pin_d7 = Y9_GPIO_NUM,
        .pin_d6 = Y8_GPIO_NUM,
        .pin_d5 = Y7_GPIO_NUM,
        .pin_d4 = Y6_GPIO_NUM,
        .pin_d3 = Y5_GPIO_NUM,
        .pin_d2 = Y4_GPIO_NUM,
        .pin_d1 = Y3_GPIO_NUM,
        .pin_d0 = Y2_GPIO_NUM,
        .pin_vsync = VSYNC_GPIO_NUM,
        .pin_href  = HREF_GPIO_NUM,
        .pin_pclk  = PCLK_GPIO_NUM,
        .xclk_freq_hz = 20000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .frame_size   = FRAMESIZE_QQVGA,   /* 160×120 */
        .pixel_format = PIXFORMAT_YUV422,   /* we use Y plane for grayscale */
        .fb_count     = 1,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init 0x%x", err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_special_effect(s, 2);   /* 2 = grayscale (OV2640/OV3660) */
    }

#if CONFIG_IDF_TARGET_ESP32S3
    ESP_LOGI(TAG, "camera init OK (ESP32-S3 breakout=%d) 160x120 -> 128x64 gray %u B",
             (int)CAMERA_USE_ESP32S3_BREAKOUT, (unsigned)OUT_LEN);
#else
    ESP_LOGI(TAG, "camera init OK (ESP32) 160x120 -> 128x64 gray %u B", (unsigned)OUT_LEN);
#endif
    return true;
}

static uint8_t y_from_yuv422(const uint8_t *buf, size_t i)
{
    /* YUV422: U Y V Y U Y V Y ...  so Y at 0,2,4,... */
    return buf[i * 2];
}

size_t camera_capture_frame(uint8_t *out, size_t max_len)
{
    if (max_len < OUT_LEN) return 0;

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return 0;

    /* fb: 160×120. Format is YUV422 so 2 bytes per pixel → 160*120*2 = 38400 */
    int src_w = fb->width;
    int src_h = fb->height;
    const uint8_t *src = fb->buf;

    if (src_w < 1 || src_h < 1 || !src) {
        esp_camera_fb_return(fb);
        return 0;
    }

    /* Downsample to 128×64: out[y][x] = src[src_y][src_x] Y component */
    for (int y = 0; y < OUT_H; y++) {
        int src_y = (y * src_h) / OUT_H;
        if (src_y >= src_h) src_y = src_h - 1;
        for (int x = 0; x < OUT_W; x++) {
            int src_x = (x * src_w) / OUT_W;
            if (src_x >= src_w) src_x = src_w - 1;
            size_t src_i = (size_t)(src_y * src_w + src_x);
            out[y * OUT_W + x] = y_from_yuv422(src, src_i);
        }
    }

    esp_camera_fb_return(fb);
    return OUT_LEN;
}
