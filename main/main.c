/*
 * main.c  —  Fountain-coded video over Wi-Fi UDP (Yohan-style)
 *
 * ════════════════════════════════════════════════════════════════════
 *  HARDWARE
 * ════════════════════════════════════════════════════════════════════
 *
 *  SENDER:   ESP32-CAM (OV3660) or any ESP32 — BOOT held at reset.
 *  RECEIVER: Any ESP32 — BOOT released at reset. Runs as AP "fountain-rcv".
 *
 *  Protocol above UDP: no ACK, no retransmit. Sender sprays coded packets;
 *  receiver collects until it has enough to decode (any ~N of N chunks).
 *
 * ════════════════════════════════════════════════════════════════════
 *  SENDER
 * ════════════════════════════════════════════════════════════════════
 *
 *  1. Connect to receiver's AP (fountain-rcv).
 *  2. Capture 8 KB frame (128×64 grayscale from OV3660, or demo image).
 *  3. Encode with LT fountain code; spray packets with frame_id.
 *  4. Repeat for next frame (~20 fps target).
 *
 * ════════════════════════════════════════════════════════════════════
 *  RECEIVER
 * ════════════════════════════════════════════════════════════════════
 *
 *  1. Start AP, bind UDP port 5000.
 *  2. On each packet: frame_id + fountain_pkt. New frame_id → reset decoder.
 *  3. Feed to fountain decoder; when done, frame is reconstructed.
 *  4. (Option: display or forward; here we log and verify when using demo.)
 */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_heap_caps.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"

#include "fountain.h"
#include "transport.h"
#include "camera.h"
#include "demo_image.h"

#define ROLE_PIN          GPIO_NUM_0

/* Code rate (Yohan-style): coded packets per frame = (n_chunks * this) / 100.
 * 100 = 1.0 (minimum), 110 = 1.10×N, 150 = 1.5×N, 200 = 2×N, etc.
 * Flexible: use higher values for high packet loss; encoder can produce
 * arbitrarily many distinct packets (no fixed "parity" block like RAID). */
#define PACKETS_PER_FRAME_OVERHEAD  110   /* 110% of N per frame */

/* Interval between packets (ms). ~20 ms → ~50 pkt/s; tune for 20 fps. */
#define SEND_INTERVAL_MS   20

static const char *TAG = "main";

/* ── SENDER ─────────────────────────────────────────────────────────────── */

#define FRAME_BUF_SIZE  (64 * 128)   /* 8192, must match fountain 64×128 */

static void sender_task(void *arg)
{
    uint8_t *frame_buf = heap_caps_malloc(FRAME_BUF_SIZE, MALLOC_CAP_INTERNAL);
    if (!frame_buf) {
        ESP_LOGE(TAG, "SENDER: no heap for frame");
        vTaskDelete(NULL);
        return;
    }

    bool use_camera = camera_init();
    size_t frame_len = FRAME_BUF_SIZE;
    uint32_t frame_id = 0;

    if (!use_camera) {
        ESP_LOGW(TAG, "SENDER: camera init failed, using demo image");
        const uint8_t *demo = demo_image_get();
        frame_len = DEMO_IMAGE_LEN;
        memcpy(frame_buf, demo, frame_len);
        /* Pad or truncate to 8KB for fountain (we use 4096 → 32 chunks) */
        if (frame_len < FRAME_BUF_SIZE)
            memset(frame_buf + frame_len, 0, FRAME_BUF_SIZE - frame_len);
        frame_len = FRAME_BUF_SIZE;
    }

    for (;;) {
        if (use_camera) {
            size_t n = camera_capture_frame(frame_buf, FRAME_BUF_SIZE);
            if (n == 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            frame_len = n;
        }

        fountain_enc_t enc;
        fountain_enc_init(&enc, frame_buf, frame_len);

        uint32_t n_chunks = (uint32_t)((frame_len + CHUNK_SIZE - 1u) / CHUNK_SIZE);
        uint32_t to_send = (n_chunks * PACKETS_PER_FRAME_OVERHEAD) / 100;
        if (to_send < n_chunks + 4) to_send = n_chunks + 4;

        fountain_pkt_t pkt;
        for (uint32_t i = 0; i < to_send; i++) {
            fountain_enc_next(&enc, &pkt);
            transport_send(frame_id, &pkt);
            vTaskDelay(pdMS_TO_TICKS(SEND_INTERVAL_MS));
        }

        frame_id++;
        if (frame_id % 30 == 0)
            ESP_LOGI(TAG, "SENDER: frame %lu  %u chunks  %u pkts",
                     (unsigned long)frame_id, (unsigned)n_chunks, (unsigned)to_send);
    }
}

/* ── RECEIVER ─────────────────────────────────────────────────────────────── */

static fountain_dec_t s_dec;
static QueueHandle_t s_pkt_queue;
static uint32_t s_current_frame_id = UINT32_MAX;  /* invalid so first pkt sets it */

typedef struct {
    uint32_t frame_id;
    fountain_pkt_t pkt;
} queued_pkt_t;

static void on_pkt_received(uint32_t frame_id, const fountain_pkt_t *pkt)
{
    queued_pkt_t q = { .frame_id = frame_id };
    memcpy(&q.pkt, pkt, sizeof(fountain_pkt_t));
    xQueueSend(s_pkt_queue, &q, 0);
}

static void receiver_task(void *arg)
{
    ESP_LOGI(TAG, "RECEIVER: UDP port %d, waiting for fountain packets...", TRANSPORT_UDP_PORT);

    fountain_dec_init(&s_dec);

    queued_pkt_t q;
    uint32_t rcv_total = 0;
    uint32_t last_log = 0;

    for (;;) {
        if (xQueueReceive(s_pkt_queue, &q, pdMS_TO_TICKS(500)) != pdTRUE) {
            if (s_dec.n_chunks > 0 && !s_dec.done) {
                ESP_LOGI(TAG, "RECEIVER: waiting...  %lu/%lu  (pkts %lu)",
                         (unsigned long)s_dec.n_solved, (unsigned long)s_dec.n_chunks,
                         (unsigned long)rcv_total);
            }
            continue;
        }

        if (q.frame_id != s_current_frame_id) {
            s_current_frame_id = q.frame_id;
            fountain_dec_init(&s_dec);
            rcv_total = 0;
            last_log = 0;
            ESP_LOGI(TAG, "RECEIVER: frame %lu", (unsigned long)s_current_frame_id);
        }

        rcv_total++;
        bool done = fountain_dec_feed(&s_dec, &q.pkt);

        uint32_t now_chunks = s_dec.n_solved;
        if (done || now_chunks != last_log) {
            float pct = (s_dec.n_chunks > 0)
                ? (100.0f * (float)now_chunks / (float)s_dec.n_chunks) : 0.0f;
            ESP_LOGI(TAG, "RECEIVER: %lu/%lu %.1f%%  (%lu pkts)",
                     (unsigned long)now_chunks, (unsigned long)s_dec.n_chunks,
                     pct, (unsigned long)rcv_total);
            last_log = now_chunks;
        }

        if (done) {
            ESP_LOGI(TAG, "RECEIVER: *** FRAME %lu DECODED ***  %lu pkts",
                     (unsigned long)s_current_frame_id, (unsigned long)rcv_total);

            static uint8_t recovered[FRAME_BUF_SIZE];
            size_t got = fountain_dec_get(&s_dec, recovered, sizeof(recovered));

            /* If we were using demo image we can verify; else just log size */
            if (got == DEMO_IMAGE_LEN && memcmp(recovered, demo_image_get(), DEMO_IMAGE_LEN) == 0)
                ESP_LOGI(TAG, "RECEIVER: verified OK (demo image)");
            else
                ESP_LOGI(TAG, "RECEIVER: got %u bytes", (unsigned)got);

            fountain_dec_init(&s_dec);
            rcv_total = 0;
            last_log = 0;
        }
    }
}

/* ── app_main ────────────────────────────────────────────────────────────── */

void app_main(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << ROLE_PIN),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    vTaskDelay(pdMS_TO_TICKS(20));

    bool is_sender = (gpio_get_level(ROLE_PIN) == 0);

    ESP_LOGI(TAG, "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
    ESP_LOGI(TAG, "  Fountain video over Wi-Fi UDP");
    ESP_LOGI(TAG, "  Role   : %s", is_sender ? "SENDER" : "RECEIVER");
    ESP_LOGI(TAG, "  Chunk  : %u × %u B  (max 8 KB/frame)", (unsigned)CHUNK_SIZE, (unsigned)MAX_CHUNKS);
    ESP_LOGI(TAG, "  Pkt    : %u B (frame_id + fountain)", (unsigned)TRANSPORT_PAYLOAD_SIZE);
    ESP_LOGI(TAG, "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

    if (is_sender) {
        transport_init(true, NULL);
        xTaskCreate(sender_task, "sender", 4096, NULL, 5, NULL);
    } else {
        s_pkt_queue = xQueueCreate(128, sizeof(queued_pkt_t));
        configASSERT(s_pkt_queue);
        transport_init(false, on_pkt_received);
        xTaskCreate(receiver_task, "receiver", 8192, NULL, 5, NULL);
    }
}
