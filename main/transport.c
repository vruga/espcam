/*
 * transport.c  —  Wi-Fi UDP transport for fountain-coded video
 *
 * RECEIVER: soft-AP (fountain-rcv, 192.168.4.1), bind UDP port, recv loop in task.
 * SENDER:   STA, connect to AP, send UDP to 192.168.4.1:PORT.
 *
 * No ACK, no retransmit. Sender sprays; receiver collects until decode.
 */

#include "transport.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "lwip/inet.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "transport";

/* AP (receiver) config */
#define AP_SSID      "fountain-rcv"
#define AP_PASS      "fountain123"
#define AP_CHANNEL   1
#define AP_MAX_CONN  1

/* STA (sender) config — connects to receiver's AP */
#define STA_SSID     AP_SSID
#define STA_PASS     AP_PASS

/* Receiver's IP from sender's point of view */
#define RECV_IP      "192.168.4.1"

static int s_sock = -1;
static transport_recv_cb_t s_recv_cb;
static bool s_is_sender;

static void wifi_ap_start(void)
{
    wifi_config_t cfg = {
        .ap = {
            .ssid_len = (uint8_t)strlen(AP_SSID),
            .channel = AP_CHANNEL,
            .max_connection = AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .required = false },
        },
    };
    memcpy(cfg.ap.ssid, AP_SSID, strlen(AP_SSID) + 1);
    memcpy(cfg.ap.password, AP_PASS, strlen(AP_PASS) + 1);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "AP started  SSID=%s  channel=%d", AP_SSID, AP_CHANNEL);
}

static void wifi_sta_start(void)
{
    wifi_config_t cfg = { 0 };
    memcpy(cfg.sta.ssid, STA_SSID, strlen(STA_SSID) + 1);
    memcpy(cfg.sta.password, STA_PASS, strlen(STA_PASS) + 1);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "STA connecting to %s...", STA_SSID);
}

static void recv_task(void *arg)
{
    uint8_t buf[TRANSPORT_PAYLOAD_SIZE];
    struct sockaddr_in from;
    socklen_t from_len = sizeof(from);

    for (;;) {
        int n = recvfrom(s_sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &from_len);
        if (n < 0) {
            if (errno != EAGAIN) ESP_LOGW(TAG, "recvfrom %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        if (n != TRANSPORT_PAYLOAD_SIZE) {
            ESP_LOGW(TAG, "bad len %d", n);
            continue;
        }

        uint32_t frame_id;
        memcpy(&frame_id, buf, 4);
        const fountain_pkt_t *pkt = (const fountain_pkt_t *)(buf + 4);
        if (s_recv_cb) s_recv_cb(frame_id, pkt);
    }
}

void transport_init(bool is_sender, transport_recv_cb_t recv_cb)
{
    s_is_sender = is_sender;
    s_recv_cb   = recv_cb;

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    if (is_sender) {
        esp_netif_create_default_wifi_sta();
        wifi_sta_start();
        /* Wait for IP (up to 15 s) */
        for (int i = 0; i < 150; i++) {
            esp_netif_ip_info_t info;
            esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
            if (netif && esp_netif_get_ip_info(netif, &info) == ESP_OK &&
                info.ip.addr != 0) {
                /* ip.addr is network byte order */
                ESP_LOGI(TAG, "STA got IP %d.%d.%d.%d",
                         (int)((info.ip.addr >> 24) & 0xff),
                         (int)((info.ip.addr >> 16) & 0xff),
                         (int)((info.ip.addr >> 8) & 0xff),
                         (int)(info.ip.addr & 0xff));
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        s_sock = socket(AF_INET, SOCK_DGRAM, 0);
        if (s_sock < 0) {
            ESP_LOGE(TAG, "socket %d", errno);
            return;
        }
        ESP_LOGI(TAG, "UDP sender ready  -> %s:%d  pkt=%u B", RECV_IP, TRANSPORT_UDP_PORT, (unsigned)TRANSPORT_PAYLOAD_SIZE);
    } else {
        esp_netif_create_default_wifi_ap();
        wifi_ap_start();
        vTaskDelay(pdMS_TO_TICKS(500));

        s_sock = socket(AF_INET, SOCK_DGRAM, 0);
        if (s_sock < 0) {
            ESP_LOGE(TAG, "socket %d", errno);
            return;
        }
        int opt = 1;
        setsockopt(s_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        struct sockaddr_in addr = { 0 };
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(TRANSPORT_UDP_PORT);
        if (bind(s_sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
            ESP_LOGE(TAG, "bind %d", errno);
            close(s_sock);
            s_sock = -1;
            return;
        }

        struct timeval tv = { .tv_sec = 0, .tv_usec = 10000 };
        setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        xTaskCreate(recv_task, "udp_rx", 4096, NULL, 6, NULL);
        ESP_LOGI(TAG, "UDP receiver ready  port=%d  pkt=%u B", TRANSPORT_UDP_PORT, (unsigned)TRANSPORT_PAYLOAD_SIZE);
    }
}

void transport_send(uint32_t frame_id, const fountain_pkt_t *pkt)
{
    if (s_sock < 0 || !s_is_sender) return;

    uint8_t buf[TRANSPORT_PAYLOAD_SIZE];
    memcpy(buf, &frame_id, 4);
    memcpy(buf + 4, pkt, PKT_TOTAL_SIZE);

    struct sockaddr_in dest = { 0 };
    dest.sin_family = AF_INET;
    dest.sin_port = htons(TRANSPORT_UDP_PORT);
    inet_pton(AF_INET, RECV_IP, &dest.sin_addr);

    sendto(s_sock, buf, sizeof(buf), 0, (struct sockaddr *)&dest, sizeof(dest));
}
