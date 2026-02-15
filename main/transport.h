#pragma once
/*
 * transport.h  —  Wi-Fi UDP transport for fountain-coded video
 *
 * Same idea as Yohan's setup: a protocol above UDP. No ACK, no retransmit.
 * Sender sprays coded packets; receiver collects until it can decode.
 *
 * Topology:
 *   RECEIVER runs as soft-AP (SSID "fountain-rcv", IP 192.168.4.1).
 *   SENDER runs as STA, connects to that AP, sends UDP to 192.168.4.1:PORT.
 *
 * Wire format (UDP payload, 140 bytes):
 *   frame_id (4 bytes LE)  +  fountain_pkt_t (136 bytes)
 *
 * Usage:
 *   transport_init(is_sender, recv_cb)   — Wi-Fi + socket; recv_cb only on receiver
 *   transport_send(frame_id, &pkt)        — send one coded packet (sender only)
 */

#include "fountain.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define TRANSPORT_UDP_PORT  5000
#define TRANSPORT_PAYLOAD_SIZE  (4 + PKT_TOTAL_SIZE)   /* frame_id + fountain_pkt_t */

typedef void (*transport_recv_cb_t)(uint32_t frame_id, const fountain_pkt_t *pkt);

/* is_sender: true = STA, connect to AP, send. false = AP, bind, recv. */
void transport_init(bool is_sender, transport_recv_cb_t recv_cb);

/* Send one coded packet for the given frame. Sender only. */
void transport_send(uint32_t frame_id, const fountain_pkt_t *pkt);
