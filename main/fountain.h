#pragma once
/*
 * fountain.h  —  LT (Luby Transform) Fountain Code over GF(2)
 *
 * ═══════════════════════════════════════════════════════════════════
 *  WHAT IS A FOUNTAIN CODE?
 * ═══════════════════════════════════════════════════════════════════
 *
 *  Classical FEC (e.g. RFC 5109 XOR parity):
 *    - Send N data packets + 1 parity packet every block.
 *    - Only recovers if you know *which* packet was lost.
 *    - Needs retransmission / ACKs when multiple packets drop.
 *
 *  Fountain code (this file):
 *    - The sender generates an endless stream of CODED packets.
 *    - Each coded packet = XOR of a random *subset* of the N source chunks.
 *    - There are no separate "data" vs "parity" packets — every packet is
 *      one linear equation over the N unknowns; all bits are "data" in that
 *      sense (unlike Hamming/RAID where parity bits are distinct).
 *    - Code rate is flexible: from N source chunks you can send 1.001×N
 *      coded packets (minimal overhead) or arbitrarily many; the encoder
 *      never runs out (next_seed can grow without bound).
 *    - The receiver buffers incoming packets and solves for the originals.
 *    - NO ACKs, NO retransmit, NO knowledge of which packets were lost.
 *    - Any ~N received packets are enough to reconstruct all N originals.
 *
 * ═══════════════════════════════════════════════════════════════════
 *  THE MATH (GF(2) linear algebra)
 * ═══════════════════════════════════════════════════════════════════
 *
 *  Let x₀ … x_{N-1} be the N source chunks (unknowns).
 *  Each coded packet is one equation over GF(2):
 *
 *      codeword_k  =  x_{i₁}  XOR  x_{i₂}  XOR  …  XOR  x_{iₐ}
 *
 *  Written as a row in a binary matrix A:
 *
 *      A · x  =  c      (over GF(2), i.e. mod 2)
 *
 *  Once the receiver has accumulated N linearly independent rows,
 *  it can solve the system (Gaussian elimination over GF(2)).
 *
 *  LT codes avoid full Gaussian elimination with *belief propagation*
 *  (a.k.a. "peeling"):
 *    1. Find any degree-1 equation (one unknown) → solve immediately.
 *    2. Substitute that unknown into every other equation it appears in.
 *       (XOR it out → reduces those equations' degree by 1.)
 *    3. Repeat until all chunks are found.
 *
 * ═══════════════════════════════════════════════════════════════════
 *  DEGREE DISTRIBUTION — why it matters
 * ═══════════════════════════════════════════════════════════════════
 *
 *  "Degree" = how many source chunks are XORed into one coded packet.
 *
 *  If every coded packet had degree N (all chunks XORed together),
 *  the matrix rows would all be the same — rank 1 — useless.
 *
 *  If every packet had degree 1 (just one chunk, unencoded),
 *  you'd need to receive every distinct chunk at least once — very
 *  sensitive to erasures (birthday problem).
 *
 *  The *Ideal Soliton* distribution (Luby 2002) is the sweet spot:
 *      ρ(1)   = 1/N
 *      ρ(d)   = 1 / (d · (d-1))   for d = 2 … N
 *
 *  In expectation, exactly one degree-1 packet starts the peeling,
 *  and enough degree-2+ packets propagate it.  In practice the
 *  *Robust Soliton* (a small tweak) performs better; we use a
 *  simplified version here that works well for small N.
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ── Tunable constants ──────────────────────────────────────────────────── */

#define CHUNK_SIZE      128u    /* bytes per source symbol                   */
#define MAX_CHUNKS       64u    /* maximum source symbols (= max 8 KB source)*/
#define MAX_CODED_PKTS  256u    /* coded-packet buffer depth in the decoder  */

/* ── Wire format ────────────────────────────────────────────────────────── */
/*
 * Every over-the-air packet is exactly PKT_TOTAL_SIZE bytes:
 *
 *   ┌──────────┬──────────┬───────────┬──────────────────────────────────┐
 *   │ seed (4) │ N    (2) │ len   (2) │ data  (CHUNK_SIZE = 128 bytes)   │
 *   └──────────┴──────────┴───────────┴──────────────────────────────────┘
 *   total = 136 bytes  (UDP payload adds 4-byte frame_id in transport layer)
 *
 *   seed  : the PRNG seed that reproducibly determines which source
 *           chunks are XORed together.  Both encoder and decoder call
 *           the same build_neighbors(seed, N) function to reconstruct
 *           the set — the seed IS the equation descriptor.
 *   N     : total source chunk count (so receiver knows when it's done).
 *   len   : original data byte count (to strip zero-padding on last chunk).
 *   data  : XOR of the selected source chunks.
 */
#define PKT_HDR_SIZE    8u
#define PKT_TOTAL_SIZE  (PKT_HDR_SIZE + CHUNK_SIZE)   /* = 136 */

typedef struct __attribute__((packed)) {
    uint32_t seed;
    uint16_t n_chunks;
    uint16_t total_len;
    uint8_t  data[CHUNK_SIZE];
} fountain_pkt_t;

/* ── Encoder ────────────────────────────────────────────────────────────── */

typedef struct {
    const uint8_t *src;         /* pointer to original data in flash/RAM     */
    uint16_t       n_chunks;    /* = ceil(total_len / CHUNK_SIZE)            */
    uint16_t       total_len;   /* original byte count                       */
    uint32_t       next_seed;   /* auto-increments → each call yields new pkt*/
} fountain_enc_t;

/* Initialise encoder over src[0..len-1]. */
void fountain_enc_init(fountain_enc_t *enc, const uint8_t *src, size_t len);

/* Produce the next coded packet.  Call repeatedly (endlessly) to spray
 * the wireless channel.  Every call emits a different equation. */
void fountain_enc_next(fountain_enc_t *enc, fountain_pkt_t *out);

/* ── Decoder ────────────────────────────────────────────────────────────── */

/*
 * We represent "which source chunks a coded packet covers" as a bitmask.
 * MAX_CHUNKS ≤ 64, so two uint32_t words (= 64 bits) is enough.
 */
#define MASK_WORDS  ((MAX_CHUNKS + 31u) / 32u)   /* = 2 for MAX_CHUNKS=64 */

typedef struct {
    uint32_t neighbors[MASK_WORDS]; /* bitmask: bit i set ↔ chunk i is in this pkt */
    uint8_t  data[CHUNK_SIZE];      /* XOR residual (shrinks as chunks are peeled)  */
} coded_slot_t;

typedef struct {
    uint16_t     n_chunks;
    uint16_t     total_len;

    /* Recovered source chunks */
    bool         solved[MAX_CHUNKS];
    uint8_t      chunks[MAX_CHUNKS][CHUNK_SIZE]; /* 64 × 128 = 8 KB */
    uint32_t     n_solved;

    /* Buffer of not-yet-fully-peeled coded packets */
    coded_slot_t buf[MAX_CODED_PKTS];            /* 256 × (8+128) = ~35 KB */
    uint32_t     n_buf;

    bool         done;  /* true once n_solved == n_chunks */
} fountain_dec_t;

/* Reset decoder state (call before a new transfer). */
void fountain_dec_init(fountain_dec_t *dec);

/* Feed one received packet into the decoder.
 * Returns true when all source chunks have been recovered. */
bool fountain_dec_feed(fountain_dec_t *dec, const fountain_pkt_t *pkt);

/* Copy the recovered data out.  Only meaningful after done==true.
 * Returns number of bytes written. */
size_t fountain_dec_get(const fountain_dec_t *dec, uint8_t *out, size_t max_len);
