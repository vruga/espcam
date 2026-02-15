/*
 * fountain.c  —  LT Fountain Code encoder / decoder (GF(2) / XOR arithmetic)
 *
 * Three distinct responsibilities live here:
 *
 *   1. PRNG  — a fast, seedable Linear Congruential Generator (LCG).
 *              Both encoder and decoder call it with the same seed to
 *              reconstruct identical neighbor sets without transmitting them.
 *
 *   2. Degree distribution  — samples a "degree" d from a distribution
 *              that makes belief-propagation decoding efficient.
 *
 *   3. Encoder  — XORs d randomly chosen source chunks together.
 *
 *   4. Decoder  — belief propagation (peeling) over a binary matrix:
 *              a) accumulate coded packets as matrix rows
 *              b) whenever a row has degree 1, its unknown chunk is solved
 *              c) substitute (XOR) that chunk into every other row that
 *                 contains it, reducing their degree
 *              d) repeat until all chunks are found
 */

#include "fountain.h"
#include <string.h>
#include <stdlib.h>   /* abs() */

/* ════════════════════════════════════════════════════════════════════════════
 * 1. PRNG  — Numerical Recipes LCG (32-bit)
 *
 *    state_{n+1} = state_n * 1664525 + 1013904223   (mod 2³²)
 *
 *    Period = 2³².  Fast, no division, hardware-friendly.
 *    We derive all randomness (degree + subset selection) from one seed.
 * ════════════════════════════════════════════════════════════════════════════ */
static inline uint32_t lcg(uint32_t *s) {
    *s = (*s) * 1664525u + 1013904223u;
    return *s;
}

/* ════════════════════════════════════════════════════════════════════════════
 * 2. Degree distribution  — simplified Robust Soliton
 *
 *    We need a degree d ∈ [1, N] drawn from a distribution that ensures:
 *      (a) enough degree-1 packets to start peeling
 *      (b) enough mid-degree packets to propagate peeling to all chunks
 *      (c) not too many high-degree packets (they waste bandwidth)
 *
 *    Ideal Soliton CDF (closed form, easy to invert):
 *        CDF(1) = 1/N
 *        CDF(d) = 1/N + 1 - 1/d    for d ≥ 2
 *              ≈ 1 - 1/d            for large N
 *
 *    Inversion:  given uniform u ∈ [0,1),
 *        d = 1                     if u < 1/N
 *        d = floor(1/(1 - u))      otherwise   (clamped to [2, N])
 *
 *    We also apply a "boost": extra probability mass at degree 1 and 2
 *    to ensure reliable decoding at small N (N=32 in the demo).
 * ════════════════════════════════════════════════════════════════════════════ */
static uint16_t sample_degree(uint32_t *rng, uint16_t n) {
    uint32_t r = lcg(rng);

    /* r is uniform in [0, 2³²-1].  Scale to [0, 10000) for easy percentages. */
    uint32_t u = r % 10000u;

    /* Degree 1: 1/N probability.  For N=32 that's 312/10000 ≈ 3.1%.
     * We boost it slightly to 5% so peeling always kicks off quickly.       */
    uint32_t thresh1 = (uint32_t)(10000u / n);
    if (thresh1 < 200u) thresh1 = 200u;   /* floor at 2% for large N */
    if (u < thresh1) return 1;

    /* Degree 2: heavy probability mass (Soliton peaks here at 50%).         */
    if (u < thresh1 + 4000u) return 2;

    /* Degree 3..N: tail from the ideal Soliton CDF inversion.
     * CDF(d) ≈ 1 - 1/d  →  d = 1 / (1 - CDF)
     * Remaining probability mass:  (10000 - thresh1 - 4000) / 10000        */
    uint32_t rem = 10000u - thresh1 - 4000u;
    uint32_t t   = u - thresh1 - 4000u;        /* t ∈ [0, rem) */

    /* Map t/rem → 1/(1 - x) via integer reciprocal.
     * d_approx = rem / (rem - t)  but capped at n.                          */
    uint16_t d = (uint16_t)(rem / (rem - t + 1u)) + 3u;
    if (d > n) d = n;
    return d;
}

/* ════════════════════════════════════════════════════════════════════════════
 * 3. Bitmask helpers (operate on MASK_WORDS uint32_t words)
 * ════════════════════════════════════════════════════════════════════════════ */
static inline void mask_set(uint32_t *m, uint16_t i) {
    m[i >> 5] |= (1u << (i & 31u));
}
static inline bool mask_get(const uint32_t *m, uint16_t i) {
    return (m[i >> 5] >> (i & 31u)) & 1u;
}
static inline void mask_flip(uint32_t *m, uint16_t i) {
    m[i >> 5] ^= (1u << (i & 31u));
}
static inline void mask_xor_into(uint32_t *dst, const uint32_t *src) {
    for (int w = 0; w < MASK_WORDS; w++) dst[w] ^= src[w];
}
static inline uint32_t mask_popcount(const uint32_t *m) {
    uint32_t c = 0;
    for (int w = 0; w < MASK_WORDS; w++) c += __builtin_popcount(m[w]);
    return c;
}
static inline void mask_zero(uint32_t *m) {
    for (int w = 0; w < MASK_WORDS; w++) m[w] = 0;
}
/* Return index of the single set bit, or -1 if not exactly 1 bit is set.   */
static int16_t mask_singleton(const uint32_t *m) {
    for (int w = 0; w < MASK_WORDS; w++) {
        if (m[w]) return (int16_t)((w << 5) + __builtin_ctz(m[w]));
    }
    return -1;
}

/* ════════════════════════════════════════════════════════════════════════════
 * 4. build_neighbors — shared "coin flip" used by both encoder and decoder
 *
 *    Given seed and N, deterministically selects a degree-d subset of
 *    {0, 1, …, N-1} using a partial Fisher-Yates shuffle.
 *
 *    Because it's deterministic, the receiver can reconstruct the *exact*
 *    same subset from the 4-byte seed field — no extra transmission needed.
 * ════════════════════════════════════════════════════════════════════════════ */
static void build_neighbors(uint32_t seed, uint16_t n, uint32_t *mask_out) {
    uint32_t rng  = seed;
    uint16_t d    = sample_degree(&rng, n);

    mask_zero(mask_out);

    /*
     * Partial Fisher-Yates: maintain an implicit "remaining" array [0..n-1].
     * Each step, swap position i with a random position j ≥ i, then select i.
     * This picks d distinct indices uniformly without replacement.
     */
    uint16_t sel[MAX_CHUNKS];
    for (uint16_t i = 0; i < n; i++) sel[i] = i;

    for (uint16_t i = 0; i < d; i++) {
        uint32_t j = i + (lcg(&rng) % (uint32_t)(n - i));
        /* swap */
        uint16_t tmp = sel[i]; sel[i] = sel[j]; sel[j] = tmp;
        mask_set(mask_out, sel[i]);
    }
}

/* ════════════════════════════════════════════════════════════════════════════
 * ENCODER
 * ════════════════════════════════════════════════════════════════════════════ */

void fountain_enc_init(fountain_enc_t *enc, const uint8_t *src, size_t len) {
    enc->src       = src;
    enc->total_len = (uint16_t)len;
    enc->n_chunks  = (uint16_t)((len + CHUNK_SIZE - 1u) / CHUNK_SIZE);
    enc->next_seed = 0;
}

/*
 * fountain_enc_next — produce one coded packet
 *
 *   1. Pick the next seed (deterministic, so decoder can reproduce the mask).
 *   2. Call build_neighbors → get bitmask of which source chunks to combine.
 *   3. XOR those chunks together into out->data.
 *
 * The output is one row of the matrix  A · x = c:
 *   c = x_{i₁} XOR x_{i₂} XOR … XOR x_{iₐ}
 */
void fountain_enc_next(fountain_enc_t *enc, fountain_pkt_t *out) {
    uint32_t seed  = enc->next_seed++;
    out->seed      = seed;
    out->n_chunks  = enc->n_chunks;
    out->total_len = enc->total_len;

    memset(out->data, 0, CHUNK_SIZE);

    uint32_t mask[MASK_WORDS];
    build_neighbors(seed, enc->n_chunks, mask);

    for (uint16_t i = 0; i < enc->n_chunks; i++) {
        if (!mask_get(mask, i)) continue;

        const uint8_t *chunk_start = enc->src + (size_t)i * CHUNK_SIZE;

        /* How many real bytes does this chunk hold?
         * The last chunk might be shorter; unoccupied bytes are treated as 0. */
        size_t chunk_bytes = CHUNK_SIZE;
        size_t chunk_end   = (size_t)(i + 1u) * CHUNK_SIZE;
        if (chunk_end > enc->total_len) {
            chunk_bytes = enc->total_len - (size_t)i * CHUNK_SIZE;
        }

        /* GF(2) addition = XOR */
        for (size_t b = 0; b < chunk_bytes; b++) {
            out->data[b] ^= chunk_start[b];
        }
        /* Bytes beyond chunk_bytes stay 0 → XOR with 0 = no-op, correct. */
    }
}

/* ════════════════════════════════════════════════════════════════════════════
 * DECODER — belief propagation (peeling decoder)
 *
 *  State:
 *    dec->solved[i]  / dec->chunks[i] — already-recovered source chunks
 *    dec->buf[]                        — coded packets still being peeled
 *
 *  On each incoming packet:
 *    1. Reconstruct its neighbor mask from the seed.
 *    2. Cancel out (XOR away) any already-known chunks.
 *       → This "reduces" the equation: fewer unknowns.
 *    3. If degree drops to 1: we just solved a new chunk.
 *       Propagate that chunk through the entire buffer (step 2 for all).
 *       Repeat until no more degree-1 packets remain in buffer.
 *    4. Otherwise: store in buffer for later peeling.
 * ════════════════════════════════════════════════════════════════════════════ */

void fountain_dec_init(fountain_dec_t *dec) {
    memset(dec, 0, sizeof(*dec));
}

/*
 * propagate — substitute one newly-solved chunk into every buffered packet
 *
 *   For every buffered coded packet that contains chunk ci:
 *     packet.data XOR= chunks[ci]   (removes the known term from the equation)
 *     packet.neighbors[ci] = 0      (that unknown is gone)
 *
 *   This may reduce some packets to degree 1, enabling further peeling.
 */
static void propagate(fountain_dec_t *dec, uint16_t ci) {
    const uint8_t *val = dec->chunks[ci];

    for (uint32_t p = 0; p < dec->n_buf; p++) {
        coded_slot_t *slot = &dec->buf[p];

        if (!mask_get(slot->neighbors, ci)) continue;  /* chunk not in this pkt */

        /* XOR the known value out of the residual */
        for (int b = 0; b < CHUNK_SIZE; b++) slot->data[b] ^= val[b];

        /* Remove from neighbor mask */
        mask_flip(slot->neighbors, ci);
    }
}

bool fountain_dec_feed(fountain_dec_t *dec, const fountain_pkt_t *pkt) {
    if (dec->done) return true;

    /* First packet tells us N and the original byte count. */
    if (dec->n_chunks == 0) {
        dec->n_chunks  = pkt->n_chunks;
        dec->total_len = pkt->total_len;
    }
    uint16_t n = dec->n_chunks;

    /* ── Step 1: Reconstruct the neighbor mask from the seed ── */
    uint32_t mask[MASK_WORDS];
    build_neighbors(pkt->seed, n, mask);

    /* ── Step 2: Cancel already-solved chunks ── */
    uint8_t data[CHUNK_SIZE];
    memcpy(data, pkt->data, CHUNK_SIZE);

    for (uint16_t i = 0; i < n; i++) {
        if (!mask_get(mask, i)) continue;
        if (!dec->solved[i])    continue;

        /* chunk i is known: XOR it out of this equation */
        for (int b = 0; b < CHUNK_SIZE; b++) data[b] ^= dec->chunks[i][b];
        mask_flip(mask, i);
    }

    uint32_t deg = mask_popcount(mask);
    if (deg == 0) return dec->done;   /* fully redundant, nothing new */

    /* ── Step 3 / 4: Peel or buffer ── */
    if (deg == 1) {
        /*
         * This coded packet has exactly ONE unknown: it IS that chunk's value.
         * Solve it, then propagate through the buffer to wake up more degree-1 pkts.
         */
        int16_t ci = mask_singleton(mask);
        if (ci >= 0 && !dec->solved[ci]) {
            memcpy(dec->chunks[ci], data, CHUNK_SIZE);
            dec->solved[ci] = true;
            dec->n_solved++;
            propagate(dec, (uint16_t)ci);
        }
    } else {
        /* Still has multiple unknowns — park it in the buffer. */
        if (dec->n_buf < MAX_CODED_PKTS) {
            memcpy(dec->buf[dec->n_buf].neighbors, mask, sizeof(mask));
            memcpy(dec->buf[dec->n_buf].data, data, CHUNK_SIZE);
            dec->n_buf++;
        }
        /* Buffer full: this packet is dropped.  With a deep enough buffer
         * (MAX_CODED_PKTS >> N), this almost never matters in practice.  */
    }

    /*
     * After every insertion, scan the buffer for newly created degree-1 slots.
     * This is the "propagation wave": solving one chunk cascades to others.
     *
     * We restart the scan after each new solve because propagate() may
     * have reduced *earlier* slots (already scanned) down to degree 1.
     */
    bool progress = true;
    while (progress) {
        progress = false;
        for (uint32_t p = 0; p < dec->n_buf; p++) {
            if (mask_popcount(dec->buf[p].neighbors) != 1) continue;

            int16_t ci = mask_singleton(dec->buf[p].neighbors);
            if (ci < 0 || dec->solved[ci]) continue;

            memcpy(dec->chunks[ci], dec->buf[p].data, CHUNK_SIZE);
            dec->solved[ci] = true;
            dec->n_solved++;
            propagate(dec, (uint16_t)ci);
            progress = true;
            break;   /* restart scan — earlier slots may now be degree 1 */
        }
    }

    if (dec->n_solved == n) dec->done = true;
    return dec->done;
}

size_t fountain_dec_get(const fountain_dec_t *dec, uint8_t *out, size_t max_len) {
    if (!dec->done) return 0;

    size_t copy_len = (dec->total_len < max_len) ? dec->total_len : max_len;

    for (uint16_t i = 0; i < dec->n_chunks; i++) {
        size_t off = (size_t)i * CHUNK_SIZE;
        if (off >= copy_len) break;
        size_t n = CHUNK_SIZE;
        if (off + n > copy_len) n = copy_len - off;
        memcpy(out + off, dec->chunks[i], n);
    }
    return copy_len;
}
