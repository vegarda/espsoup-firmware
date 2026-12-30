/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * Integer DSP of the packet-train receiver (GFSKTRAIN, c5_train.h): every packet
 * behind a 32-bit sync word in a long burst, at two samples per bit, from 4+4-bit
 * PARLIO bytes (I in bits 0-3, Q in bits 4-7, two's complement).  No ESP
 * dependencies, so the host test compiles the same code. */
#pragma once
#include <stdint.h>
#ifndef TRAIN_ATTR
#define TRAIN_ATTR
#endif
#ifndef TRAIN_CRC
#define TRAIN_CRC(p, n) train_crc(p, n)
#endif
#define TRAIN_REC 4u             /* record header: u24 sample offset, u8 sync errors + 128 for a clean packet */

/* Phase of every byte in 1/256 turns, host orientation (device Q negated).
 * Codes are taken at their centre (code + 1/2).  Integer CORDIC, no libm. */
static void train_phase_table(uint8_t *ph) {
    static const uint16_t at[12] = {8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5};   /* atan(2^-k), 65536 = 1 turn */
    for (unsigned b = 0; b < 256; b++) {
        int i = (int)(b & 15u), q = (int)(b >> 4);
        if (i > 7) i -= 16;
        if (q > 7) q -= 16;
        int32_t x = (2 * i + 1) * 4096, y = -(2 * q + 1) * 4096; uint32_t a = 0;
        if (x < 0) { x = -x; y = -y; a = 32768; }
        for (unsigned k = 0; k < 12; k++) {
            int32_t nx = y > 0 ? x + (y >> k) : x - (y >> k), ny = y > 0 ? y - (x >> k) : y + (x >> k);
            if (y > 0) a += at[k]; else a -= at[k];
            x = nx; y = ny;
        }
        ph[b] = (uint8_t)((a + 128u) >> 8);
    }
}

/* Standard CRC-32 (the device uses the ROM function) */
static inline uint32_t train_crc(const uint8_t *p, unsigned n) {
    uint32_t c = ~0u;
    while (n--) { c ^= *p++; for (unsigned j = 0; j < 8; j++) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1u))); }
    return ~c;
}
/* Remove the opposite bit that follows every six equal bits.  in: first bit in bit 7; out: first bit in bit 0.
 * Returns 1 when n bytes were filled without a violation. */
static int TRAIN_ATTR train_unstuff(const uint8_t *in, unsigned len, uint8_t *out, unsigned n) {
    unsigned last = 2, run = 0, acc = 0, have = 0, done = 0;
    for (unsigned b = 0; b < len; b++) {
        unsigned v = in[b];
        for (unsigned j = 0; j < 8; j++) {
            unsigned x = (v >> 7) & 1u; v <<= 1;
            if (run == 6) { if (x == last) return 0; last = x; run = 1; continue; }
            if (x == last) run++; else { last = x; run = 1; }
            acc |= x << have;
            if (++have == 8) { out[done++] = (uint8_t)acc; if (done == n) return 1; acc = have = 0; }
        }
    }
    return 0;
}

/* Decoder state; positions are free-running sample counts, the ring size need not be a power of two. */
typedef struct {
    const uint8_t *ph, *ring; uint32_t ring_size;
    uint32_t sync; unsigned maxerr, len, skip;   /* skip: samples from one sync word to the next search */
    uint32_t pos, off;                           /* next sample and its ring offset */
    uint32_t sh[2]; unsigned fill;               /* bit history per sample phase */
    uint32_t last; unsigned longskip;            /* previous sync word; longskip: used after packets that far apart (0 = off) */
    uint32_t drop, dropmask; unsigned dropped, found;
    unsigned clean; uint32_t cleancrc;
    const uint8_t *skipset; unsigned skipat;      /* clean packets whose byte `skipat` is in this 256-bit set are only counted */
    unsigned fine; int32_t rate;  /* packets of at least `fine` bytes are sampled between two samples (0 = off); rate: how
                                   * much later the sender's bits get, in 1/65536 sample per byte */
    uint32_t raw;           /* unstuffed size incl. CRC (0 = off) and the CRC-32 over it that marks a good packet */
      /* packets whose first 32 bits match are counted, not stored (mask 0 = off) */
} train_t;

static inline uint32_t train_pop(uint32_t v) {
    v -= (v >> 1) & 0x55555555u; v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    return (((v + (v >> 4)) & 0x0f0f0f0fu) * 0x01010101u) >> 24;
}
static void train_seek(train_t *t, uint32_t pos, uint32_t off) { t->pos = pos; t->off = off % t->ring_size; t->fill = 0; t->last = pos; t->dropped = t->found = 0; t->raw = 0; }
static inline uint32_t train_wrap(const train_t *t, uint32_t o) { return o >= t->ring_size ? o - t->ring_size : o; }
/* Phase step over one bit that starts at ring offset o. */
static inline int32_t train_step(const train_t *t, uint32_t o) {
    return (int8_t)(uint8_t)(t->ph[t->ring[train_wrap(t, o + 2)]] - t->ph[t->ring[o]]);
}

/* Bits of a long packet.  At two samples per bit the nearest sample can be a quarter bit off, and the clocks drift
 * apart over a thousand bytes.  So the phase step is interpolated between two sample positions: the place comes from
 * the eye opening of the sync word at three positions, and moves by t->rate per byte. */
static void TRAIN_ATTR train_bits_fine(const train_t *t, uint32_t start, uint32_t so, int32_t e0, int32_t e1, int32_t thr, uint8_t *r) {
    (void)start;
    /* e[i]: eye at so + i - 1.  The best of the middle ones and its two neighbours give a parabola. */
    int32_t e[4] = {0, e0, e1, 0}; uint32_t a = so ? so - 1 : t->ring_size - 1, c = train_wrap(t, so + 2);
    for (unsigned j = 0; j < 32; j++) {
        int32_t x = train_step(t, a), y = train_step(t, c);
        if ((t->sync >> (31 - j)) & 1u) { e[0] += x; e[3] += y; } else { e[0] -= x; e[3] -= y; }
        a = train_wrap(t, a + 2); c = train_wrap(t, c + 2);
    }
    unsigned m = e1 > e0 ? 2 : 1;
    int32_t bend = 2 * e[m] - e[m - 1] - e[m + 1], pos = bend > 0 ? (e[m + 1] - e[m - 1]) * 32768 / bend : 0;
    if (pos > 32768) pos = 32768;
    if (pos < -32768) pos = -32768;
    pos += (int32_t)(m - 1) * 65536;                    /* samples after `so`, times 65536 */
    if (pos < 0) pos = 0;
    uint32_t q = train_wrap(t, so + 64);
    for (unsigned b = 0; b < t->len; b++, pos += t->rate) {
        uint32_t o = train_wrap(t, q + (uint32_t)(pos >> 16)); const int32_t w = (pos >> 8) & 255, u = 256 - w, limit = thr * 256;
        unsigned v = 0;
        if (o + 20 < t->ring_size) {
            const uint8_t *s = t->ring + o, *ph = t->ph; int32_t p0 = ph[s[0]], p1 = ph[s[1]];
            for (unsigned j = 0; j < 8; j++) {
                s += 2;
                int32_t n0 = ph[s[0]], n1 = ph[s[1]];
                v = (v << 1) | (unsigned)((int8_t)(uint8_t)(n0 - p0) * u + (int8_t)(uint8_t)(n1 - p1) * w > limit);
                p0 = n0; p1 = n1;
            }
        } else for (unsigned j = 0; j < 8; j++) { v = (v << 1) | (unsigned)(train_step(t, o) * u + train_step(t, train_wrap(t, o + 1)) * w > limit); o = train_wrap(t, o + 2); }
        r[b] = (uint8_t)v;
        q = train_wrap(t, q + 16);
    }
}

/* Decode until `end` (samples available, exclusive).  Packets that do not fit yet are left for the next call.
 * Appends records of TRAIN_REC + len bytes to out and returns the bytes written; *first = position of the
 * first sync word found in this call (unchanged when none). */
static unsigned TRAIN_ATTR train_decode(train_t *t, uint32_t end, uint8_t *out, unsigned room, uint32_t base, uint32_t *first) {
    unsigned used = 0; const uint32_t need = 2 + 2 + 16u * t->len + (t->fine ? 2u : 0u);
    while ((int32_t)(end - t->pos) >= 3) {
        /* Fast scan of the contiguous part.  Stops on a sample that may complete a sync word, without consuming it. */
        if (t->fill >= 63 && t->off + 8 < t->ring_size) {
            uint32_t n = end - t->pos - 2, room_ = t->ring_size - t->off - 4;
            if (n > room_) n = room_;
            const uint8_t *c = t->ring + t->off, *ph = t->ph; const uint8_t *const c0 = c, *const ce = c + (n & ~1u);
            const uint32_t sync = t->sync; const unsigned odd = t->pos & 1u;
            uint32_t h0 = t->sh[odd], h1 = t->sh[odd ^ 1u]; int32_t a0 = ph[c[0]], a1 = ph[c[1]];
            while (c < ce) {
                int32_t b0 = ph[c[2]], b1 = ph[c[3]];
                uint32_t n0 = (h0 << 1) | (((uint32_t)(a0 - b0) >> 7) & 1u), x = n0 ^ sync;
                x &= x - 1; x &= x - 1; x &= x - 1; x &= x - 1;
                if (!x) break;
                uint32_t n1 = (h1 << 1) | (((uint32_t)(a1 - b1) >> 7) & 1u); x = n1 ^ sync;
                x &= x - 1; x &= x - 1; x &= x - 1; x &= x - 1;
                if (!x) break;
                h0 = n0; h1 = n1; a0 = b0; a1 = b1; c += 2;
            }
            t->sh[odd] = h0; t->sh[odd ^ 1u] = h1; t->pos += (uint32_t)(c - c0); t->off += (uint32_t)(c - c0);
            if ((int32_t)(end - t->pos) < 3) break;
        }
        uint32_t o = t->off, p = t->pos & 1u;
        int32_t s = train_step(t, o);
        uint32_t h = t->sh[p] = (t->sh[p] << 1) | (uint32_t)(s > 0 || s == -128);
        if (t->fill < 64) t->fill++;
        if (t->fill >= 63) {
            uint32_t x = h ^ t->sync;
            if (train_pop(x) <= t->maxerr) {
                if ((int32_t)(end - t->pos) < (int32_t)need) { t->sh[p] >>= 1; t->fill--; return used; }
                uint32_t start = t->pos - 62, so = o >= 62 ? o - 62 : o + t->ring_size - 62;
                /* two samples per bit: this phase or the next one, whichever has the wider eye */
                int32_t e0 = 0, e1 = 0, s1 = 0, s0 = 0, r1 = 0, r0 = 0; unsigned n1 = 0;
                uint32_t q = so;
                for (unsigned j = 0; j < 32; j++) {
                    int32_t a = train_step(t, q), b = train_step(t, train_wrap(t, q + 1));
                    if ((t->sync >> (31 - j)) & 1u) { e0 += a; e1 += b; s1 += a; r1 += b; n1++; } else { e0 -= a; e1 -= b; s0 += a; r0 += b; }
                    q = train_wrap(t, q + 2);
                }
                int32_t thr;
                if (e1 > e0) { start++; q = train_wrap(t, q + 1); s1 = r1; s0 = r0; }
                thr = n1 && n1 < 32 ? (s1 / (int32_t)n1 + s0 / (int32_t)(32 - n1)) / 2 : 0;
                if (used + TRAIN_REC + t->len > room) return used;
                uint8_t *r = out + used; uint32_t rel = start - base;
                r[0] = rel; r[1] = rel >> 8; r[2] = rel >> 16; r[3] = train_pop(x);
                r += TRAIN_REC;
                if (t->fine && t->len >= t->fine) train_bits_fine(t, start, so, e0, e1, thr, r);
                else for (unsigned b = 0; b < t->len; b++) {
                    unsigned v = 0;
                    if (q + 18 < t->ring_size) {
                        const uint8_t *c = t->ring + q; int32_t a = t->ph[c[0]];
                        for (unsigned j = 0; j < 8; j++) { int32_t n = t->ph[c[2 * j + 2]]; v = (v << 1) | (unsigned)((int8_t)(uint8_t)(n - a) > thr); a = n; }
                        q += 16;
                    } else for (unsigned j = 0; j < 8; j++) { v = (v << 1) | (unsigned)(train_step(t, q) > thr); q = train_wrap(t, q + 2); }
                    r[b] = (uint8_t)v;
                }
                if (!t->found++) *first = start;
                if (t->dropmask && !((((uint32_t)r[0] << 24 | (uint32_t)r[1] << 16 | (uint32_t)r[2] << 8 | r[3]) ^ t->drop) & t->dropmask)) t->dropped++;
                else {
                    uint8_t u[256]; unsigned size = t->len;
                    if (t->clean && train_unstuff(r, t->len, u, t->clean) && TRAIN_CRC(u, t->clean) == t->cleancrc) {
                        size = t->clean - 4;
                        for (unsigned b = 0; b < size; b++) r[b] = u[b];
                        out[used + 3] |= 128;
                        if (t->skipset && (t->skipset[u[t->skipat] >> 3] >> (u[t->skipat] & 7u)) & 1u) size = 0;
                    }
                    /* Control packets are sent several times in a row: keep the first copy */
                    unsigned same = size == t->len && t->clean && t->raw && t->raw - 1 + TRAIN_REC + size == used ? 1 : 0;
                    for (unsigned b = 0; same && b < 32 && b < size; b++) same = r[b] == out[t->raw - 1 + TRAIN_REC + b];
                    if (!size) t->dropped++;
                    else if (!same) { t->raw = size == t->len ? used + 1 : 0; used += TRAIN_REC + size; }
                }
                /* jump close to the next sync word */
                uint32_t to = start + (t->longskip && start - t->last >= t->longskip && start - t->last < t->longskip + 64 ? t->longskip : t->skip), d = to - t->pos;
                t->last = start;
                t->pos = to; t->off = (t->off + d) % t->ring_size; t->fill = 0;
                continue;
            }
        }
        t->pos++; t->off = train_wrap(t, o + 1);
    }
    return used;
}
