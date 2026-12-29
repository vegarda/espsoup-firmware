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
#define TRAIN_REC 6u             /* record header: u32 sample offset, u8 sync errors, u8 bytes */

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

/* Decoder state; positions are free-running sample counts, the ring size need not be a power of two. */
typedef struct {
    const uint8_t *ph, *ring; uint32_t ring_size;
    uint32_t sync; unsigned maxerr, len, skip;   /* skip: samples from one sync word to the next search */
    uint32_t pos, off;                           /* next sample and its ring offset */
    uint32_t sh[2]; unsigned fill;               /* bit history per sample phase */
} train_t;

static inline uint32_t train_pop(uint32_t v) {
    v -= (v >> 1) & 0x55555555u; v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    return (((v + (v >> 4)) & 0x0f0f0f0fu) * 0x01010101u) >> 24;
}
static void train_seek(train_t *t, uint32_t pos, uint32_t off) { t->pos = pos; t->off = off % t->ring_size; t->fill = 0; }
static inline uint32_t train_wrap(const train_t *t, uint32_t o) { return o >= t->ring_size ? o - t->ring_size : o; }
/* Phase step over one bit that starts at ring offset o. */
static inline int32_t train_step(const train_t *t, uint32_t o) {
    return (int8_t)(uint8_t)(t->ph[t->ring[train_wrap(t, o + 2)]] - t->ph[t->ring[o]]);
}

/* Decode until `end` (samples available, exclusive).  Packets that do not fit yet are left for the next call.
 * Appends records of TRAIN_REC + len bytes to out and returns the bytes written; *first = position of the
 * first sync word found in this call (unchanged when none). */
static unsigned TRAIN_ATTR train_decode(train_t *t, uint32_t end, uint8_t *out, unsigned room, uint32_t base, uint32_t *first) {
    unsigned used = 0; const uint32_t need = 2 + 2 + 16u * t->len;
    while ((int32_t)(end - t->pos) >= 3) {
        uint32_t o = t->off, p = t->pos & 1u;
        int32_t s = train_step(t, o);
        uint32_t h = t->sh[p] = (t->sh[p] << 1) | (uint32_t)(s > 0);
        if (t->fill < 64) t->fill++;
        if (t->fill >= 63) {
            uint32_t x = h ^ t->sync;
            /* the preamble differs in the low byte almost always: cheap test first */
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
                r[0] = rel; r[1] = rel >> 8; r[2] = rel >> 16; r[3] = rel >> 24; r[4] = train_pop(x); r[5] = t->len;
                r += TRAIN_REC;
                for (unsigned b = 0; b < t->len; b++) {
                    unsigned v = 0;
                    if (q + 18 < t->ring_size) {
                        const uint8_t *c = t->ring + q; int32_t a = t->ph[c[0]];
                        for (unsigned j = 0; j < 8; j++) { int32_t n = t->ph[c[2 * j + 2]]; v = (v << 1) | (unsigned)((int8_t)(uint8_t)(n - a) > thr); a = n; }
                        q += 16;
                    } else for (unsigned j = 0; j < 8; j++) { v = (v << 1) | (unsigned)(train_step(t, q) > thr); q = train_wrap(t, q + 2); }
                    r[b] = (uint8_t)v;
                }
                if (!used) *first = start;
                used += TRAIN_REC + t->len;
                /* jump close to the next sync word */
                uint32_t to = start + t->skip, d = to - t->pos;
                t->pos = to; t->off = (t->off + d) % t->ring_size; t->fill = 0;
                continue;
            }
        }
        t->pos++; t->off = train_wrap(t, o + 1);
    }
    return used;
}
