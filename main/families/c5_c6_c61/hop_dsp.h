/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * Integer DSP of the slotted GFSK receiver (GFSKHOP, c5_hop.h): one packet per
 * capture at two samples per bit.  No ESP dependencies, so the host test
 * compiles the same code.  Dump words hold I in bits 0-9 and Q in bits 10-19. */
#pragma once
#include <stdint.h>
#include <string.h>
#ifndef HOP_ATTR
#define HOP_ATTR
#endif
typedef struct {
    unsigned pos;            /* sample where the sync word starts */
    unsigned nbytes, errs;   /* bytes after the sync word, sync bit errors */
    int32_t thr, dev;        /* decision threshold and half eye, in discriminator units per bit */
} hop_pkt_t;

/* Discriminator: d[k] = Im(y[k+1] conj y[k]) / 32 in host orientation (device Q
 * negated).  |y| <= 725 keeps d within 16 bits.  Returns the mean power. */
static uint32_t HOP_ATTR hop_discriminate(const uint32_t *w, unsigned n, int16_t *d) {
    int32_t pi = ((int32_t)(w[0] << 22)) >> 22, pq = ((int32_t)(w[0] << 12)) >> 22;
    uint64_t pow = 0; unsigned cnt = 0;
    for (unsigned k = 1; k < n; k++) {
        uint32_t x = w[k];
        int32_t yi = ((int32_t)(x << 22)) >> 22, yq = ((int32_t)(x << 12)) >> 22;
        d[k - 1] = (int16_t)((yi * pq - yq * pi) >> 5);
        if (!(k & 15u)) { pow += (uint32_t)(yi * yi + yq * yq); cnt++; }
        pi = yi; pq = yq;
    }
    return cnt ? (uint32_t)(pow / cnt) : 0;
}

/* Find the sync word in the first `search` positions and slice up to `len`
 * bytes.  The payload must start with the masked 24-bit prefix.  Returns 1 when
 * a packet was decoded. */
static int HOP_ATTR hop_decode(const int16_t *d, unsigned nd, unsigned search, uint32_t sync, unsigned maxerr,
                               uint32_t prefix, uint32_t mask, unsigned len, uint8_t *out, hop_pkt_t *pk) {
    if (nd < 64 + 48) return 0;
    if (search > nd - 64 - 48) search = nd - 64 - 48;
    int32_t best = INT32_MIN; unsigned at = 0;
    for (unsigned k = 0; k <= search; k++) {
        const int16_t *p = d + k; int32_t c = 0; uint32_t s = sync;
        for (unsigned j = 0; j < 32; j++, p += 2, s <<= 1) { int32_t v = p[0] + p[1]; c += (int32_t)s < 0 ? v : -v; }
        if (c > best) { best = c; at = k; }
    }
    const int16_t *p = d + at; int32_t s1 = 0, s0 = 0; unsigned n1 = 0;
    for (unsigned j = 0; j < 32; j++) { int32_t v = p[2 * j] + p[2 * j + 1]; if ((sync >> (31 - j)) & 1u) { s1 += v; n1++; } else s0 += v; }
    if (!n1 || n1 == 32) return 0;
    int32_t m1 = s1 / (int32_t)n1, m0 = s0 / (int32_t)(32 - n1), thr = (m1 + m0) / 2;
    if (m1 <= m0) return 0;
    unsigned errs = 0;
    for (unsigned j = 0; j < 32; j++) errs += (p[2 * j] + p[2 * j + 1] > thr) != ((sync >> (31 - j)) & 1u);
    if (errs > maxerr) return 0;
    p += 64;
    unsigned avail = (nd - at - 64) / 16; if (len > avail) len = avail;
    if (len < 3) return 0;
    for (unsigned b = 0; b < len; b++, p += 16) {
        unsigned v = 0;
        for (unsigned j = 0; j < 16; j += 2) v = (v << 1) | (unsigned)(p[j] + p[j + 1] > thr);
        out[b] = (uint8_t)v;
        if (b == 2 && ((((uint32_t)out[0] << 16 | (uint32_t)out[1] << 8 | out[2]) ^ prefix) & mask)) return 0;
    }
    pk->pos = at; pk->nbytes = len; pk->errs = errs; pk->thr = thr; pk->dev = (m1 - m0) / 2;
    return 1;
}
