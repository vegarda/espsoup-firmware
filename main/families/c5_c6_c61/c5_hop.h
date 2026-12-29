/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * ESP32-C5 slotted, frequency-hopping GFSK receiver (ESPsoup extension, receive
 * only), included by c5_opt.h (CAPS GFSKHOP).  One capture per time slot on
 * that slot's channel: packet k is decoded from the heap while the dump records
 * packet k+1.  The host supplies the schedule and may edit it during a run.
 * See docs/espsoup-c5.md. */
#pragma once
#define HOP_ATTR IRAM_ATTR
#include "hop_dsp.h"
#define HOP_WORDS 14592u          /* 1.824 ms at 8 MS/s */
#define HOP_LEAD_US 30            /* capture starts this long before the expected sync word */
#define HOP_SEARCH 720u           /* sync search range in samples (90 us) */
#define HOP_SLOTS 128u
#define HOP_DIV 4u                /* 8 MS/s */
static uint32_t hop_khz[HOP_SLOTS];

/* Kilohertz LO step inside the 2.4 GHz band.  prepare_rx() has set up the band,
 * gain and receive path; only the PLL has to move. */
static void hop_tune(uint32_t khz) {
    unsigned mhz = (khz + 500) / 1000;
    phy_set_rf_freq_offset(phy_param[49], mhz, (int)khz - (int)mhz * 1000);
}
static bool hop_khz_valid(uint32_t khz) { return !khz || (khz >= 2400000u && khz <= 2500000u); }

/* HOPMAP <first slot> <khz> [<khz> ...]: 0 = leave the slot out */
static bool hop_map_line(const char *s) {
    unsigned at, n = 0; int used; uint32_t v[16];
    if (sscanf(s, "%u%n", &at, &used) != 1) return false;
    s += used;
    while (n < 16 && sscanf(s, " %" SCNu32 "%n", &v[n], &used) == 1) { if (!hop_khz_valid(v[n])) return false; n++; s += used; }
    while (*s == ' ') s++;
    if (*s || !n || at >= HOP_SLOTS || at + n > HOP_SLOTS) return false;
    memcpy(hop_khz + at, v, n * sizeof(v[0]));
    return true;
}

/* Per slot "HPK slot t_us n khz power cfo_hz errs crc" + n bytes, or
 * "HMS slot khz power" when no packet was found. */
static void hop_run(int64_t t0_us, uint32_t period_ns, unsigned slots, unsigned len, uint32_t sync, uint32_t prefix, uint32_t mask, unsigned maxerr) {
    dm_release();
    int16_t *d = dm_fast_alloc(HOP_WORDS * sizeof(int16_t)); uint8_t *out = dm_fast_alloc(len);
    if (!d || !out || !ring_open()) { free(d); free(out); reply("ERR hop_memory\n"); return; }
    unsigned old_mhz = frequency_mhz; int old_offset = c5_khz_offset;
    frequency_mhz = 2440; c5_khz_offset = 0; rx_ready = false; prepare_rx();
    unsigned analog[2]; rx_analog_apply(analog);
    reply("OK GFSKHOP\n");
    int64_t t0_ns = t0_us * 1000, k = (esp_timer_get_time() + 5000 - t0_us) * 1000 / period_ns + 1;
    int64_t dk = -1, dt = 0; uint32_t dkhz = 0, dpow = 0, tuned = 0;     /* the capture waiting in d */
    uint32_t caps = 0, late = 0, pkts = 0, overruns = 0, mx_tune = 0, mx_pack = 0, mx_dec = 0, c0;
    int32_t drift_ns = 0; const char *why = "stop"; char h[192], l[128];
    bool stop = false; int64_t progress = esp_timer_get_time(); unsigned last_tail = 0;
    while (!stop) {
        /* next slot that is in the schedule and can still be reached */
        uint32_t khz = 0; int64_t go = 0; unsigned empty = 0;
        for (;; k++) {
            khz = hop_khz[k % slots];
            if (!khz) { if (++empty > slots) break; continue; }
            go = (t0_ns + k * period_ns) / 1000 - HOP_LEAD_US;
            if (esp_timer_get_time() + (khz == tuned ? 20 : 300) <= go) break;
            late++;
        }
        bool cap = khz != 0;
        uint32_t owner = 0; int64_t t_go = 0;
        if (cap) {
            if (khz != tuned) {
                c0 = esp_cpu_get_cycle_count(); hop_tune(khz); c0 = esp_cpu_get_cycle_count() - c0;
                if (c0 > mx_tune) mx_tune = c0;
                tuned = khz;
            }
            while (esp_timer_get_time() < go - 40) ring_pump();
            dump_arm(HOP_DIV, HOP_WORDS, false, &owner);
            unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
            while ((t_go = esp_timer_get_time()) < go) {}
            dump_go();
            portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
        } else vTaskDelay(1);
        if (dk >= 0) {
            c0 = esp_cpu_get_cycle_count();
            hop_pkt_t p; unsigned n = 0; int hl;
            if (hop_decode(d, HOP_WORDS - 1, HOP_SEARCH, sync, maxerr, prefix, mask, len, out, &p)) {
                n = p.nbytes; pkts++;
                int32_t err_ns = (int32_t)p.pos * 125 - HOP_LEAD_US * 1000;   /* 8 MS/s: 125 ns per sample */
                t0_ns += err_ns / 8; drift_ns += err_ns / 8;
                /* small-angle estimate: thr = 2 |y|^2 sin(phase step) / 32 */
                int32_t cfo = dpow ? (int32_t)((int64_t)p.thr * 16 * 1273240 / (int64_t)dpow) : 0;
                hl = snprintf(h, sizeof(h), "HPK %" PRId64 " %" PRId64 " %u %" PRIu32 " %" PRIu32 " %" PRId32 " %u %08" PRIx32 "\n", dk, dt + p.pos / 8, n, dkhz,
                              dpow, cfo, p.errs, (uint32_t)esp_rom_crc32_le(0, out, n));
            } else hl = snprintf(h, sizeof(h), "HMS %" PRId64 " %" PRIu32 " %" PRIu32 "\n", dk, dkhz, dpow);
            if (!ring_frame(h, hl, out, n)) overruns++;
            dk = -1;
            c0 = esp_cpu_get_cycle_count() - c0; if (c0 > mx_dec) mx_dec = c0;
        }
        while (burst_serial_poll_run_line(l, sizeof(l))) if (strncmp(l, "HOPMAP ", 7) || !hop_map_line(l + 7)) stop = true;
        if (cap) {
            int64_t lim = t_go + 20000;
            while (!(REG_READ(DUMP_CTRL) & (1u << 18)) && esp_timer_get_time() < lim) ring_pump();
            bool done = (REG_READ(DUMP_CTRL) & (1u << 18)) != 0;
            dump_halt(owner);
            if (!done) { why = "capture_error"; break; }
            c0 = esp_cpu_get_cycle_count();
            dpow = hop_discriminate(DUMP_BUF, HOP_WORDS, d); dk = k; dt = t_go; dkhz = khz; caps++; k++;
            c0 = esp_cpu_get_cycle_count() - c0; if (c0 > mx_pack) mx_pack = c0;
        }
        ring_pump();
        if (st_tail != last_tail || !ring_used()) { last_tail = st_tail; progress = esp_timer_get_time(); }
        if (esp_timer_get_time() - progress > 2000000) { why = "stalled"; break; }
    }
    rx_analog_restore(analog);
    ring_close();
    frequency_mhz = old_mhz; c5_khz_offset = old_offset; rx_ready = false; prepare_rx();
    snprintf(h, sizeof(h), "END GFSKHOP %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRId32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %s\n", caps, pkts, late, overruns,
             drift_ns, mx_tune / 240, mx_pack / 240, mx_dec / 240, why);
    burst_serial_drain_stop();
    reply(h);
    free(d); free(out);
}

/* GFSKHOP <t0_us> <period_ns> <slots> <len> <sync_hex> <prefix24_hex> <mask24_hex> <maxerr>
 * t0_us: time of a sync word in slot 0 (TIME? clock) */
static bool hop_command(const char *line) {
    if (!strncmp(line, "HOPMAP ", 7)) { reply(hop_map_line(line + 7) ? "OK\n" : "ERR hop_map\n"); return true; }
    if (strncmp(line, "GFSKHOP ", 8)) return false;
    int64_t t0; uint32_t per, sync, prefix, mask; unsigned slots, len, maxerr; char extra;
    if (sscanf(line + 8, "%" SCNd64 " %" SCNu32 " %u %u %" SCNx32 " %" SCNx32 " %" SCNx32 " %u %c", &t0, &per, &slots, &len, &sync, &prefix, &mask, &maxerr, &extra) != 8 ||
        t0 < 0 || t0 > esp_timer_get_time() || per < 2500000u || per > 100000000u || !slots || slots > HOP_SLOTS || len < 3 || len > 880 || maxerr > 8) {
        reply("ERR hop_args\n"); return true;
    }
    hop_run(t0, per, slots, len, sync, prefix & 0xffffffu, mask & 0xffffffu, maxerr);
    return true;
}
