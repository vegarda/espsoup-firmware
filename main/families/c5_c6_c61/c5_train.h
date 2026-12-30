/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * ESP32-C5 receiver for frequency-hopping packet trains (ESPsoup extension,
 * receive only), included by c5_opt.h (CAPS GFSKTRAIN).  The gap-free PARLIO
 * ring runs at 8 MS/s for the whole run, so a time slot may carry bursts of any
 * length.  The host supplies the schedule (HOPMAP) and the 4-bit window of
 * every slot (TRNLSB) and may edit both during a run.
 *
 * CAUTION: drives the PARLIO pads as outputs, see parlio_cap.h.
 * See docs/espsoup-c5.md. */
#pragma once
#define TRAIN_ATTR IRAM_ATTR
#define TRAIN_CRC(p, n) esp_rom_crc32_le(0, p, n)
#include "train_dsp.h"
#define TRN_CLK 8000000u          /* bytes per second = samples per second */
#define TRN_OUT 8192u
#define TRN_RING 32768u           /* USB output: about 0.1 s */
#define TRN_TUNE_US 300           /* PLL settling before a window opens */
static uint8_t trn_lsb[HOP_SLOTS];
static unsigned trn_clean; static uint32_t trn_cleancrc;    /* TRNCLEAN */
static uint32_t trn_drop, trn_dropmask;             /* TRNDROP: filler packets that stay on the board */
static uint8_t trn_skip[32]; static unsigned trn_skipat;  /* TRNSKIP */
static unsigned trn_fine; static int32_t trn_rate;  /* TRNFINE */
static uint32_t trn_khz; static unsigned trn_win;   /* channel and window in use */

/* TRNLSB <first slot> <lsb> [<lsb> ...]: window I[lsb+3:lsb], 0..6 */
static bool trn_lsb_line(const char *s) {
    unsigned at, n = 0, v[16]; int used;
    if (sscanf(s, "%u%n", &at, &used) != 1) return false;
    s += used;
    while (n < 16 && sscanf(s, " %u%n", &v[n], &used) == 1) { if (v[n] > 6) return false; n++; s += used; }
    while (*s == ' ') s++;
    if (*s || !n || at >= HOP_SLOTS || at + n > HOP_SLOTS) return false;
    for (unsigned j = 0; j < n; j++) trn_lsb[at + j] = (uint8_t)v[j];
    return true;
}
/* TRNSKIP <byte> <hex values, two digits each, or -> */
static bool trn_skip_line(const char *s) {
    unsigned at, v; int used; uint8_t set[32] = {0};
    if (sscanf(s, "%u %n", &at, &used) != 1 || at >= 64) return false;
    s += used;
    if (strcmp(s, "-")) for (; *s; s += 2) { if (sscanf(s, "%2x%n", &v, &used) != 1 || used != 2) return false; set[v >> 3] |= (uint8_t)(1u << (v & 7u)); }
    memcpy(trn_skip, set, sizeof(set)); trn_skipat = at;
    return true;
}
static void trn_window(unsigned lsb) {
    uint8_t m[8]; pc_map_window(m, lsb);
    for (unsigned j = 0; j < 8; j++) esp_rom_gpio_connect_out_signal(pc_pins[j], MODEM_DIAG0_IDX + m[j], false, false);
}
/* Move to a slot's channel and 4-bit window; the ring keeps running.  Returns CPU cycles. */
static uint32_t trn_tune(unsigned slot) {
    uint32_t c0 = esp_cpu_get_cycle_count();
    if (hop_khz[slot] != trn_khz) { trn_khz = hop_khz[slot]; hop_tune(trn_khz); }
    if (trn_lsb[slot] != trn_win) { trn_win = trn_lsb[slot]; trn_window(trn_win); }
    return esp_cpu_get_cycle_count() - c0;
}
/* Mean power of 128 samples in code units: (2i+1)^2 + (2q+1)^2, i.e. 4 x amplitude^2 */
static unsigned trn_level(const train_t *t, uint32_t o) {
    uint32_t s = 0;
    for (unsigned j = 0; j < 128; j++, o = train_wrap(t, o + 1)) {
        int i = t->ring[o] & 15, q = t->ring[o] >> 4;
        if (i > 7) i -= 16;
        if (q > 7) q -= 16;
        s += (uint32_t)((2 * i + 1) * (2 * i + 1) + (2 * q + 1) * (2 * q + 1));
    }
    return s / 128;
}
/* Samples written to the ring so far.  Counting the DMA node interrupts is not reliable here: PLL tuning blocks
 * them for about 0.4 ms, and two nodes may then report once.  The sample clock and esp_timer share the crystal, so
 * the position follows from the time.  trn_zero = time of sample 0 in 1/8 us. */
#define TRN_LAG 256               /* samples that may still be on their way to the ring */
static int64_t trn_zero;
static int64_t trn_total(void) { return esp_timer_get_time() * 8 - trn_zero - TRN_LAG; }
/* The smallest (time - bytes) of several nodes: a late or merged interrupt only makes it larger. */
static bool trn_sync(void) {
    uint32_t n = 0; int64_t best = INT64_MAX, lim = esp_timer_get_time() + 100000;
    for (unsigned k = 0; k < 16;) {
        if (esp_timer_get_time() > lim) return false;
        portDISABLE_INTERRUPTS(); uint32_t nodes = pc_rx.nodes, p = pc_rx.prod_last; int64_t at = pc_rx.t_last; portENABLE_INTERRUPTS();
        if (nodes == n) continue;
        n = nodes; k++;
        if (at * 8 - p < best) best = at * 8 - p;
    }
    trn_zero = best;
    return true;
}

/* One record per slot: "TRN slot t_us khz lsb level dropped bytes crc" + records of train_decode(). */
static void trn_run(int64_t t0_us, uint32_t period_ns, unsigned slots, unsigned len, unsigned skip, unsigned longskip, uint32_t sync, unsigned maxerr, unsigned lead, unsigned win) {
    dm_release();
    uint8_t *ph = dm_fast_alloc(256), *out = heap_caps_malloc(TRN_OUT, MALLOC_CAP_8BIT);
    if (!ph || !out || !pc_use_bank1() || !ring_open_sz(TRN_RING)) { free(ph); free(out); reply("ERR train_memory\n"); return; }
    train_phase_table(ph);
    unsigned old_mhz = frequency_mhz; int old_offset = c5_khz_offset;
    frequency_mhz = 2440; c5_khz_offset = 0; rx_ready = false; prepare_rx();
    pe_quiet_wifi(true);
    if (pc_dccal) dc_calibrate();
    trn_win = 5; trn_khz = 0; uint8_t m[8]; pc_map_window(m, trn_win);
    pc_modem_start(0); pc_route(m);
    esp_err_t e = pc_open(TRN_CLK, PE_RING);
    if (!e) e = pc_receive(PC_BANK1, PE_RING, true);
    int64_t lim;
    const char *why = "stop"; bool stop = false;
    if (e || !trn_sync()) { why = "parlio_error"; stop = true; }
    else reply("OK GFSKTRAIN\n");

    char h[192], l[128];
    uint32_t caps = 0, pkts = 0, late = 0, lapped = 0, overruns = 0, mx_tune = 0; uint64_t work = 0;
    int64_t t0_ns = t0_us * 1000, k = (esp_timer_get_time() + 5000 - t0_us) * 1000 / period_ns + 1;
    int32_t drift_ns = 0; int64_t ready = -1;                /* slot that was tuned in time while the one before it was decoded */
    int64_t progress = esp_timer_get_time(); unsigned last_tail = 0;
    train_t t = {.ph = ph, .ring = PC_BANK1, .ring_size = PE_RING, .sync = sync, .maxerr = maxerr, .len = len, .skip = skip, .longskip = longskip, .drop = trn_drop, .dropmask = trn_dropmask, .clean = trn_clean, .cleancrc = trn_cleancrc, .skipset = trn_skip, .fine = trn_fine, .rate = trn_rate};
    while (!stop) {
        /* next slot that is in the schedule and can still be reached */
        uint32_t khz = 0; int64_t tk = 0; unsigned empty = 0;
        for (;; k++) {
            khz = hop_khz[k % slots];
            if (!khz) { if (++empty > slots) break; continue; }
            tk = (t0_ns + k * period_ns) / 1000 - lead;
            if (k == ready || esp_timer_get_time() + TRN_TUNE_US <= tk) break;
            late++;
        }
        if (khz) {
            if (k != ready) { uint32_t c = trn_tune(k % slots); if (c > mx_tune) mx_tune = c; }
            const unsigned window = trn_win; bool ahead = false, timed = false;
            /* sample index of the window */
            int64_t from = tk * 8 - trn_zero, to = from + (int64_t)win * 8;
            uint32_t base = (uint32_t)from; unsigned used = 0; bool ok = true;
            t.skipat = trn_skipat;
            train_seek(&t, base, (uint32_t)(from % PE_RING));
            lim = tk + win + 20000;
            for (;;) {
                int64_t have = trn_total(); if (have > to) have = to;
                uint32_t end = (uint32_t)have;
                if (have > from && (int32_t)(end - t.pos) > 0) {
                    uint32_t w0 = esp_cpu_get_cycle_count(), before = t.pos, f = base;
                    unsigned n = train_decode(&t, end, out + used, TRN_OUT - used, base, &f);
                    if (t.found && !timed) {
                        timed = true;
                        /* The sender's frames vary in length, so every slot is timed from the first packet of the one
                         * before.  A larger error means that the first burst was missed. */
                        int32_t err = (int32_t)(f - base) * 125 - (int32_t)lead * 1000;
                        if (err < 500000) { t0_ns += err; drift_ns += err; }
                    }
                    used += n; work += esp_cpu_get_cycle_count() - w0;
                    if ((uint32_t)trn_total() + TRN_LAG - before > PE_RING) { lapped++; ok = false; break; }   /* overwritten while decoding */
                }
                if (!ahead && esp_timer_get_time() >= tk + (int64_t)win + 2) {
                    /* The window is in the ring.  Retune now; its last samples arrive with the next DMA node. */
                    ahead = true;
                    int64_t tn = (t0_ns + (k + 1) * period_ns) / 1000 - lead;
                    if (hop_khz[(k + 1) % slots] && esp_timer_get_time() + TRN_TUNE_US <= tn) {
                        uint32_t c = trn_tune((k + 1) % slots); if (c > mx_tune) mx_tune = c;
                        ready = k + 1;
                    }
                }
                if (have >= to) break;
                if (esp_timer_get_time() > lim) { why = "capture_error"; stop = true; break; }
                ring_pump();
            }
            unsigned level = 0;
            if (!ok) used = 0;
            if (ok && t.found) level = trn_level(&t, (uint32_t)((from + (uint32_t)(t.last - base) + 100) % PE_RING));
            pkts += ok ? t.found : 0; caps++;
            int hl = snprintf(h, sizeof(h), "TRN %" PRId64 " %" PRId64 " %" PRIu32 " %u %u %u %u %08" PRIx32 "\n", k, tk, khz, window, level, ok ? t.dropped : 0, used,
                              (uint32_t)esp_rom_crc32_le(0, out, used));
            if (!ring_frame(h, hl, out, used)) overruns++;
            k++;
        } else { vTaskDelay(1); }
        while (burst_serial_poll_run_line(l, sizeof(l))) {
            int us; char x;
            if (sscanf(l, "TRNADJ %d %c", &us, &x) == 1 && us > -100000 && us < 100000) { t0_ns += (int64_t)us * 1000; drift_ns += us * 1000; continue; }
            if (!(!strncmp(l, "HOPMAP ", 7) && hop_map_line(l + 7)) && !(!strncmp(l, "TRNLSB ", 7) && trn_lsb_line(l + 7)) && !(!strncmp(l, "TRNSKIP ", 8) && trn_skip_line(l + 8))) stop = true;
        }
        ring_pump();
        if (st_tail != last_tail || !ring_used()) { last_tail = st_tail; progress = esp_timer_get_time(); }
        if (esp_timer_get_time() - progress > 2000000) { why = "stalled"; break; }
    }
    int32_t slip = (int32_t)((uint32_t)trn_total() - pc_rx.prod);     /* what counting interrupts would have lost */
    pc_close(); pc_unroute(); pc_modem_stop(); pe_quiet_wifi(false);
    ring_close();
    frequency_mhz = old_mhz; c5_khz_offset = old_offset; rx_ready = false; prepare_rx();
    snprintf(h, sizeof(h), "END GFSKTRAIN %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRId32 " %" PRIu32 " %" PRIu32 " %" PRId32 " %s\n", caps, pkts, late, lapped,
             overruns, drift_ns, mx_tune / 240, caps ? (uint32_t)(work / caps / 240) : 0, slip, why);
    burst_serial_drain_stop();
    reply(h);
    free(ph); free(out);
}

/* GFSKTRAIN <t0_us> <period_ns> <slots> <len> <skip> <longskip> <sync_hex> <maxerr> <lead_us> <window_us>
 * t0_us: time of the first sync word in slot 0 (TIME? clock); skip: samples from a sync word to the next
 * search; longskip: the same after two packets that were at least this far apart (0 = off) */
static bool train_command(const char *line) {
    if (!strncmp(line, "TRNLSB ", 7)) { reply(trn_lsb_line(line + 7) ? "OK\n" : "ERR train_lsb\n"); return true; }
    if (!strncmp(line, "TRNSKIP ", 8)) { reply(trn_skip_line(line + 8) ? "OK\n" : "ERR train_skip\n"); return true; }
    if (!strncmp(line, "TRNDROP ", 8)) {
        uint32_t v, k; char x;
        if (sscanf(line + 8, "%" SCNx32 " %" SCNx32 " %c", &v, &k, &x) != 2) { reply("ERR train_drop\n"); return true; }
        trn_drop = v; trn_dropmask = k; reply("OK\n"); return true;
    }
    if (!strncmp(line, "TRNFINE ", 8)) {   /* <bytes, 0 = off> <1/65536 sample per byte> */
        unsigned n; int v; char x;
        if (sscanf(line + 8, "%u %d %c", &n, &v, &x) != 2 || n > 880 || v < -1000 || v > 1000) { reply("ERR train_fine\n"); return true; }
        trn_fine = n; trn_rate = v; reply("OK\n"); return true;
    }
    if (!strncmp(line, "TRNCLEAN ", 9)) {
        unsigned n; uint32_t v; char x;
        if (sscanf(line + 9, "%u %" SCNx32 " %c", &n, &v, &x) != 2 || (n && (n < 8 || n > 240))) { reply("ERR train_clean\n"); return true; }
        trn_clean = n; trn_cleancrc = v; reply("OK\n"); return true;
    }
    if (strncmp(line, "GFSKTRAIN ", 10)) return false;
    int64_t t0; uint32_t per, sync; unsigned slots, len, skip, longskip, maxerr, lead, win; char extra;
    if (sscanf(line + 10, "%" SCNd64 " %" SCNu32 " %u %u %u %u %" SCNx32 " %u %u %u %c", &t0, &per, &slots, &len, &skip, &longskip, &sync, &maxerr, &lead, &win, &extra) != 10 ||
        t0 < 0 || t0 > esp_timer_get_time() || per < 2500000u || per > 100000000u || !slots || slots > HOP_SLOTS || len < 3 || len > 880 ||
        skip < 64 || skip > 16u * len + 64 || (longskip && (longskip < skip || longskip > 16u * len + 64)) || maxerr > 4 || lead < 20 || lead > 1000 || win < 500 || win > 90000 || win * 1000u + 900000u > per) {
        reply("ERR train_args\n"); return true;
    }
    trn_run(t0, per, slots, len, skip, longskip, sync, maxerr, lead, win);
    return true;
}
