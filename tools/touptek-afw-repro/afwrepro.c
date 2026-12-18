// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

/* Standalone ToupTek AFW reconnect repro: toupcam SDK only, no AlpacaBridge code.
 *
 * Each cycle does what an Alpaca client's quick Connect, Disconnect, Connect does:
 *   open -> home -> settle -> close -> [gap] -> open -> home -> settle -> move -> wait -> close
 * where "open" = EnumV2 + Toupcam_Open(id), read FILTERWHEEL_SLOT, optionally write it back,
 * and "home" = put FILTERWHEEL_POSITION = -1.
 *
 * usage: afwrepro <cycles> <gap_ms> <writeback 0|1> <settle 0|1> [single 0|1]
 *   single 1: one open, home and move per cycle (no second open), then gap_ms
 *   settle 0: 3 consecutive non-negative reads, 100 ms apart (what AlpacaBridge does)
 *   settle 1: as 0, but only after a -1 (moving) read has been seen, 6 s cap
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "toupcam.h"

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}
static void sleep_ms(int ms) { usleep(ms * 1000); }

static int get_pos(HToupcam h) {
    int v = 0;
    HRESULT hr = Toupcam_get_Option(h, TOUPCAM_OPTION_FILTERWHEEL_POSITION, &v);
    if (FAILED(hr)) return -1000;
    return v < 0 ? -1 : (v & 0xff);
}

static HToupcam open_wheel(int writeback) {
    ToupcamDeviceV2 arr[TOUPCAM_MAX];
    unsigned n = Toupcam_EnumV2(arr);
    for (unsigned i = 0; i < n; ++i) {
        if (arr[i].model && (arr[i].model->flag & TOUPCAM_FLAG_FILTERWHEEL)) {
            HToupcam h = Toupcam_Open(arr[i].id);
            if (!h) return NULL;
            int slots = 0;
            Toupcam_get_Option(h, TOUPCAM_OPTION_FILTERWHEEL_SLOT, &slots);
            if (writeback) Toupcam_put_Option(h, TOUPCAM_OPTION_FILTERWHEEL_SLOT, slots);
            return h;
        }
    }
    return NULL;
}

/* Home and settle; prints the position trace. Returns ms taken, or -1 on timeout. */
static int home(HToupcam h, int settle_mode, char* trace, size_t cap) {
    double t0 = now_ms();
    Toupcam_put_Option(h, TOUPCAM_OPTION_FILTERWHEEL_POSITION, -1);
    int stable = 0, seen_moving = 0;
    trace[0] = 0;
    for (int i = 0; i < 60; ++i) {
        sleep_ms(100);
        int p = get_pos(h);
        char b[8];
        snprintf(b, sizeof b, "%d ", p);
        if (strlen(trace) + strlen(b) < cap) strcat(trace, b);
        if (p < 0) { seen_moving = 1; stable = 0; continue; }
        if (settle_mode == 1 && !seen_moving) continue;
        if (++stable >= 3) return (int)(now_ms() - t0);
    }
    return -1;
}

int main(int argc, char** argv) {
    int single = argc == 6 && atoi(argv[5]) == 1;
    if (argc != 5 && argc != 6) {
        fprintf(stderr, "usage: %s <cycles> <gap_ms> <writeback 0|1> <settle 0|1>\n", argv[0]);
        return 2;
    }
    int cycles = atoi(argv[1]), gap = atoi(argv[2]), wb = atoi(argv[3]), sm = atoi(argv[4]);
    static const int targets[] = {4, 5, 3, 6};
    printf("SDK %s cycles=%d gap_ms=%d writeback=%d settle=%d\n", Toupcam_Version(), cycles, gap, wb, sm);
    int landed = 0;
    char tr1[512], tr2[512];
    for (int c = 0; c < cycles; ++c) {
        int t = targets[c % 4];
        HToupcam h = open_wheel(wb);
        if (!h) { printf("cycle %d: open 1 failed\n", c + 1); return 1; }
        int h1 = 0; tr1[0] = 0;
        if (!single) {
            h1 = home(h, sm, tr1, sizeof tr1);
            Toupcam_Close(h);
            if (gap > 0) sleep_ms(gap);
            h = open_wheel(wb);
            if (!h) { printf("cycle %d: open 2 failed\n", c + 1); return 1; }
        }
        int h2 = home(h, sm, tr2, sizeof tr2);
        double t0 = now_ms();
        Toupcam_put_Option(h, TOUPCAM_OPTION_FILTERWHEEL_POSITION, t & 0xff);
        int ok = 0;
        while (now_ms() - t0 < 15000) {
            sleep_ms(250);
            if (get_pos(h) == t) { ok = 1; break; }
        }
        int ms = (int)(now_ms() - t0);
        landed += ok;
        printf("cycle %2d: target %d %s in %5d ms | home1 %d ms [%s] | home2 %d ms [%s] | end pos %d\n",
               c + 1, t, ok ? "LANDED" : "HUNG  ", ms, h1, tr1, h2, tr2, get_pos(h));
        fflush(stdout);
        Toupcam_Close(h);
        if (single && gap > 0) sleep_ms(gap);
        if (!ok) sleep_ms(1500); /* let a stuck wheel give up before the next open */
    }
    printf("RESULT: %d of %d landed\n", landed, cycles);
    return 0;
}
