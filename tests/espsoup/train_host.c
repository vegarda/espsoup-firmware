/* Host build of train_dsp.h: reads PARLIO-style bytes on stdin, writes the packet records to stdout.
 * argv: sync_hex maxerr len skip ring_size chunk [longskip [clean cleancrc_hex [fine rate]]] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "../../main/families/c5_c6_c61/train_dsp.h"
int main(int argc, char **argv) {
    if (argc < 7) return 2;
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY); _setmode(_fileno(stdout), _O_BINARY);
#endif
    static uint8_t in[1 << 24], ph[256], out[1 << 16];
    size_t n = fread(in, 1, sizeof(in), stdin);
    unsigned rs = atoi(argv[5]), chunk = atoi(argv[6]);
    uint8_t *ring = calloc(rs, 1); uint32_t first = 0;
    train_phase_table(ph);
    train_t t = {.ph = ph, .ring = ring, .ring_size = rs, .sync = strtoul(argv[1], 0, 16), .maxerr = atoi(argv[2]), .len = atoi(argv[3]), .skip = atoi(argv[4]), .longskip = argc > 7 ? atoi(argv[7]) : 0, .clean = argc > 9 ? atoi(argv[8]) : 0, .cleancrc = argc > 9 ? strtoul(argv[9], 0, 16) : 0, .fine = argc > 11 ? atoi(argv[10]) : 0, .rate = argc > 11 ? atoi(argv[11]) : 0};
    train_seek(&t, 0, 0);
    for (size_t p = 0; p < n; p += chunk) {      /* as the GDMA delivers it */
        size_t e = p + chunk < n ? p + chunk : n;
        for (size_t j = p; j < e; j++) ring[j % rs] = in[j];
        unsigned u = train_decode(&t, (uint32_t)e, out, sizeof(out), 0, &first);
        fwrite(out, 1, u, stdout);
    }
    return 0;
}
