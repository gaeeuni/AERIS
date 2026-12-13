// C-simulation testbench: feeds raw 640x360 8-bit images and prints the 4 outputs.
#include <cstdio>
#include "aeris_cnn_accel.h"

int main(int argc, char **argv)
{
    static uint8_t img[640 * 360];
    for (int a = 1; a < argc; a++) {
        FILE *f = fopen(argv[a], "rb");
        if (!f) { printf("cannot open %s\n", argv[a]); return 2; }
        size_t n = fread(img, 1, sizeof(img), f);
        fclose(f);
        if (n != sizeof(img)) { printf("bad size %s\n", argv[a]); return 2; }
        hls::stream<axis_px_t> s;
        for (int i = 0; i < 640 * 360; i++) {
            axis_px_t p;
            p.data = img[i];
            p.keep = 1;
            p.strb = 1;
            p.last = (i == 640 * 360 - 1);
            s.write(p);
        }
        uint8_t det = 0, conf = 0;
        int16_t lat = 0, tilt = 0;
        aeris_cnn_accel(s, &det, &conf, &lat, &tilt);
        printf("RESULT %s det=%d conf=%d lat=%d tilt=%d\n", argv[a], det, conf, lat, tilt);
    }
    return 0;
}
