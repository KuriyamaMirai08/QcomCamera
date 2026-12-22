#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/camss_raw10_debayer.h"

static void pack(uint8_t *row, unsigned x, unsigned v) {
    uint8_t *p = row + x / 4 * 5;
    p[x % 4] = (uint8_t)(v >> 2);
    p[4] |= (uint8_t)((v & 3) << (2 * (x % 4)));
}

static void check_sensor(unsigned w, unsigned h, unsigned stride, CAM_BAYER_FMT fmt) {
    const unsigned pixels = 1280 * 720, bytes = pixels * 3 / 2;
    uint8_t *src = calloc(stride, h), *dst = malloc(bytes + 1);
    assert(src && dst);
    unsigned seed = 1;
    for (unsigned y = 0; y < h; ++y) {
        for (unsigned x = 0; x < w; ++x) {
            seed = seed * 1664525u + 1013904223u;
            unsigned v = (x < w / 2 ? 96 : 300) + ((seed >> 26) & 31) - 16;
            pack(src + y * stride, x, v);
        }
    }
    memset(dst, 0, bytes + 1);
    cam_debayer_raw10_to_nv12(src,w,h,stride,fmt,dst,1280,720);
    assert(dst[bytes] == 0);
    int64_t sum = 0, sq = 0, chroma = 0, edge = 0, n = 0;
    for (int y = 10; y < 710; y++) {
        edge += dst[y*1280+641] - dst[y*1280+638];
        for (int x = 10; x < 630; x++) {
            int l = dst[y*1280+x], c = dst[pixels+(y/2)*1280+x] - 128;
            sum += l; sq += l*l; chroma += c*c; n++;
        }
    }
    assert(sq*n - sum*sum < 16*n*n && chroma < 9*n && edge > 90*700);
    for (unsigned i = 0; i < bytes; ++i) assert(dst[i] >= 16 && dst[i] <= 240);
    free(src); free(dst);
}

int main(void) {
    uint8_t row[5] = {0}, raw[20] = {0}, buf[7] = {0};
    for (unsigned x = 0; x < 4; x++) pack(row,x,1000+x);
    for (unsigned x = 0; x < 4; x++) assert(cam_px10(row,x) == 1000+x);
    for (unsigned t = 0; t <= 256; ++t) {
        CAM_RGB a = {1023,0,100}, b = {0,1023,987};
        uint64_t v = cam_mix(cam_pack(a),cam_pack(b),t);
        assert((v & 1023) == (1023*(256-t)+128)/256);
        assert(((v>>20) & 1023) == (1023*t+128)/256);
        assert((v>>40) == (100*(256-t)+987*t+128)/256);
    }
    cam_debayer_raw10_to_nv12(raw,4,4,4,CAM_BAYER_GRBG,buf,2,2);
    assert(!buf[0]);
    cam_debayer_raw10_to_nv12(raw,4,4,5,CAM_BAYER_BGGR,buf,2,2);
    assert(buf[0]==16 && buf[3]==16 && buf[4]==128 && buf[5]==128 && !buf[6]);
    check_sensor(4080,2296,5104,CAM_BAYER_GRBG);
    check_sensor(3264,1836,4080,CAM_BAYER_BGGR);
    puts("PASS: RAW10 low bits, interpolation, dark noise, chroma, edge contrast and NV12 bounds");
}
