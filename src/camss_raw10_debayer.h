/*
 * camss_raw10_debayer.h - Fast freestanding C11 MIPI CSI-2 packed RAW10 -> NV12 Bayer debayer
 * with black-level subtraction, 2.2 gamma LUT, and automatic brightness/white-balance scaling.
 * Supports SGRBG10 (Rear S5KJN1 4080x2296) and SBGGR10 (Front OV32D40 3264x1836).
 */
#ifndef CAMSS_RAW10_DEBAYER_H
#define CAMSS_RAW10_DEBAYER_H

#include <stdint.h>
#include <stddef.h>

typedef enum _CAM_BAYER_FMT {
    CAM_BAYER_GRBG = 0, /* S5KJN1:  (0,0)=G (0,1)=R (1,0)=B (1,1)=G */
    CAM_BAYER_BGGR = 1, /* OV32D40: (0,0)=B (0,1)=G (1,0)=G (1,1)=R */
} CAM_BAYER_FMT;

/* 256-entry linear-to-sRGB (gamma ~1/2.2) lookup table */
static const uint8_t g_CamGammaLut[256] = {
      0, 13, 22, 28, 34, 38, 42, 46, 50, 53, 56, 59, 61, 64, 66, 69,
     71, 73, 75, 77, 79, 81, 83, 85, 86, 88, 90, 92, 93, 95, 96, 98,
     99,101,102,104,105,106,108,109,110,112,113,114,115,117,118,119,
    120,121,122,124,125,126,127,128,129,130,131,132,133,134,135,136,
    137,138,139,140,141,142,143,144,145,146,147,148,148,149,150,151,
    152,153,154,155,155,156,157,158,159,159,160,161,162,163,163,164,
    165,166,167,167,168,169,170,170,171,172,173,173,174,175,175,176,
    177,178,178,179,180,180,181,182,182,183,184,184,185,186,186,187,
    188,188,189,190,190,191,192,192,193,193,194,195,195,196,197,197,
    198,198,199,200,200,201,201,202,203,203,204,204,205,206,206,207,
    207,208,208,209,210,210,211,211,212,212,213,213,214,215,215,216,
    216,217,217,218,218,219,219,220,220,221,222,222,223,223,224,224,
    225,225,226,226,227,227,228,228,229,229,230,230,231,231,232,232,
    233,233,234,234,235,235,236,236,237,237,238,238,238,239,239,240,
    240,241,241,242,242,243,243,244,244,245,245,246,246,246,247,247,
    248,248,249,249,250,250,251,251,251,252,252,253,253,254,254,255
};

/* Each packed group contains four MSBs followed by four 2-bit tails. */
static inline uint32_t cam_px10(const uint8_t *row, uint32_t x) {
    const uint8_t *p = row + (x >> 2) * 5U;
    return ((uint32_t)p[x & 3U] << 2) | ((p[4] >> (2U * (x & 3U))) & 3U);
}

typedef struct { uint32_t r, g, b; } CAM_RGB;
static inline CAM_RGB cam_cell(const uint8_t *p, uint32_t stride, uint32_t x, CAM_BAYER_FMT fmt) {
    uint32_t a = cam_px10(p, x), b = cam_px10(p, x + 1);
    uint32_t c = cam_px10(p + stride, x), d = cam_px10(p + stride, x + 1);
    CAM_RGB v;
    if (fmt == CAM_BAYER_GRBG) { v.r = b; v.g = (a + d + 1) / 2; v.b = c; }
    else { v.r = d; v.g = (b + c + 1) / 2; v.b = a; }
    return v;
}

/* Interpolate RGB together in three 20-bit lanes. A weighted sum is
 * <= 1023 * 256 + 128, so no carry can enter the adjacent channel. */
static inline uint64_t cam_pack(CAM_RGB v) {
    return (uint64_t)v.r | ((uint64_t)v.g << 20) | ((uint64_t)v.b << 40);
}
static inline uint64_t cam_mix(uint64_t a, uint64_t b, uint32_t t) {
    const uint64_t lanes = (1ULL << 40) | (1ULL << 20) | 1ULL;
    return ((a * (256 - t) + b * t + lanes * 128) >> 8) & (lanes * 1023);
}
static inline uint64_t cam_line(const uint8_t *p, uint32_t stride, uint32_t sx,
                                uint32_t nx, CAM_BAYER_FMT fmt, uint32_t t) {
    return cam_mix(cam_pack(cam_cell(p, stride, sx, fmt)),
                   cam_pack(cam_cell(p, stride, nx, fmt)), t);
}
static inline uint32_t cam_linear(uint32_t x) { return x > 64 ? x - 64 : 0; }
static inline uint32_t cam_limit(uint32_t x, uint32_t lo, uint32_t hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static inline int32_t cam_gamma(uint32_t x, uint32_t gain) {
    uint32_t i = (cam_linear(x) * gain + 512) >> 10;
    return g_CamGammaLut[i > 255 ? 255 : i];
}

static inline void cam_debayer_raw10_to_nv12(
    const uint8_t *raw, uint32_t raw_w, uint32_t raw_h, uint32_t raw_stride,
    CAM_BAYER_FMT fmt, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!raw || !nv12_dst || raw_w < 4 || raw_h < 4 || raw_w > 16384 || raw_h > 16384 ||
        (raw_w & 3) || (raw_h & 1) || raw_stride < raw_w / 4 * 5 ||
        dst_w < 2 || dst_h < 2 || (dst_w & 1) || (dst_h & 1) ||
        dst_w > raw_w / 2 || dst_h > raw_h / 2) return;

    uint64_t r = 1, g = 1, b = 1;
    for (uint32_t y = 1; y < 17; y++) {
        const uint8_t *p = raw + (size_t)((y * raw_h / 18) & ~1U) * raw_stride;
        for (uint32_t x = 1; x < 31; x++) {
            CAM_RGB v = cam_cell(p, raw_stride, (x * raw_w / 32) & ~1U, fmt);
            r += cam_linear(v.r); g += cam_linear(v.g); b += cam_linear(v.b);
        }
    }
    uint32_t gg = cam_limit((256U * 256U * 480U) / (uint32_t)g, 256, 8 * 256);
    uint32_t gr = cam_limit((uint32_t)(gg * g / r), gg / 2, gg * 3);
    uint32_t gb = cam_limit((uint32_t)(gg * g / b), gg / 2, gg * 3);
    uint32_t step_x = (raw_w << 15) / dst_w, step_y = (raw_h << 15) / dst_h;
    uint8_t *uv = nv12_dst + (size_t)dst_w * dst_h;
    for (uint32_t y = 0; y < dst_h; y += 2) {
        for (uint32_t x = 0; x < dst_w; x += 2) {
            int32_t u = 0, v = 0;
            for (uint32_t j = 0; j < 2; ++j) {
                uint32_t fy = (y+j) * step_y + (step_y - 65536) / 2;
                const uint8_t *p = raw + (size_t)(fy >> 16) * 2 * raw_stride;
                const uint8_t *q = (fy >> 16) + 1 < raw_h / 2 ? p + 2 * raw_stride : p;
                for (uint32_t i = 0; i < 2; ++i) {
                    uint32_t fx = (x+i) * step_x + (step_x - 65536) / 2;
                    uint32_t sx = (fx >> 16) * 2, nx = sx + 2 < raw_w ? sx + 2 : sx;
                    uint32_t t = (fx >> 8) & 255;
                    uint64_t a = cam_line(p, raw_stride, sx, nx, fmt, t);
                    uint64_t z = cam_line(q, raw_stride, sx, nx, fmt, t);
                    uint64_t rgb = cam_mix(a, z, (fy >> 8) & 255);
                    int32_t rr = cam_gamma(rgb & 1023, gr);
                    int32_t green = cam_gamma((rgb >> 20) & 1023, gg);
                    int32_t bb = cam_gamma((rgb >> 40) & 1023, gb);
                    nv12_dst[(size_t)(y+j)*dst_w+x+i] = (uint8_t)(16 + ((66*rr + 129*green + 25*bb + 128) >> 8));
                    u += -38*rr - 74*green + 112*bb;
                    v += 112*rr - 94*green - 18*bb;
                }
            }
            *uv++ = (uint8_t)((128*1024 + u + 512) >> 10);
            *uv++ = (uint8_t)((128*1024 + v + 512) >> 10);
        }
    }
}
#endif
