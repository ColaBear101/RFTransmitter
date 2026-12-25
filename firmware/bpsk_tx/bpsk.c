#include "bpsk.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define SPAN 8                        // symbols that overlap each sample
#define EDGE_SEGMENTS (2 * (SPAN - 1))

static uint8_t lut[256][BPSK_SEG_BYTES];   // one segment for every 8-symbol pattern
static uint8_t edge[EDGE_SEGMENTS][BPSK_SEG_BYTES];  // ramp-up and ramp-down segments
static float pulse[SPAN][BPSK_SPS];

// ---------- AX.25 ----------

static uint8_t *put_address(uint8_t *p, const char *call, int ssid, int c_bit, int last) {
    for (int i = 0; i < 6; i++) *p++ = (uint8_t)((*call ? *call++ : ' ') << 1);
    *p++ = (uint8_t)(0x60 | c_bit << 7 | (ssid & 15) << 1 | last);
    return p;
}

static uint16_t crc16_x25(const uint8_t *d, int len) {
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) crc = (uint16_t)(crc & 1 ? crc >> 1 ^ 0x8408 : crc >> 1);
    }
    return (uint16_t)~crc;
}

int ax25_frame(uint8_t *out, int ssid, const char *info) {
    uint8_t *p = put_address(out, "CQ", 0, 1, 0);
    p = put_address(p, "INSTED", ssid, 0, 1);
    *p++ = 0x03;                      // UI frame
    *p++ = 0xF0;                      // no layer 3
    size_t n = strlen(info);
    memcpy(p, info, n);
    p += n;
    uint16_t fcs = crc16_x25(out, (int)(p - out));
    *p++ = (uint8_t)fcs;              // low byte first
    *p++ = (uint8_t)(fcs >> 8);
    return (int)(p - out);
}

// ---------- Bit stuffing and NRZI ----------

int bpsk_encode(int8_t *sym, int max, int *n, int *level,
                const uint8_t *frame, int len, int flags_before, int flags_after) {
    int ones = 0;
    for (int i = -flags_before; i < len + flags_after; i++) {
        int is_data = i >= 0 && i < len;
        uint8_t byte = is_data ? frame[i] : 0x7E;
        for (int b = 0; b < 8; b++) {             // least significant bit first
            int bit = byte >> b & 1;
            if (*n + 2 > max) return -1;
            if (!bit) *level = -*level;           // NRZI: 0 flips the phase, 1 holds it
            sym[(*n)++] = (int8_t)*level;
            ones = is_data && bit ? ones + 1 : 0;
            if (ones == 5) {                      // stuff a 0 after five 1s
                *level = -*level;
                sym[(*n)++] = (int8_t)*level;
                ones = 0;
            }
        }
    }
    return 0;
}

// ---------- Raised-cosine shaping, roll-off 1.0 ----------

static float raised_cosine(float t) {             // t in symbols
    if (fabsf(t) < 1e-4f) return 1.0f;
    if (fabsf(fabsf(t) - 0.5f) < 1e-4f) return 0.5f;
    float x = 2.0f * 3.14159265f * t;
    return sinf(x) / (x * (1.0f - 4.0f * t * t));
}

// Samples between symbol s[3] and symbol s[4].
static void make_segment(uint8_t *out, const int8_t *s) {
    for (int i = 0; i < BPSK_SPS; i++) {
        float v = 0;
        for (int k = 0; k < SPAN; k++) {
            if (s[k] > 0) v += pulse[k][i];
            else if (s[k] < 0) v -= pulse[k][i];
        }
        int code = (int)(BPSK_MID + BPSK_AMP * v + 0.5f);
        out[2 * i] = (uint8_t)code;
        out[2 * i + 1] = (uint8_t)(2 * BPSK_MID - code);
    }
}

void bpsk_init(void) {
    for (int k = 0; k < SPAN; k++)
        for (int i = 0; i < BPSK_SPS; i++)
            pulse[k][i] = raised_cosine((float)i / BPSK_SPS - (float)(k - 3));
    for (int p = 0; p < 256; p++) {
        int8_t s[SPAN];
        for (int k = 0; k < SPAN; k++) s[k] = p >> k & 1 ? 1 : -1;
        make_segment(lut[p], s);
    }
}

static const uint8_t *lookup(const int8_t *s) {
    int p = 0;
    for (int k = 0; k < SPAN; k++) p |= (s[k] > 0) << k;
    return lut[p];
}

int bpsk_burst(const uint8_t **list, int max, const int8_t *sym, int n) {
    int count = 0, edges = 0;
    if (n < SPAN || n + BPSK_EXTRA + 1 > max) return -1;
    for (int j = -4; j <= n + 2; j++) {
        int8_t s[SPAN];
        int partial = 0;
        for (int k = 0; k < SPAN; k++) {
            int m = j - 3 + k;
            s[k] = m >= 0 && m < n ? sym[m] : 0;  // silence outside the burst
            partial |= s[k] == 0;
        }
        if (partial) {
            make_segment(edge[edges], s);
            list[count++] = edge[edges++];
        } else {
            list[count++] = lookup(s);
        }
    }
    list[count] = NULL;
    return count;
}

int bpsk_loop(const uint8_t **list, int max, const int8_t *sym, int n) {
    if (n < SPAN || n + 1 > max) return -1;
    for (int j = 0; j < n; j++) {
        int8_t s[SPAN];
        for (int k = 0; k < SPAN; k++) s[k] = sym[(j - 3 + k + n) % n];
        list[j] = lookup(s);
    }
    list[n] = NULL;
    return n;
}
