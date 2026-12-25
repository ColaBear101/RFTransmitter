// AX.25 framing, NRZI and raised-cosine BPSK shaping. No Pico-specific code here.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BPSK_SPS       100   // samples per symbol: 120 kHz / 1200 bit/s
#define BPSK_MID       500   // PWM level for zero baseband (0 % phase)
#define BPSK_AMP       440   // PWM counts for a +/-1 symbol; peaks stay inside 0..1000
#define BPSK_PWM_WRAP  999   // PWM counts 0..999, so 1000 levels
#define BPSK_EXTRA     7     // segments a burst needs beyond its symbol count

// Builds destination, source, control, PID, text and FCS. Returns the byte count.
// out must hold at least 18 + strlen(info) bytes.
int ax25_frame(uint8_t *out, int ssid, const char *info);

// Appends flags + bit-stuffed frame + flags to sym[] as NRZI phases (+1 / -1).
// *n is the symbol count so far, *level the current phase. Returns 0, or -1 if full.
int bpsk_encode(int8_t *sym, int max, int *n, int *level,
                const uint8_t *frame, int len, int flags_before, int flags_after);

// Fills the pulse-shape tables. Call once at start-up.
void bpsk_init(void);

// Turn symbols into a list of pointers to BPSK_SPS-sample segments.
// burst: ramps smoothly up from zero and back down. loop: repeats with no gap.
// Both end the list with a null pointer and return the segment count, or -1 if full.
int bpsk_burst(const uint16_t **list, int max, const int8_t *sym, int n);
int bpsk_loop(const uint16_t **list, int max, const int8_t *sym, int n);

#ifdef __cplusplus
}
#endif
