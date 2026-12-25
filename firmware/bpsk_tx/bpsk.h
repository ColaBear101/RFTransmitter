// AX.25 framing, NRZI and raised-cosine BPSK shaping. No board-specific code here.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BPSK_SPS       100   // samples per symbol: 120 kHz / 1200 bit/s
#define BPSK_MID       128   // DAC code for zero baseband
#define BPSK_AMP       100   // DAC codes for a +/-1 symbol; peaks stay inside 14..242
#define BPSK_SEG_BYTES (2 * BPSK_SPS)  // one segment = BPSK_SPS pairs of (+, -) DAC codes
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

// Turn symbols into a list of pointers to BPSK_SEG_BYTES-byte segments.
// Each pair adds up to 256, so the difference between the two outputs is the baseband.
// burst: ramps smoothly up from zero and back down. loop: repeats with no gap.
// Both end the list with a null pointer and return the segment count, or -1 if full.
int bpsk_burst(const uint8_t **list, int max, const int8_t *sym, int n);
int bpsk_loop(const uint8_t **list, int max, const int8_t *sym, int n);

#ifdef __cplusplus
}
#endif
