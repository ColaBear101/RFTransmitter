// Si5351 local oscillator: 146.850 MHz on CLK0 from a 25 MHz reference on XA.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// You provide this: write one register over I2C (address 0x60). Return 1 if acknowledged.
int si_write(uint8_t reg, uint8_t val);

// err_hz = measured frequency - 146850000, measured with err_hz = 0.
// Leaves the output off. Returns 1 if every write was acknowledged.
int lo_init(int32_t err_hz);
int lo_on(void);
int lo_off(void);

#ifdef __cplusplus
}
#endif
