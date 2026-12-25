// Register values follow Skyworks AN619: VCO = 25 MHz x (35 + b/c) = 881.1 MHz, then divide by 6.
#include "si5351_lo.h"

int lo_init(int32_t err_hz) {
    const uint32_t c = 1000000;
    uint32_t b  = (uint32_t)(244000 - err_hz * 6 / 25);
    uint32_t k  = 128 * b / c;
    uint32_t p1 = 128 * 35 + k - 512, p2 = 128 * b - c * k;
    const uint8_t pll[8] = {                       // registers 26-33
        (uint8_t)(c >> 8), (uint8_t)c,
        (uint8_t)(p1 >> 16), (uint8_t)(p1 >> 8), (uint8_t)p1,
        (uint8_t)((c >> 16) << 4 | p2 >> 16), (uint8_t)(p2 >> 8), (uint8_t)p2};
    const uint8_t div6[8] = {0, 1, 0, 1, 0, 0, 0, 0};       // registers 42-49

    int ok = si_write(3, 0xFF);                             // outputs off
    for (int r = 16; r <= 23; r++) ok &= si_write((uint8_t)r, 0x80);  // drivers off
    ok &= si_write(15, 0x00);                               // PLL reference = XA
    ok &= si_write(149, 0x00);                              // spread spectrum off
    for (int i = 0; i < 8; i++) ok &= si_write((uint8_t)(26 + i), pll[i]);
    for (int i = 0; i < 8; i++) ok &= si_write((uint8_t)(42 + i), div6[i]);
    ok &= si_write(16, 0x4F);                               // CLK0: PLLA, integer mode, 8 mA
    ok &= si_write(177, 0xAC);                              // reset PLLs
    return ok;
}

int lo_on(void)  { return si_write(3, 0xFE); }              // CLK0 only
int lo_off(void) { return si_write(3, 0xFF); }
