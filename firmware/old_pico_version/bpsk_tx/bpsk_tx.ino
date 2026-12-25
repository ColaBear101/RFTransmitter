// CubeSat BPSK transmitter, Raspberry Pi Pico (RP2040)
// 1200 bit/s AX.25 at 146.850 MHz. Board package: "Raspberry Pi Pico/RP2040" by Earle Philhower.
//
// The PWM is the DAC: GP16 and GP17 carry the shaped baseband as an opposite pair at 120 kHz.
// Baseband = low-pass(GP16) - low-pass(GP17), which is exactly 0 V when idle.
//
// SAFETY: never transmit without an antenna or a 50 ohm load connected.

#include <Wire.h>
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "bpsk.h"
#include "si5351_lo.h"

// ---------- Change these two ----------
#define GROUP_NUMBER 1          // your group number, 0-15 (becomes the source SSID)
#define LO_ERROR_HZ  0          // measured carrier frequency - 146850000

// ---------- Pins ----------
#define PIN_BASEBAND_P 16       // PWM slice 0, channel A
#define PIN_BASEBAND_N 17       // PWM slice 0, channel B (inverted)
#define PIN_SDA        4
#define PIN_SCL        5
#define PIN_BUTTON     15       // to GND: sends 10 messages

#define MESSAGE      "Hello"
#define FLAGS_BEFORE 60         // 400 ms preamble (requirement: at least 300 ms)
#define FLAGS_AFTER  4
#define MAX_SYMBOLS  2048

static int8_t symbols[MAX_SYMBOLS];
static const uint16_t *segments[MAX_SYMBOLS + BPSK_EXTRA + 1];
static uint slice;
static int dma_data, dma_ctrl;
static volatile bool finished = true, looping = false;
static bool lo_ready = false;

extern "C" int si_write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x60);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ---------- Playback: one DMA channel feeds the PWM, the other gives it the next segment ----------

static void startPlayback(bool loop) {
  looping = loop;
  finished = false;
  dma_channel_set_read_addr(dma_ctrl, segments, true);
}

static void __not_in_flash_func(onListEnd)() {   // runs when DMA reaches the null pointer
  if (!dma_channel_get_irq0_status(dma_data)) return;
  dma_channel_acknowledge_irq0(dma_data);
  if (looping) dma_channel_set_read_addr(dma_ctrl, segments, true);
  else finished = true;
}

static void setupPlayback() {
  slice = pwm_gpio_to_slice_num(PIN_BASEBAND_P);
  pwm_config p = pwm_get_default_config();
  pwm_config_set_wrap(&p, BPSK_PWM_WRAP);              // 120 MHz / 1000 = 120 kHz
  pwm_config_set_output_polarity(&p, false, true);     // channel B is the opposite of A
  pwm_init(slice, &p, false);
  pwm_set_both_levels(slice, BPSK_MID, BPSK_MID);
  gpio_set_function(PIN_BASEBAND_P, GPIO_FUNC_PWM);
  gpio_set_function(PIN_BASEBAND_N, GPIO_FUNC_PWM);
  pwm_set_enabled(slice, true);

  dma_data = dma_claim_unused_channel(true);
  dma_ctrl = dma_claim_unused_channel(true);

  dma_channel_config d = dma_channel_get_default_config(dma_data);
  channel_config_set_transfer_data_size(&d, DMA_SIZE_16);  // RP2040 copies it to both PWM channels
  channel_config_set_read_increment(&d, true);
  channel_config_set_write_increment(&d, false);
  channel_config_set_dreq(&d, pwm_get_dreq(slice));        // one sample per PWM period
  channel_config_set_chain_to(&d, dma_ctrl);
  channel_config_set_irq_quiet(&d, true);                  // interrupt only on the null pointer
  dma_channel_configure(dma_data, &d, &pwm_hw->slice[slice].cc, NULL, BPSK_SPS, false);

  dma_channel_config c = dma_channel_get_default_config(dma_ctrl);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
  channel_config_set_read_increment(&c, true);
  channel_config_set_write_increment(&c, false);
  dma_channel_configure(dma_ctrl, &c, &dma_hw->ch[dma_data].al3_read_addr_trig, NULL, 1, false);

  dma_channel_set_irq0_enabled(dma_data, true);
  irq_add_shared_handler(DMA_IRQ_0, onListEnd, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
  irq_set_enabled(DMA_IRQ_0, true);
}

// ---------- Transmit modes ----------

static void stopAll() {
  lo_off();
  looping = false;
  while (!finished) tight_loop_contents();
  pwm_set_both_levels(slice, BPSK_MID, BPSK_MID);
  digitalWrite(LED_BUILTIN, LOW);
}

static void carrierOn() {
  if (!lo_ready) Serial.println("Si5351 not responding: baseband only, no RF.");
  lo_on();
  digitalWrite(LED_BUILTIN, HIGH);
}

static int encodeMessage(int copies) {
  uint8_t frame[64];
  int len = ax25_frame(frame, GROUP_NUMBER, MESSAGE);
  int n = 0, level = 1;
  for (int i = 0; i < copies; i++)
    if (bpsk_encode(symbols, MAX_SYMBOLS, &n, &level, frame, len, FLAGS_BEFORE, FLAGS_AFTER)) return -1;
  return n;
}

static void sendMessages(int count) {
  stopAll();
  int n = encodeMessage(1);
  if (n < 0 || bpsk_burst(segments, MAX_SYMBOLS + BPSK_EXTRA + 1, symbols, n) < 0) {
    Serial.println("Message too long.");
    return;
  }
  for (int i = 1; i <= count; i++) {
    carrierOn();
    delay(5);                       // let the oscillator settle at zero baseband
    startPlayback(false);
    while (!finished) tight_loop_contents();
    delay(1);
    stopAll();
    Serial.printf("Sent %d of %d\n", i, count);
    if (i < count) delay(1000);
  }
}

static void startLoop(int n) {
  if (n < 0 || bpsk_loop(segments, MAX_SYMBOLS + BPSK_EXTRA + 1, symbols, n) < 0) {
    Serial.println("Message too long.");
    return;
  }
  carrierOn();
  startPlayback(true);
}

static void repeatMessage() {       // two copies, so the phase always joins up when it loops
  stopAll();
  startLoop(encodeMessage(2));
  Serial.println("Repeating the message without gaps. x = stop");
}

static void allZeros() {            // the phase flips every bit: two lines at +/-600 Hz
  stopAll();
  for (int i = 0; i < 1024; i++) symbols[i] = i & 1 ? -1 : 1;
  startLoop(1024);
  Serial.println("All zeros. x = stop");
}

static void constantPhase() {
  stopAll();
  carrierOn();
  pwm_set_both_levels(slice, BPSK_MID + BPSK_AMP, BPSK_MID + BPSK_AMP);
  Serial.println("Constant carrier. x = stop");
}

static void printHelp() {
  Serial.printf("\nBPSK transmitter, group %d, Si5351 %s\n", GROUP_NUMBER, lo_ready ? "OK" : "NOT FOUND");
  Serial.println("Connect an antenna or 50 ohm load BEFORE transmitting.");
  Serial.println("  m = one message         t = ten messages (Stage 1b and 2)");
  Serial.println("  r = repeat message      c = constant carrier (frequency, power, harmonics)");
  Serial.println("  z = all zeros           x = stop");
  Serial.println("  e<number> = set carrier error in Hz, e.g. e-120");
}

void setup() {
  set_sys_clock_khz(120000, true);  // gives exactly 1200 bit/s: 120 MHz / 1000 / 100
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Serial.begin(115200);
  setupPlayback();
  bpsk_init();
  Wire.setSDA(PIN_SDA);
  Wire.setSCL(PIN_SCL);
  Wire.setClock(100000);
  Wire.begin();
  lo_ready = lo_init(LO_ERROR_HZ);
}

void loop() {
  if (digitalRead(PIN_BUTTON) == LOW) sendMessages(10);
  if (!Serial.available()) return;
  switch (Serial.read()) {
    case 'm': sendMessages(1); break;
    case 't': sendMessages(10); break;
    case 'r': repeatMessage(); break;
    case 'z': allZeros(); break;
    case 'c': constantPhase(); break;
    case 'x': stopAll(); Serial.println("Stopped."); break;
    case 'e': {
      stopAll();
      long hz = Serial.parseInt();
      lo_ready = lo_init(hz);
      Serial.printf("Carrier error set to %ld Hz. Put it in LO_ERROR_HZ to keep it.\n", hz);
      break;
    }
    case '\r': case '\n': case ' ': break;
    default: printHelp();
  }
}
