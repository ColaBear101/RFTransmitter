// CubeSat BPSK transmitter, original ESP32 (ESP32-WROOM-32, for example DOIT ESP32 DEVKIT V1)
// 1200 bit/s AX.25 at 146.850 MHz. Board package: "esp32" by Espressif Systems.
// The ESP32-S3 and C3 will not work: they have no DAC.
//
// The two built-in 8-bit DACs carry the shaped baseband as an opposite pair, 120000 samples/s each.
// Baseband = low-pass(GPIO25) - low-pass(GPIO26), which is 0 V when idle.
// The ESP32's own Wi-Fi/Bluetooth radio is never started.
//
// SAFETY: never transmit without an antenna or a 50 ohm load connected.

#include <Wire.h>
#include "driver/dac_continuous.h"
#include "bpsk.h"
#include "si5351_lo.h"

// ---------- Change these two ----------
#define GROUP_NUMBER 1          // your group number, 0-15 (becomes the source SSID)
#define LO_ERROR_HZ  0          // measured carrier frequency - 146850000

// ---------- Pins ----------
// Baseband: GPIO25 (+) and GPIO26 (-). Fixed, these are the only two DAC pins.
#define PIN_SDA        21
#define PIN_SCL        22
#define PIN_BUTTON     27       // to GND: sends 10 messages
#define PIN_LED        2        // blue LED on most 30-pin boards

#define MESSAGE      "Hello"
#define FLAGS_BEFORE 60         // 400 ms preamble (requirement: at least 300 ms)
#define FLAGS_AFTER  4
#define MAX_SYMBOLS  2048
#define DAC_BUFFERS  8          // one symbol each, so 6.7 ms from loading to output

static int8_t symbols[MAX_SYMBOLS];
static const uint8_t *segments[MAX_SYMBOLS + BPSK_EXTRA + 1];
static uint8_t silence[BPSK_SEG_BYTES], constant[BPSK_SEG_BYTES];
static dac_continuous_handle_t dac;
static const uint8_t *volatile idle_segment = silence;     // sent when no message is playing
static const uint8_t **volatile play_pos;
static volatile bool playing = false, looping = false, finished = true;
static volatile int drain = 0;
static volatile uint32_t symbols_sent = 0;
static bool lo_ready = false, dac_ready = false;

extern "C" int si_write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x60);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ---------- Playback: the DAC runs all the time, and each finished buffer is refilled ----------

static bool onBufferSent(dac_continuous_handle_t h, const dac_event_data_t *e, void *) {  // interrupt
  const uint8_t *seg = idle_segment;
  if (playing && !*play_pos) {                  // end of the list
    if (looping) play_pos = segments;
    else { playing = false; drain = DAC_BUFFERS + 1; }
  } else if (drain) {
    drain = drain - 1;
    if (!drain) finished = true;                // the last symbol has left the DAC
  }
  if (playing) { seg = *play_pos; play_pos = play_pos + 1; }
  size_t loaded;
  dac_continuous_write_asynchronously(h, (uint8_t *)e->buf, e->buf_size, seg, BPSK_SEG_BYTES, &loaded);
  symbols_sent = symbols_sent + 1;
  return false;
}

static void startPlayback(bool loop) {
  looping = loop;
  finished = false;
  play_pos = segments;
  playing = true;                               // last: the interrupt starts reading here
}

static bool setupPlayback() {
  for (int i = 0; i < BPSK_SPS; i++) {
    silence[2 * i] = silence[2 * i + 1] = BPSK_MID;
    constant[2 * i] = BPSK_MID + BPSK_AMP;
    constant[2 * i + 1] = BPSK_MID - BPSK_AMP;
  }
  dac_continuous_config_t c = {};
  c.chan_mask = DAC_CHANNEL_MASK_ALL;           // GPIO25 and GPIO26
  c.desc_num = DAC_BUFFERS;
  c.buf_size = 2 * BPSK_SEG_BYTES;              // the driver widens each code to 16 bits
  c.freq_hz = 1200 * BPSK_SPS;                  // 160 MHz / (41 + 2/3) / 32 = exactly 120 kHz
  c.offset = 0;
  c.clk_src = DAC_DIGI_CLK_SRC_DEFAULT;
  c.chan_mode = DAC_CHANNEL_MODE_ALTER;         // codes go to the two pins in turn
  dac_event_callbacks_t cb = {};
  cb.on_convert_done = onBufferSent;
  return dac_continuous_new_channels(&c, &dac) == ESP_OK
      && dac_continuous_register_event_callback(dac, &cb, NULL) == ESP_OK
      && dac_continuous_enable(dac) == ESP_OK
      && dac_continuous_start_async_writing(dac) == ESP_OK;
}

static void waitForPlayback() {
  while (!finished) delay(1);
}

// ---------- Transmit modes ----------

static void stopAll() {
  lo_off();
  digitalWrite(PIN_LED, LOW);
  playing = false;
  idle_segment = silence;
  delay(DAC_BUFFERS + 1);                       // let what is already loaded run out
  finished = true;
}

static void carrierOn() {
  if (!lo_ready) Serial.println("Si5351 not responding: baseband only, no RF.");
  lo_on();
  digitalWrite(PIN_LED, HIGH);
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
    waitForPlayback();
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
  delay(5);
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
  idle_segment = constant;
  carrierOn();
  Serial.println("Constant carrier. x = stop");
}

static void printHelp() {
  uint32_t t = micros(), n = symbols_sent;
  delay(1000);
  float rate = (symbols_sent - n) * 1e6f / (micros() - t);
  Serial.printf("\nBPSK transmitter, group %d, Si5351 %s, DAC %s\n", GROUP_NUMBER,
                lo_ready ? "OK" : "NOT FOUND", dac_ready ? "OK" : "FAILED");
  Serial.printf("Measured bit rate: %.0f bit/s (must be 1200, +/-2)\n", rate);
  Serial.println("Connect an antenna or 50 ohm load BEFORE transmitting.");
  Serial.println("  m = one message         t = ten messages (Stage 1b and 2)");
  Serial.println("  r = repeat message      c = constant carrier (frequency, power, harmonics)");
  Serial.println("  z = all zeros           x = stop");
  Serial.println("  e<number> = set carrier error in Hz, e.g. e-120");
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  lo_ready = lo_init(LO_ERROR_HZ);  // first, so the RF is off after any reset
  bpsk_init();
  dac_ready = setupPlayback();
}

void loop() {
  if (!dac_ready) { printHelp(); return; }      // never transmit without a working DAC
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
