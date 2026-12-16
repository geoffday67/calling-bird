// Touch test: prints the raw touch reading from D0 (GPIO1, touch channel T1) 20 times a second,
// with its change from a baseline taken at start-up. On the ESP32-S3 the value RISES when touched.
// Keep clear of the electrode for the first couple of seconds while the baseline is measured.
//
// Output goes to USB serial and to UART0 (TX on D6, 115200 baud) for logging when on battery.
// The user LED lights while the reading is above the threshold, so the test also works with
// nothing connected at all.

#include <Arduino.h>

constexpr uint8_t TOUCH_PIN = 1;          // XIAO D0
#define LOG_SERIAL Serial0                      // UART0: TX on D6 (GPIO43), 115200 baud, for logging on battery
constexpr uint8_t LED_PIN = 21;           // XIAO user LED, active low
constexpr uint32_t SAMPLE_MS = 50;
constexpr float THRESHOLD_PCT = 2.0f;     // LED on above baseline + this

static uint32_t baseline;

static void logf(const char *fmt, ...) {
  char buf[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
  LOG_SERIAL.print(buf);
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // don't block when no USB host is reading
  LOG_SERIAL.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // LED off
  delay(2000);  // time for a serial monitor to attach

  // The first readings after the touch channel starts are not representative: discard them.
  for (int i = 0; i < 20; ++i) {
    touchRead(TOUCH_PIN);
    delay(10);
  }

  uint64_t sum = 0;
  for (int i = 0; i < 32; ++i) {
    sum += touchRead(TOUCH_PIN);
    delay(10);
  }
  baseline = uint32_t(sum / 32);
  logf("Baseline %lu\n", (unsigned long)baseline);
}

void loop() {
  uint32_t raw = touchRead(TOUCH_PIN);
  int32_t delta = int32_t(raw) - int32_t(baseline);
  float pct = 100.0f * delta / float(baseline);
  digitalWrite(LED_PIN, pct > THRESHOLD_PCT ? LOW : HIGH);
  logf("raw=%lu delta=%ld (%+.1f%%)\n", (unsigned long)raw, (long)delta, pct);
  delay(SAMPLE_MS);
}
