// Calling bird: touch-triggered clip player.
// Sleeps in deep sleep with the touch electrode on D0 as the wake source. A touch wakes it, it plays
// /clip.wav from LittleFS, waits for the finger to lift, then goes straight back to sleep. On power-on
// or reset it beeps once a second for SETTLE_S seconds (time to stand the bird in its base), gives a
// long beep, then measures the electrode's idle reading (keep clear of it) instead of playing, and sleeps.
// Bluetooth: holding the touch for HOLD_MS (checked every HOLD_CHECK_MS) stops the clip and turns
// Bluetooth on, with a short beep every second while it's advertising (none once connected, so the amp
// is off during a transfer). It turns off again once nothing has been connected for BLE_WAIT_S. Otherwise Bluetooth stays off, for the lowest battery use. New firmware goes
// in over USB with the BOOT/RESET buttons; USE_DEEP_SLEEP 0 gives a version that behaves the same but
// never sleeps, so USB stays up for uploads.
// It also wakes every RECAL_HOURS to re-measure the idle reading and re-arm the touch wake-up,
// so slow drift (temperature, humidity, things placed near the bird) doesn't build up.
//
// Touch: uses the ESP-IDF touch driver (driver/touch_sens.h) directly, not Arduino's touchRead()/
// touchSleepWakeUpEnable(). In Arduino-ESP32 3.3.x touchSleepWakeUpEnable() doesn't apply the threshold
// you give it (the wake used the channel threshold Arduino set at start-up, 1.5% of the benchmark),
// and it keeps the touch sensor scanning continuously in deep sleep (a measurement every ~2 ms), which
// costs current and lets the hardware benchmark follow a slowly arriving finger.
// Here: in deep sleep only the touch channel runs (RTC peripherals powered down), one measurement
// every TOUCH_SLEEP_INTERVAL_MS, with a slow benchmark filter and TOUCH_WAKE_THRESHOLD as the wake level.
//
// Audio: S3 hardware PCM-to-PDM (I2S0, one-line DAC mode) on D1 -> RC filter/divider -> PAM8302.
// The PDM output runs continuously at the 50% mid-point (PCM 0) and the amp is only enabled while
// a clip plays, so level changes at start/stop happen while the amp is shut down: no clicks.
// Amp control: D3 -> PAM8302 SD directly, HIGH = amp on. The Adafruit board's R3 (10k pull-up
// from SD to VIN) is removed; a 100k pull-down on SD keeps the amp off in reset and while booting.
// (Earlier 2N7000 inverter version: AMP_ON_LEVEL 0, 100k gate pull-up to 3V3.)
//
// Clip: /clip.wav on LittleFS (the 'spiffs' partition), 16 kHz mono 16-bit PCM WAV. Anything else is
// refused, and a touch then gives a fast LED flicker instead of sound. docs/index.html makes it from
// an MP3 and sends it over Bluetooth (bluetooth.cpp). It can also be made by tools/make_clips.py into
// data/clip.wav and uploaded with `pio run -t uploadfs`.
//
// Recovery: every fault must end with the bird working again without the buttons. A crash or failed ESP_ERROR_CHECK restarts the chip; a watchdog restarts it if loop()
// hangs; a touch sensor that won't start is left off rather than stopping the boot.
// bluetooth.cpp looks after the link itself.

#include <Arduino.h>

#include <LittleFS.h>

#include "bluetooth.h"
#include "driver/gpio.h"
#include "driver/i2s_pdm.h"
#include "driver/touch_sens.h"
#include "esp_littlefs.h"
#include "esp_sleep.h"
#include "esp_task_wdt.h"

#define LOG_SERIAL Serial0                      // UART0: TX on D6 (GPIO43), 115200 baud, for logging on battery
constexpr gpio_num_t LED_PIN = GPIO_NUM_21;    // XIAO user LED, active low: lit while busy
constexpr gpio_num_t AUDIO_PIN = GPIO_NUM_2;   // XIAO D1
constexpr gpio_num_t AMP_SD_PIN = GPIO_NUM_4;  // XIAO D3
constexpr int AMP_ON_LEVEL = 1;                // 1: direct to SD; 0: via 2N7000 inverter
constexpr int TOUCH_CHANNEL = 1;               // XIAO D0 = GPIO1 = touch channel T1
// Wake when the reading rises this many counts above the touch hardware's own benchmark. Also used
// awake against the measured idle reading. Touch adds ~+1,350 counts; noise is ~10 counts and the
// idle reading has drifted ~50 counts between wakes. Was 600; 400 for more sensitivity. The release
// check uses half of this, so the finger must also be further away before it goes back to sleep.
constexpr uint32_t TOUCH_WAKE_THRESHOLD = 80;
// Charge/discharge cycles per measurement. Readings (and the touch delta) scale with this; 500 is
// what Arduino used, so readings and the threshold above are unchanged. A measurement takes ~2 ms.
constexpr uint32_t TOUCH_CHARGE_TIMES = 500;
// Time between touch measurements in deep sleep. Sleep current from the touch sensor scales roughly
// with measurement time / interval; worst-case wake latency is about two intervals. Max ~480 ms.
constexpr uint32_t TOUCH_SLEEP_INTERVAL_MS = 200;  // was 100
// 1: power down the RTC peripherals in deep sleep and run only the sleep channel (lowest current).
// 0: keep RTC peripherals powered and run the channel normally in sleep (try this if 1 misbehaves).
#define TOUCH_SLEEP_ALLOW_PD 1
// Test: 0 = touch sensor shut down completely in deep sleep (channel and controller deleted, clock
// gated) and no touch wake-up, for a baseline sleep-current measurement. Only reset or the
// RECAL_HOURS timer wakes it. 1 = normal.
#define TOUCH_WAKE_ENABLED 1

// Periodic recalibration; 0 = off. A brief timer wake-up (in awake mode, the same without the sleep).
constexpr uint32_t RECAL_HOURS = 6;

// Power-on countdown before the idle reading: a short beep at 0, 1, ... SETTLE_S-1 seconds, then a long
// beep at SETTLE_S seconds, after which the reading is taken (~0.5 s). Hands off from the long beep.
constexpr uint32_t SETTLE_S = 5;
constexpr uint32_t BEEP_HZ = 2000;
constexpr uint32_t BEEP_SHORT_MS = 60;
constexpr uint32_t BEEP_LONG_MS = 400;
constexpr float BEEP_LEVEL = 0.25f;  // of full scale (-12 dBFS); the clip peaks at -3 dBFS

// Long touch for Bluetooth: from the start of onTouch(), the electrode is checked every HOLD_CHECK_MS;
// if every check up to HOLD_MS finds it touched, the clip stops and Bluetooth comes on.
constexpr uint32_t HOLD_CHECK_MS = 500;
constexpr uint32_t HOLD_MS = 3000;
constexpr uint32_t BLE_WAIT_S = 30;       // Bluetooth turns off once nothing has been connected this long
constexpr uint32_t BLE_BEEP_MS = 1000;    // short beep this often while advertising
constexpr uint32_t AMP_START_MS = 100;    // amp on to first beep; a guess: the datasheet gives no figure
// After a clip is received: time for the DONE notification to reach the page before disconnecting.
constexpr uint32_t BLE_DONE_LINGER_MS = 500;

constexpr uint32_t WATCHDOG_S = 30;  // restart if loop() is stuck for this long

constexpr uint32_t CLIP_SAMPLE_RATE = 16000;  // the only format accepted: 16 kHz, mono, 16-bit PCM

// 1 = deep sleep between touches; uploads need the BOOT/RESET buttons.
// 0 = the same behaviour without sleeping, so USB stays connected and uploads work without the buttons.
// Where it would sleep, loop() polls the touch electrode at the sleep interval and decides a touch the way
// the sleep hardware does (see loop()); where it would wake, it runs the same code as the wake-up.
// Bluetooth (long touch) works the same in both modes.
#define USE_DEEP_SLEEP 1

RTC_DATA_ATTR static uint32_t touchIdle = 0;  // idle reading, kept through deep sleep
RTC_DATA_ATTR static uint32_t bootCount = 0;

void logf(const char* fmt, ...) {
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
  LOG_SERIAL.print(buf);
}

static i2s_chan_handle_t tx = nullptr;
static size_t queueFrames;  // samples the DMA buffers hold

static void audioInit(uint32_t rate) {
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.auto_clear = true;  // with no data queued, send PCM 0 (the mid-point)
  ESP_ERROR_CHECK(i2s_new_channel(&chanCfg, &tx, nullptr));
  queueFrames = chanCfg.dma_desc_num * chanCfg.dma_frame_num;

  i2s_pdm_tx_config_t cfg = {
      .clk_cfg = I2S_PDM_TX_CLK_DEFAULT_CONFIG(rate),
      .slot_cfg = I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
  };
  // Fixed-clock mode: fp 960, fs = rate/100 gives a 6.144 MHz PDM clock whatever the sample rate.
  // The default (fs 480) gave 128 x rate = 2.048 MHz, which left a lot of shaped noise near the
  // PAM8302's 250 kHz switching frequency, suspected of mixing down into the audio band as hiss.
  cfg.clk_cfg.up_sample_fs = rate / 100;
  cfg.slot_cfg.hp_en = false;  // no filtering in the converter
  cfg.gpio_cfg.clk = I2S_GPIO_UNUSED;
  cfg.gpio_cfg.dout = AUDIO_PIN;
  cfg.gpio_cfg.dout2 = I2S_GPIO_UNUSED;
  ESP_ERROR_CHECK(i2s_channel_init_pdm_tx_mode(tx, &cfg));
  ESP_ERROR_CHECK(i2s_channel_enable(tx));
}

static void writeSamples(const int16_t* p, size_t n) {
  size_t written;
  ESP_ERROR_CHECK(i2s_channel_write(tx, p, n * sizeof(int16_t), &written, portMAX_DELAY));
}

// Returns once everything written so far has played: i2s_channel_write returns once data is queued,
// so a full DMA queue of silence goes in behind it.
static void drainAudio() {
  static const int16_t silence[256] = {};
  for (size_t n = 0; n < queueFrames; n += 256) writeSamples(silence, 256);
}

// A sine beep with 5 ms fades, so no clicks. The amp must already be on.
static void beep(uint32_t ms) {
  static int16_t buf[256];
  if (!tx) audioInit(CLIP_SAMPLE_RATE);
  const uint32_t n = CLIP_SAMPLE_RATE * ms / 1000;
  const float ramp = CLIP_SAMPLE_RATE * 0.005f;
  const float w = 2.0f * float(M_PI) * BEEP_HZ / CLIP_SAMPLE_RATE;
  for (uint32_t i = 0; i < n;) {
    size_t k = 0;
    for (; k < 256 && i < n; ++k, ++i) {
      float env = min(1.0f, min(i, n - 1 - i) / ramp);
      buf[k] = int16_t(32767.0f * BEEP_LEVEL * env * sinf(w * i));
    }
    writeSamples(buf, k);
  }
  drainAudio();
}

// Power-on: time to put the bird down before the idle reading. The amp stays on for the whole countdown
// (not switched per beep, so no beep is cut short by its start-up) and is off before the reading.
static void settleCountdown() {
  gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);
  uint32_t t0 = millis();
  for (uint32_t i = 0; i <= SETTLE_S; ++i) {
    while (millis() - t0 < i * 1000) delay(1);
    beep(i < SETTLE_S ? BEEP_SHORT_MS : BEEP_LONG_MS);
  }
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);
}

static bool fsMounted = false;

// Set while mounting. Survives a restart (but not power-off), so if it's still set the mount crashed or
// hung, and would do so again every time: format instead. The clip is lost but can be sent again.
constexpr uint32_t MOUNTING = 0x4D4F554E;
RTC_NOINIT_ATTR static uint32_t mountMarker;

bool mountFs() {
  if (fsMounted) return true;
  uint32_t t0 = micros();
  if (mountMarker == MOUNTING) {
    logf("Last LittleFS mount didn't finish: formatting\n");
    mountMarker = 0;
    esp_littlefs_format("spiffs");  // not LittleFS.format(), which only works after begin()
  }
  mountMarker = MOUNTING;
  // formatOnFail: an unformatted partition (no uploadfs yet) gets an empty filesystem, ready for
  // a clip to be written later. A clip that won't mount is unreadable anyway.
  fsMounted = LittleFS.begin(true);
  mountMarker = 0;
  logf("LittleFS mount %s in %lu us\n", fsMounted ? "OK" : "FAILED", (unsigned long)(micros() - t0));
  return fsMounted;
}

static uint32_t le32(const uint8_t* b) { return b[0] | b[1] << 8 | b[2] << 16 | uint32_t(b[3]) << 24; }
static uint16_t le16(const uint8_t* b) { return b[0] | b[1] << 8; }

// Opens the clip and checks its header. On success the file is positioned at the first sample and
// dataBytes is the length of the sample data. Walks the chunks rather than assuming a 44-byte header.
static bool openClip(const char* path, File& f, uint32_t& dataBytes) {
  if (!mountFs()) return false;
  f = LittleFS.open(path, "r");
  if (!f) {
    logf("No %s\n", path);
    return false;
  }
  uint8_t b[16];
  if (f.read(b, 12) != 12 || memcmp(b, "RIFF", 4) || memcmp(b + 8, "WAVE", 4)) {
    logf("%s: not a WAV file\n", path);
    f.close();
    return false;
  }
  bool fmtOk = false;
  while (f.read(b, 8) == 8) {
    uint32_t len = le32(b + 4);
    if (!memcmp(b, "fmt ", 4)) {
      if (len < 16 || f.read(b, 16) != 16) break;
      uint16_t format = le16(b), channels = le16(b + 2), bits = le16(b + 14);
      uint32_t rate = le32(b + 4);
      fmtOk = format == 1 && channels == 1 && bits == 16 && rate == CLIP_SAMPLE_RATE;
      if (!fmtOk) {
        logf("%s: format %u, %u ch, %u bit, %lu Hz; need PCM, 1 ch, 16 bit, %lu Hz\n", path,
             format, channels, bits, (unsigned long)rate, (unsigned long)CLIP_SAMPLE_RATE);
        break;
      }
      len -= 16;
    } else if (!memcmp(b, "data", 4)) {
      if (!fmtOk) break;  // data before fmt: not something we write, so refuse it
      // A short file (interrupted copy) plays what is there rather than reading past the end.
      dataBytes = min(len, uint32_t(f.size() - f.position())) & ~1u;
      return true;
    }
    if (!f.seek(f.position() + len + (len & 1))) break;  // chunks are padded to even length
  }
  if (fmtOk) logf("%s: no data chunk\n", path);
  else logf("%s: bad or missing fmt chunk\n", path);
  f.close();
  return false;
}

bool clipValid(const char* path) {
  File f;
  uint32_t dataBytes;
  if (!openClip(path, f, dataBytes)) return false;
  f.close();
  return dataBytes > 0;
}

// Plays the clip from LittleFS. Returns false (without touching the amp) if there's no valid clip.
// stop() is called about every 64 ms; if it returns true the clip fades out over 10 ms and stops.
static bool playClip(bool (*stop)()) {
  static int16_t buf[1024];  // 64 ms per read at 16 kHz

  File f;
  uint32_t remaining;
  if (!openClip(CLIP_PATH, f, remaining)) return false;
  logf("Playing %s: %lu samples\n", CLIP_PATH, (unsigned long)(remaining / 2));

  if (!tx) audioInit(CLIP_SAMPLE_RATE);
  gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);  // amp on
  while (remaining) {
    feedLoopWDT();
    if (stop()) {
      // Fade out rather than cut, so there's no click; the amp then goes off with the output at 0.
      constexpr size_t FADE = CLIP_SAMPLE_RATE / 100;  // 10 ms
      size_t got = f.read(reinterpret_cast<uint8_t*>(buf), min(remaining, uint32_t(FADE * 2))) / 2;
      for (size_t i = 0; i < got; ++i) buf[i] = int32_t(buf[i]) * int32_t(got - i) / int32_t(got);
      if (got) writeSamples(buf, got);
      logf("Clip stopped\n");
      break;
    }
    size_t want = min(remaining, uint32_t(sizeof(buf)));
    size_t got = f.read(reinterpret_cast<uint8_t*>(buf), want) & ~size_t(1);
    if (!got) break;
    writeSamples(buf, got / 2);
    remaining -= got;
  }
  f.close();
  drainAudio();  // the clip has finished playing when this returns
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);  // amp off
  return true;
}

static touch_sensor_handle_t touchSens = nullptr;
static touch_channel_handle_t touchChan = nullptr;
// Static: the driver keeps a pointer to this for the deep-sleep configuration.
static touch_sensor_sample_config_t touchSample = {};

// Reads 0 if the touch sensor failed to start.
static uint32_t touchReadValue() {
  uint32_t v = 0;
  if (!touchChan) return v;
  touch_channel_read_data(touchChan, TOUCH_CHAN_DATA_TYPE_SMOOTH, &v);  // = raw: no smoothing set
  return v;
}

#define TRY(call)                                                  \
  do {                                                             \
    esp_err_t err = (call);                                        \
    if (err != ESP_OK) {                                           \
      logf("Touch: %s failed: %s\n", #call, esp_err_to_name(err)); \
      return false;                                                \
    }                                                              \
  } while (0)

// Sets up the touch channel and starts continuous scanning (a measurement every ~2 ms while awake).
static bool touchSetup() {
  touchSample.charge_times = TOUCH_CHARGE_TIMES;
  touchSample.charge_volt_lim_h = TOUCH_VOLT_LIM_H_2V2;
  touchSample.charge_volt_lim_l = TOUCH_VOLT_LIM_L_0V5;
  touchSample.idle_conn = TOUCH_IDLE_CONN_GND;
  touchSample.bias_type = TOUCH_BIAS_TYPE_SELF;

  touch_sensor_config_t sensCfg = {};
  sensCfg.power_on_wait_us = 256;  // clamped by the driver to the register maximum, as before
  sensCfg.meas_interval_us = 32;   // awake: back-to-back measurements
  sensCfg.max_meas_time_us = 0;
  sensCfg.sample_cfg_num = 1;
  sensCfg.sample_cfg = &touchSample;
  TRY(touch_sensor_new_controller(&sensCfg, &touchSens));

  touch_channel_config_t chanCfg = {};
  chanCfg.active_thresh[0] = TOUCH_WAKE_THRESHOLD;  // used for the wake if TOUCH_SLEEP_ALLOW_PD is 0
  chanCfg.charge_speed = TOUCH_CHARGE_SPEED_7;
  chanCfg.init_charge_volt = TOUCH_INIT_CHARGE_VOLT_DEFAULT;
  TRY(touch_sensor_new_channel(touchSens, TOUCH_CHANNEL, &chanCfg, &touchChan));

  // Hardware filter, which decides the deep-sleep wake (awake detection is done in software).
  // The benchmark only updates while the reading is within 1/4 of the threshold of it (denoise 1).
  // Arduino's default IIR 1/4 with 2 ms measurements let it follow a finger that arrived over more
  // than ~50 ms. At 1/64 and 100 ms per measurement its time constant is ~6 s.
  touch_sensor_filter_config_t filt = {};
  filt.benchmark.filter_mode = TOUCH_BM_IIR_FILTER_64;
  filt.benchmark.jitter_step = 4;  // unused in IIR mode
  filt.benchmark.denoise_lvl = 1;
  filt.data.smooth_filter = TOUCH_SMOOTH_NO_FILTER;  // noise is ~10 counts against a 600 threshold
  filt.data.active_hysteresis = 2;
  filt.data.debounce_cnt = 1;  // raise if there are false wakes
  TRY(touch_sensor_config_filter(touchSens, &filt));

  TRY(touch_sensor_enable(touchSens));
  TRY(touch_sensor_start_continuous_scanning(touchSens));
  uint32_t t0 = millis();  // wait for the first measurement, which reads 0 until it completes
  while (touchReadValue() == 0 && millis() - t0 < 50) delay(1);
  return true;
}

// On failure touch is left off, so the bird still starts and can be connected to.
static void touchInit() {
  if (!touchSetup()) touchChan = nullptr;
}

// Switches the touch sensor to its deep-sleep configuration: applied by ESP-IDF on entry to sleep.
// If that fails, ESP_ERROR_CHECK restarts the chip: better than sleeping with no way to wake it.
static void touchArmSleep() {
  ESP_ERROR_CHECK(touch_sensor_stop_continuous_scanning(touchSens));
  ESP_ERROR_CHECK(touch_sensor_disable(touchSens));
#if !TOUCH_WAKE_ENABLED
  ESP_ERROR_CHECK(touch_sensor_del_channel(touchChan));
  ESP_ERROR_CHECK(touch_sensor_del_controller(touchSens));
  touchChan = nullptr;
  touchSens = nullptr;
  return;
#endif
  touch_sensor_config_dslp_t slpSens = {};
  slpSens.power_on_wait_us = 256;
  slpSens.meas_interval_us = TOUCH_SLEEP_INTERVAL_MS * 1000.0f;
  slpSens.max_meas_time_us = 0;
  slpSens.sample_cfg_num = 1;
  slpSens.sample_cfg = &touchSample;  // same charge settings, so the threshold means the same

  touch_sleep_config_t slp = {};
  slp.slp_wakeup_lvl = TOUCH_DEEP_SLEEP_WAKEUP;
  slp.deep_slp_allow_pd = TOUCH_SLEEP_ALLOW_PD;
  slp.deep_slp_chan = touchChan;
  slp.deep_slp_thresh[0] = TOUCH_WAKE_THRESHOLD;
  slp.deep_slp_sens_cfg = &slpSens;
  ESP_ERROR_CHECK(touch_sensor_config_sleep_wakeup(touchSens, &slp));

  // Start the benchmark afresh (the sleep channel's own benchmark is also reset on entry to sleep).
  touch_chan_benchmark_config_t bm = {};
  bm.do_reset = true;
  ESP_ERROR_CHECK(touch_channel_config_benchmark(touchChan, &bm));

  ESP_ERROR_CHECK(touch_sensor_enable(touchSens));
  ESP_ERROR_CHECK(touch_sensor_start_continuous_scanning(touchSens));
}

static uint32_t measureTouchIdle() {
  for (int i = 0; i < 20; ++i) {  // the first readings after the channel starts are unreliable
    touchReadValue();
    delay(10);
  }
  uint64_t sum = 0;
  for (int i = 0; i < 32; ++i) {
    sum += touchReadValue();
    delay(10);
  }
  return uint32_t(sum / 32);
}

// Don't go back to sleep with a finger still on the bird, or it would wake straight away.
// Returns false if it gave up after 10 s (still touched, or the idle reading has drifted).
static bool waitForRelease() {
  uint32_t t0 = millis();
  uint32_t v;
  while ((v = touchReadValue()) > touchIdle + TOUCH_WAKE_THRESHOLD / 2) {
    if (millis() - t0 > 10000) {
      logf("Release wait timed out: touch %lu, idle %lu, release below %lu\n", (unsigned long)v,
           (unsigned long)touchIdle, (unsigned long)(touchIdle + TOUCH_WAKE_THRESHOLD / 2));
      return false;
    }
    feedLoopWDT();
    delay(50);
  }
  return true;
}

constexpr uint32_t SETTLE_MS = 1000;  // after release, before re-measuring idle and going to sleep

// Re-measure the idle reading. With a hand on the electrode this gives a high value, so loop() does it
// again when the reading drops well below it.
static void recalibrate() {
  touchIdle = measureTouchIdle();
  logf("Recalibrated, touch idle %lu\n", (unsigned long)touchIdle);
}

static void audioStop() {
  if (!tx) return;
  ESP_ERROR_CHECK(i2s_channel_disable(tx));
  ESP_ERROR_CHECK(i2s_del_channel(tx));
  tx = nullptr;
}

static void logBeforeSleep() {
  logf("Before sleep: touch");
  for (int i = 0; i < 5; ++i) {
    logf(" %lu", (unsigned long)touchReadValue());
    delay(20);
  }
  logf(" (idle %lu, threshold +%lu, sleep interval %lu ms)\n", (unsigned long)touchIdle,
       (unsigned long)TOUCH_WAKE_THRESHOLD, (unsigned long)TOUCH_SLEEP_INTERVAL_MS);
  LOG_SERIAL.flush();
}

static void sleepForever() {
  // No pin holds: in deep sleep the pins float, and the external resistors set the safe state:
  // the 1k (via 4.7k) pulls the amp input node to GND, and the 100k pull-down keeps SD low.
  audioStop();
  bleShutdown();  // ESP-IDF: Bluetooth must be disabled before deep sleep
  logBeforeSleep();
  touchArmSleep();
  if (RECAL_HOURS) esp_sleep_enable_timer_wakeup(uint64_t(RECAL_HOURS) * 3600ULL * 1000000ULL);
  gpio_set_level(LED_PIN, 1);  // LED off: if it stays lit or keeps relighting, sleep isn't happening
  esp_deep_sleep_start();
}

// Long-touch tracking. "Touched" uses the same level as waitForRelease(): idle + half the threshold.
static bool holding;           // every check so far has found the electrode touched
static uint32_t holdStart, nextHoldCheck;

// Call often. Checks the electrode every HOLD_CHECK_MS; returns true once it has been touched at every
// check for HOLD_MS. The first check that finds no touch ends the hold for good.
static bool holdComplete() {
  if (!holding) return false;
  uint32_t now = millis();
  if (int32_t(now - nextHoldCheck) >= 0) {
    nextHoldCheck += HOLD_CHECK_MS;
    uint32_t v = touchReadValue();
    logf("Hold check at %lu ms: touch %lu, needs > %lu\n", (unsigned long)(now - holdStart),
         (unsigned long)v, (unsigned long)(touchIdle + TOUCH_WAKE_THRESHOLD / 2));
    if (v <= touchIdle + TOUCH_WAKE_THRESHOLD / 2) {
      holding = false;
      return false;
    }
  }
  return now - holdStart >= HOLD_MS;
}

// Bluetooth on until a clip has been received (then it disconnects and the session ends) or nothing has
// been connected for BLE_WAIT_S. It beeps every BLE_BEEP_MS only while
// it is actually advertising: not if Bluetooth failed to start, and not while connected, so the amp is
// off during a transfer; beeping resumes if the page disconnects and it advertises again. The amp stays
// on through each run of beeps (not switched per beep, so none is cut short by its start-up).
static void bleSession() {
  logf("Long touch: Bluetooth on\n");
  uint32_t t0 = millis();
  bleStart();  // blocks while the stack initialises (first call after boot only)
  logf("bleStart took %lu ms\n", (unsigned long)(millis() - t0));
  bool beeping = false;
  uint32_t lastLink = millis(), nextBeep = 0, doneAt = 0;
  bool done = false;
  for (;;) {
    feedLoopWDT();
    bleTask();
    uint32_t now = millis();
    if (bleClipReceived()) {
      done = true;
      doneAt = now;
    }
    if (done && now - doneAt >= BLE_DONE_LINGER_MS) break;  // bleStop() below disconnects the page
    if (bleConnected() || bleBusy()) lastLink = now;
    else if (now - lastLink >= BLE_WAIT_S * 1000) break;

    bool advertising = bleAdvertising();
    if (advertising && !beeping) {
      gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);
      logf("Advertising: amp on, beeping\n");
      beeping = true;
      nextBeep = now + AMP_START_MS;  // give the amp a moment to start before the first beep
    } else if (!advertising && beeping) {
      gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);
      logf("Not advertising (connected?): amp off\n");
      beeping = false;
    }
    if (beeping && int32_t(now - nextBeep) >= 0) {
      beep(BEEP_SHORT_MS);  // ~150 ms with the drain
      nextBeep += BLE_BEEP_MS;
    }
    delay(5);
  }
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);
  bleStop();
  logf("Bluetooth off\n");
}

// Signals with the speaker (the LED can't be seen once the bird is closed). The amp is switched on once
// for each signal, not per beep, with AMP_START_MS before the first beep.

// No valid clip: three quick beeps instead of the clip.
static void noClipSignal() {
  gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);
  delay(AMP_START_MS);
  for (int i = 0; i < 3; ++i) {
    beep(BEEP_SHORT_MS);  // ~150 ms with the drain
    delay(50);
  }
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);
}

// After a Bluetooth session: short beeps every BLE_BEEP_MS through the settle time, silence for the idle
// reading (amp off, so it can't disturb it), then a long beep: ready for a touch.
static void afterBleSignalAndRecalibrate() {
  gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);
  delay(AMP_START_MS);
  uint32_t t0 = millis();
  for (uint32_t t = 0; t < SETTLE_MS; t += BLE_BEEP_MS) {
    while (millis() - t0 < t) delay(1);
    beep(BEEP_SHORT_MS);
  }
  while (millis() - t0 < SETTLE_MS) delay(1);
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);
  recalibrate();
  gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);
  delay(AMP_START_MS);
  beep(BEEP_LONG_MS);
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);
}

// What happens on a touch: play the clip (or three quick beeps if there is none) while timing the touch.
// A long touch stops the clip and runs a Bluetooth session. Then wait for the finger to lift.
static void onTouch() {
  gpio_set_level(LED_PIN, 0);  // LED on
  holding = true;
  holdStart = millis();
  nextHoldCheck = holdStart + HOLD_CHECK_MS;
  if (!playClip(holdComplete)) noClipSignal();
  // The clip may have finished before HOLD_MS: keep timing until the finger lifts or the hold completes.
  while (holding && !holdComplete()) {
    feedLoopWDT();
    delay(10);
  }
  if (holding) {
    bleSession();
    // No release wait: the finger has been off for the whole session, and touchIdle is from before it
    // (the previous touch, possibly long ago, and without the radio's effect on the readings), so the
    // release check could time out on drift alone. The fresh idle reading here replaces it.
    afterBleSignalAndRecalibrate();
  } else if (!waitForRelease()) {
    recalibrate();
  } else {
    // Entry to deep sleep resets the wake benchmark to the reading at that moment. Going to sleep
    // straight after the finger lifted made the next touch less sensitive; waiting ~1.5 s fixed it.
    // Logs showed no recovery curve after release, just noise, so a fixed delay is enough. Then
    // re-measure idle (~0.5 s, so ~1.5 s in all): otherwise touchIdle is only measured at power-on,
    // on the timer wake and after a release timeout, and drift eats into waitForRelease's margin.
    delay(SETTLE_MS);
    recalibrate();
  }
}

static void watchdogStart() {
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WATCHDOG_S * 1000;
  cfg.idle_core_mask = 1 << 0;  // as the Arduino core sets it
  cfg.trigger_panic = true;     // restart rather than just log
  esp_err_t err = esp_task_wdt_reconfigure(&cfg);
  if (err != ESP_OK) logf("Watchdog: %s\n", esp_err_to_name(err));
  enableLoopWDT();
}

// Power-on, reset or restart: countdown, then the idle reading.
static void coldStart() {
  touchInit();
  settleCountdown();  // also gives a serial monitor time to attach
  touchIdle = measureTouchIdle();
  logf("Touch idle %lu, threshold +%lu\n", (unsigned long)touchIdle, (unsigned long)TOUCH_WAKE_THRESHOLD);
}

void setup() {
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);  // amp off; set before enabling the output: no glitch
  gpio_set_direction(AMP_SD_PIN, GPIO_MODE_OUTPUT);
  gpio_set_level(LED_PIN, 0);  // LED on while starting
  gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never block on serial output when no USB host is reading
  LOG_SERIAL.begin(115200);
  watchdogStart();

#if USE_DEEP_SLEEP
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  logf("Boot %lu, wake cause %d, reset reason %d\n", (unsigned long)++bootCount, int(cause),
       int(esp_reset_reason()));
  if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    touchInit();
    recalibrate();
  } else if (cause == ESP_SLEEP_WAKEUP_TOUCHPAD) {
    touchInit();
    onTouch();
  } else {
    coldStart();
  }
  sleepForever();  // every path ends here: loop() never runs in this mode
#else
  logf("Awake mode (no deep sleep), reset reason %d\n", int(esp_reset_reason()));
  coldStart();
  // loop() then does what sleepForever() would.
#endif
}

// Awake mode only (USE_DEEP_SLEEP 0): stands in for deep sleep and the wake-ups.
// "Sleep" starts as sleepForever() does: audio shut down, the same log line, and the benchmark reset to
// the reading at that moment. Then, like the sleep hardware (settings in touchSetup()/touchArmSleep()):
// one reading every TOUCH_SLEEP_INTERVAL_MS; a touch is one reading above the benchmark by
// TOUCH_WAKE_THRESHOLD (debounce_cnt 1); the benchmark follows drift through an IIR 1/64 filter that
// only updates while the reading is within a quarter of the threshold of it (denoise_lvl 1).
// A "touch wake" runs onTouch() and a "timer wake" after RECAL_HOURS runs recalibrate(), as setup() does
// in deep-sleep mode. Differences from real sleep: the touch sensor keeps scanning every ~2 ms with the
// RTC peripherals powered (it reports its latest reading), and the CPU, USB and radio clocks stay on,
// so readings may differ slightly from those the sleep hardware takes.
void loop() {
  static bool asleep = false;
  static float benchmark = 0;
  static uint32_t sleptAt = 0;

  if (!asleep) {
    audioStop();
    logBeforeSleep();
    benchmark = touchReadValue();
    sleptAt = millis();
    asleep = true;
    gpio_set_level(LED_PIN, 1);  // LED off, as in sleep
  }

  delay(TOUCH_SLEEP_INTERVAL_MS);
  float raw = touchReadValue();
  if (raw > benchmark + TOUCH_WAKE_THRESHOLD) {
    logf("Touch wake (awake mode): %lu, benchmark %lu\n", (unsigned long)raw, (unsigned long)benchmark);
    onTouch();
    asleep = false;
  } else if (RECAL_HOURS && millis() - sleptAt >= RECAL_HOURS * 3600000UL) {
    logf("Timer wake (awake mode)\n");
    recalibrate();
    asleep = false;
  } else if (fabsf(raw - benchmark) <= TOUCH_WAKE_THRESHOLD / 4.0f) {
    benchmark += (raw - benchmark) / 64.0f;
  }
}
