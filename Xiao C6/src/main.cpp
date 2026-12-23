// Calling bird, XIAO ESP32-C6 version: switch-triggered clip player.
// Ported from Xiao S3/src/main.cpp. The C6 has no capacitive touch, so the trigger is a switch on D0.
//
// Sleeps in deep sleep with the switch on D0 as the wake source. A press wakes it, it plays /clip.wav
// from LittleFS, waits for the switch to be released, then goes straight back to sleep. On power-on or
// reset it gives one long beep (ready) and sleeps.
// Bluetooth: holding the switch for HOLD_MS (released for under HOLD_RELEASE_MS) stops the clip and turns
// Bluetooth on, with a short beep every second while it's advertising (none once connected, so the amp
// is off during a transfer). It turns off again once nothing has been connected for BLE_WAIT_S.
// Otherwise Bluetooth stays off, for the lowest battery use. New firmware goes in over USB with the
// BOOT/RESET buttons; USE_DEEP_SLEEP 0 gives a version that behaves the same but never sleeps, so USB
// stays up for uploads.
//
// Switch: D0 (GPIO0, an LP GPIO, so it can wake the chip) to GND when pressed. Deep-sleep wake on a low
// level, by one of two mechanisms (WAKE_USE_GPIO): the C6's deep-sleep GPIO wake-up (the pad stays a
// digital GPIO, its pull-up held through sleep with gpio_hold_en(), as ESP-IDF's own
// gpio_deep_sleep_wakeup_prepare() does) or EXT1 any-low (the pad switched to the LP IO, with the LP pull-up).
// The EXT1 version woke continually: the pin evidently read low in sleep, i.e. the LP pull-up wasn't
// holding it up. The pull-up is internal (SWITCH_INTERNAL_PULLUP 1) or an external resistor to 3V3
// (SWITCH_INTERNAL_PULLUP 0; ESP-IDF recommends an external pull-up for low-level wake, and one in
// parallel with the internal one does no harm). A normally-open switch draws nothing while open.
// If the switch is still closed when it's time to sleep (stuck, or something resting on it), a low-level
// wake would fire again at once and flatten the battery, so it sleeps on a timer instead and checks again
// every STUCK_RETRY_S.
//
// Audio: C6 hardware PCM-to-PDM (I2S0, one-line DAC mode) on D1 -> RC filter/divider -> PAM8302.
// The PDM output runs continuously at the 50% mid-point (PCM 0) and the amp is only enabled while
// a clip plays, so level changes at start/stop happen while the amp is shut down: no clicks.
// Amp control: D3 -> PAM8302 SD directly, HIGH = amp on. The Adafruit board's R3 (10k pull-up
// from SD to VIN) is removed; a 100k pull-down on SD keeps the amp off in reset and while booting.
//
// Antenna: the Arduino variant (variants/XIAO_ESP32C6/variant.cpp) drives GPIO3 LOW (RF switch power on)
// and GPIO14 LOW (ceramic antenna) at boot. ANTENNA_EXTERNAL 1 switches to the U.FL connector.
//
// Clip: /clip.wav on LittleFS (the 'spiffs' partition of no_ota.csv), 16 kHz mono 16-bit PCM WAV.
// Anything else is refused, and a press then gives three quick beeps instead of the clip.
// docs/index.html makes it from an MP3 and sends it over Bluetooth (bluetooth.cpp). It can also be made
// by tools/make_clips.py into data/clip.wav and uploaded with `pio run -t uploadfs`.
//
// Recovery: every fault must end with the bird working again without the buttons. A crash or failed
// ESP_ERROR_CHECK restarts the chip; a watchdog restarts it if loop() hangs. bluetooth.cpp looks after
// the link itself.

#include <Arduino.h>

#include <LittleFS.h>

#include "bluetooth.h"
#include "driver/gpio.h"
#include "driver/i2s_pdm.h"
#include "driver/rtc_io.h"
#include "esp_littlefs.h"
#include "esp_sleep.h"
#include "esp_task_wdt.h"

#define LOG_SERIAL Serial0                      // UART0: TX on D6 (GPIO16), 115200 baud, for logging on battery
constexpr gpio_num_t LED_PIN = GPIO_NUM_15;    // XIAO C6 user LED (LED_BUILTIN): lit while busy
constexpr int LED_ON_LEVEL = 0;                // assumed active low, as on the S3: check, and flip if needed
constexpr gpio_num_t AUDIO_PIN = GPIO_NUM_1;   // XIAO D1
constexpr gpio_num_t AMP_SD_PIN = GPIO_NUM_21; // XIAO D3
constexpr int AMP_ON_LEVEL = 1;                // 1: direct to SD; 0: via 2N7000 inverter
constexpr gpio_num_t SWITCH_PIN = GPIO_NUM_0;  // XIAO D0: switch to GND, LOW = pressed. Must be GPIO0-7.
// 1: internal pull-up (awake and, held, in deep sleep). 0: external pull-up to 3V3 fitted, internal off.
#define SWITCH_INTERNAL_PULLUP 1
// 1: deep-sleep GPIO wake-up (esp_deep_sleep_enable_gpio_wakeup). 0: EXT1 any-low (woke continually).
#define WAKE_USE_GPIO 1
#define ANTENNA_EXTERNAL 0  // 1: U.FL connector (GPIO14 HIGH); 0: on-board ceramic antenna

// Debounce. A reading is "pressed" if most of SWITCH_SAMPLES readings SWITCH_SAMPLE_MS apart are low.
// Released means high for RELEASE_STABLE_MS without a break.
constexpr int SWITCH_SAMPLES = 5;
constexpr uint32_t SWITCH_SAMPLE_MS = 1;
constexpr uint32_t RELEASE_STABLE_MS = 50;
constexpr uint32_t RELEASE_TIMEOUT_MS = 10000;  // stop waiting for release; sleepForever() handles it
constexpr uint32_t STUCK_RETRY_S = 60;          // switch still closed at sleep: check again this often

constexpr uint32_t BEEP_HZ = 2000;
constexpr uint32_t BEEP_SHORT_MS = 60;
constexpr uint32_t BEEP_LONG_MS = 400;
constexpr float BEEP_LEVEL = 0.25f;  // of full scale (-12 dBFS); the clip peaks at -3 dBFS

// Long press for Bluetooth: from the start of onPress() the switch is read on every holdComplete() call
// (~every 64 ms while the clip plays, every 10 ms after). The hold ends only once the switch has read
// released for HOLD_RELEASE_MS without a break, so a contact that breaks for a moment doesn't cancel it.
// If it's still held at HOLD_MS, the clip stops and Bluetooth comes on. HOLD_LOG_MS: a log line this often.
constexpr uint32_t HOLD_MS = 3000;
constexpr uint32_t HOLD_RELEASE_MS = 150;
constexpr uint32_t HOLD_LOG_MS = 500;
constexpr uint32_t BLE_WAIT_S = 30;       // Bluetooth turns off once nothing has been connected this long
constexpr uint32_t BLE_BEEP_MS = 1000;    // short beep this often while advertising
constexpr uint32_t AMP_START_MS = 100;    // amp on to first beep; a guess: the datasheet gives no figure
// After a clip is received: time for the DONE notification to reach the page before disconnecting.
constexpr uint32_t BLE_DONE_LINGER_MS = 500;

constexpr uint32_t WATCHDOG_S = 30;  // restart if loop() is stuck for this long

constexpr uint32_t CLIP_SAMPLE_RATE = 16000;  // the only format accepted: 16 kHz, mono, 16-bit PCM
// Diagnostic: attenuate the clip by 6 dB per step (arithmetic right shift) before the PCM-to-PDM
// converter. 0 = as stored (peaks at -3 dBFS). 1 = -6 dB: if the mid-clip whistling stops, the converter's
// sigma-delta modulator is overloading; then keep the level down here and make it up in the analog gain.
#define CLIP_ATTEN_SHIFT 0

// 1 = deep sleep between presses; uploads need the BOOT/RESET buttons.
// 0 = the same behaviour without sleeping, so USB stays connected and uploads work without the buttons.
// Where it would sleep, loop() polls the switch; where it would wake, it runs the same code as the wake-up.
// Bluetooth (long press) works the same in both modes.
#define USE_DEEP_SLEEP 1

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

static void ledSet(bool on) { gpio_set_level(LED_PIN, on ? LED_ON_LEVEL : !LED_ON_LEVEL); }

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
  // (Same I2S hardware version as the S3, so the same settings; untested on the C6: check the clock.)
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
// Integer maths only in the sample loop. The C6 (RV32IMAC) has no FPU, so the S3 version's per-sample
// sinf() and float maths ran in software, too slowly once the sinf() argument grew: the DMA queue ran dry
// part way through each beep and auto_clear filled the gaps with silence, chopping the beep into chirps.
// Now: a 256-entry sine table (built once) read by a 32-bit phase accumulator.
static void beep(uint32_t ms) {
  static int16_t buf[256];
  static int16_t sineTable[256];
  static bool tableReady = false;
  if (!tableReady) {
    for (int i = 0; i < 256; ++i)
      sineTable[i] = int16_t(lroundf(32767.0f * BEEP_LEVEL * sinf(2.0f * float(M_PI) * i / 256)));
    tableReady = true;
  }
  if (!tx) audioInit(CLIP_SAMPLE_RATE);
  const uint32_t n = CLIP_SAMPLE_RATE * ms / 1000;
  const int32_t ramp = CLIP_SAMPLE_RATE / 200;  // 5 ms
  const uint32_t step = uint32_t((uint64_t(BEEP_HZ) << 32) / CLIP_SAMPLE_RATE);
  uint32_t phase = 0;
  for (uint32_t i = 0; i < n;) {
    size_t k = 0;
    for (; k < 256 && i < n; ++k, ++i) {
      int32_t edge = int32_t(min(i, n - 1 - i));
      int32_t v = sineTable[phase >> 24];
      if (edge < ramp) v = v * edge / ramp;
      buf[k] = int16_t(v);
      phase += step;
    }
    writeSamples(buf, k);
  }
  drainAudio();
}

// One long beep with its own amp on/off: power-on and after a Bluetooth session ("ready").
static void readyBeep() {
  gpio_set_level(AMP_SD_PIN, AMP_ON_LEVEL);
  delay(AMP_START_MS);
  beep(BEEP_LONG_MS);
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
      for (size_t i = 0; i < got; ++i)
        buf[i] = (int32_t(buf[i]) >> CLIP_ATTEN_SHIFT) * int32_t(got - i) / int32_t(got);
      if (got) writeSamples(buf, got);
      logf("Clip stopped\n");
      break;
    }
    size_t want = min(remaining, uint32_t(sizeof(buf)));
    size_t got = f.read(reinterpret_cast<uint8_t*>(buf), want) & ~size_t(1);
    if (!got) break;
#if CLIP_ATTEN_SHIFT
    for (size_t i = 0; i < got / 2; ++i) buf[i] >>= CLIP_ATTEN_SHIFT;
#endif
    writeSamples(buf, got / 2);
    remaining -= got;
  }
  f.close();
  drainAudio();  // the clip has finished playing when this returns
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);  // amp off
  return true;
}

// ---- Switch ----

// Called at every boot. After a deep-sleep wake the pin is still an RTC (LP) IO set up for EXT1:
// hand it back to the digital GPIO matrix before reading it.
static void switchInit() {
  gpio_hold_dis(SWITCH_PIN);  // held through deep sleep by sleepForever() / ESP-IDF
  rtc_gpio_hold_dis(SWITCH_PIN);
  rtc_gpio_deinit(SWITCH_PIN);  // back to the digital GPIO matrix if EXT1 left it on the LP IO
  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << SWITCH_PIN;
  io.mode = GPIO_MODE_INPUT;
  io.pull_up_en = SWITCH_INTERNAL_PULLUP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type = GPIO_INTR_DISABLE;
  ESP_ERROR_CHECK(gpio_config(&io));
  delay(1);  // let the pull-up charge the line before the first reading
}

static bool switchRaw() { return gpio_get_level(SWITCH_PIN) == 0; }

// Debounced: pressed if most of SWITCH_SAMPLES readings are low (takes ~SWITCH_SAMPLES ms).
static bool switchPressed() {
  int low = 0;
  for (int i = 0; i < SWITCH_SAMPLES; ++i) {
    if (i) delay(SWITCH_SAMPLE_MS);
    low += switchRaw();
  }
  return low * 2 > SWITCH_SAMPLES;
}

// Don't go back to sleep with the switch still closed, or it would wake straight away. Returns false if
// it gave up after RELEASE_TIMEOUT_MS; sleepForever() then sleeps on a timer instead of the switch.
static bool waitForRelease() {
  uint32_t t0 = millis(), highSince = millis();
  while (millis() - highSince < RELEASE_STABLE_MS) {
    if (switchRaw()) highSince = millis();
    if (millis() - t0 > RELEASE_TIMEOUT_MS) {
      logf("Release wait timed out: switch still closed\n");
      return false;
    }
    feedLoopWDT();
    delay(2);
  }
  return true;
}

static void audioStop() {
  if (!tx) return;
  ESP_ERROR_CHECK(i2s_channel_disable(tx));
  ESP_ERROR_CHECK(i2s_del_channel(tx));
  tx = nullptr;
}

static void logBeforeSleep() {
  logf("Before sleep: switch %s\n", switchRaw() ? "closed" : "open");
  LOG_SERIAL.flush();
}

static void sleepForever() {
  // No pin holds except the switch pull-up: in deep sleep the pins float, and the external resistors set
  // the safe state: the 1k (via 4.7k) pulls the amp input node to GND, and the 100k pull-down keeps SD low.
  audioStop();
  bleShutdown();  // ESP-IDF: Bluetooth must be disabled before deep sleep
  logBeforeSleep();
  if (switchRaw()) {
    logf("Switch closed: no switch wake, checking again in %lu s\n", (unsigned long)STUCK_RETRY_S);
    esp_sleep_enable_timer_wakeup(uint64_t(STUCK_RETRY_S) * 1000000ULL);
  } else {
#if WAKE_USE_GPIO
    // The pad stays digital: set its pull-up and hold the pad state through sleep. (With
    // CONFIG_ESP_SLEEP_GPIO_ENABLE_INTERNAL_RESISTORS, ESP-IDF also enables the pull-up itself.)
    if (SWITCH_INTERNAL_PULLUP) ESP_ERROR_CHECK(gpio_pullup_en(SWITCH_PIN));
    ESP_ERROR_CHECK(gpio_pulldown_dis(SWITCH_PIN));
    // Each pad also has a separate sleep configuration (IO MUX MCU_IE/MCU_WPU/MCU_WPD, used when SLP_SEL
    // is set). With CONFIG_ESP_SLEEP_GPIO_RESET_WORKAROUND (ESP-IDF default y on the C6), start-up code
    // (esp_sleep_startup_init in sleep_gpio.c) sets every pad's sleep configuration to input off, no
    // pulls, and turns SLP_SEL on. Give this pad input + pull-up in its sleep configuration too, so it
    // is pulled up whichever configuration is in force.
    ESP_ERROR_CHECK(gpio_sleep_set_direction(SWITCH_PIN, GPIO_MODE_INPUT));
    ESP_ERROR_CHECK(gpio_sleep_set_pull_mode(SWITCH_PIN, SWITCH_INTERNAL_PULLUP ? GPIO_PULLUP_ONLY : GPIO_FLOATING));
    ESP_ERROR_CHECK(gpio_hold_en(SWITCH_PIN));
    ESP_ERROR_CHECK(esp_deep_sleep_enable_gpio_wakeup(1ULL << SWITCH_PIN, ESP_GPIO_WAKEUP_GPIO_LOW));
#else
#if SWITCH_INTERNAL_PULLUP
    // As ESP-IDF's deep_sleep example: the LP IO pull-up, kept through sleep (EXT1 locks the pad
    // state on entry to sleep and releases it on wake).
#if SOC_PM_SUPPORT_RTC_PERIPH_PD
    ESP_ERROR_CHECK(esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON));
#endif
    ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(SWITCH_PIN));
    ESP_ERROR_CHECK(rtc_gpio_pullup_en(SWITCH_PIN));
#else
    ESP_ERROR_CHECK(rtc_gpio_pullup_dis(SWITCH_PIN));
    ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(SWITCH_PIN));
#endif
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(1ULL << SWITCH_PIN, ESP_EXT1_WAKEUP_ANY_LOW));
#endif
  }
  ledSet(false);  // LED off: if it stays lit or keeps relighting, sleep isn't happening
  esp_deep_sleep_start();
}

// Long-press tracking.
static bool holding;             // not yet released (for HOLD_RELEASE_MS) since the press
static uint32_t holdStart;       // the press (start of onPress())
static uint32_t lastLow;         // last time the switch read pressed
static uint32_t nextHoldLog;
static uint32_t lowReads, highReads;  // since the last log line

static void holdBegin() {
  holding = true;
  holdStart = lastLow = millis();  // the wake itself was a press
  nextHoldLog = holdStart + HOLD_LOG_MS;
  lowReads = highReads = 0;
}

// Call often. Returns true once the switch has been held (no release of HOLD_RELEASE_MS) for HOLD_MS.
// Once released, the hold is over for good.
static bool holdComplete() {
  if (!holding) return false;
  uint32_t now = millis();
  if (switchRaw()) {
    lastLow = now;
    ++lowReads;
  } else {
    ++highReads;
  }
  if (int32_t(now - nextHoldLog) >= 0) {
    nextHoldLog += HOLD_LOG_MS;
    logf("Hold at %lu ms: %lu pressed / %lu released reads, last pressed %lu ms ago\n",
         (unsigned long)(now - holdStart), (unsigned long)lowReads, (unsigned long)highReads,
         (unsigned long)(now - lastLow));
    lowReads = highReads = 0;
  }
  if (now - lastLow >= HOLD_RELEASE_MS) {
    logf("Released at %lu ms\n", (unsigned long)(lastLow - holdStart));
    holding = false;
    return false;
  }
  return now - holdStart >= HOLD_MS;
}

// Bluetooth on until a clip has been received (then it disconnects and the session ends) or nothing has
// been connected for BLE_WAIT_S. It beeps every BLE_BEEP_MS only while
// it is actually advertising: not if Bluetooth failed to start, and not while connected, so the amp is
// off during a transfer; beeping resumes if the page disconnects and it advertises again. The amp stays
// on through each run of beeps (not switched per beep, so none is cut short by its start-up).
static void bleSession() {
  logf("Long press: Bluetooth on\n");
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

// What happens on a press: play the clip (or three quick beeps if there is none) while timing the press.
// A long press stops the clip and runs a Bluetooth session. Then wait for the switch to be released.
// The wake itself counts as the press: a quick tap may already be over by the time this runs.
static void onPress() {
  ledSet(true);
  logf("Press: switch reads %s\n", switchRaw() ? "pressed" : "released");
  holdBegin();
  if (!playClip(holdComplete)) noClipSignal();
  // The clip may have finished before HOLD_MS: keep timing until the switch is released or the hold completes.
  while (holding && !holdComplete()) {
    feedLoopWDT();
    delay(10);
  }
  if (holding) {
    bleSession();
    readyBeep();
  }
  waitForRelease();
}

static void watchdogStart() {
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WATCHDOG_S * 1000;
  cfg.idle_core_mask = 1 << 0;  // the C6 has one core
  cfg.trigger_panic = true;     // restart rather than just log
  esp_err_t err = esp_task_wdt_reconfigure(&cfg);
  if (err != ESP_OK) logf("Watchdog: %s\n", esp_err_to_name(err));
  enableLoopWDT();
}

// Power-on, reset or restart: one long beep, so the power switch has an audible answer. The touch
// version's 5 s countdown and idle reading aren't needed with a switch.
static void coldStart() {
  readyBeep();
  waitForRelease();
}

void setup() {
  gpio_set_level(AMP_SD_PIN, !AMP_ON_LEVEL);  // amp off; set before enabling the output: no glitch
  gpio_set_direction(AMP_SD_PIN, GPIO_MODE_OUTPUT);
  ledSet(true);  // LED on while starting
  gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);
  switchInit();
#if ANTENNA_EXTERNAL
  gpio_set_level(GPIO_NUM_14, 1);  // variant.cpp set it LOW (ceramic antenna) in initVariant()
#endif

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never block on serial output when no USB host is reading
  LOG_SERIAL.begin(115200);
  watchdogStart();

#if USE_DEEP_SLEEP
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  logf("Boot %lu, wake cause %d, reset reason %d\n", (unsigned long)++bootCount, int(cause),
       int(esp_reset_reason()));
  if (cause == ESP_SLEEP_WAKEUP_GPIO || cause == ESP_SLEEP_WAKEUP_EXT1) {
    if (cause == ESP_SLEEP_WAKEUP_GPIO)
      logf("GPIO wake, mask 0x%llx\n", (unsigned long long)esp_sleep_get_gpio_wakeup_status());
    else
      logf("EXT1 wake, mask 0x%llx\n", (unsigned long long)esp_sleep_get_ext1_wakeup_status());
    onPress();
  } else if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    // Only used while the switch was closed at sleep: sleepForever() checks it again.
    logf("Stuck-switch check\n");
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

// Awake mode only (USE_DEEP_SLEEP 0): stands in for deep sleep and the wake-ups. A press counts only once
// the switch has been seen released, as sleepForever() won't arm the switch wake while it's closed.
void loop() {
  static bool asleep = false;
  static bool armed = false;

  if (!asleep) {
    audioStop();
    logBeforeSleep();
    asleep = true;
    ledSet(false);  // LED off, as in sleep
  }

  delay(10);
  bool pressed = switchPressed();
  if (!pressed) {
    armed = true;
  } else if (armed) {
    armed = false;
    logf("Press (awake mode)\n");
    onPress();
    asleep = false;
  }
}
