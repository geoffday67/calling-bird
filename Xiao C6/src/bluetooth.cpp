// Receiving a clip
//   The page writes START (length and CRC-32 of the file) to the control characteristic. The bird opens
//   a temporary file and notifies READY with the chunk size and window. The page then sends the file on
//   the data characteristic (write without response), never having more than the window unacknowledged;
//   the bird notifies PROGRESS as it stores the data. At the end the stored file is checked (CRC-32 and
//   WAV format) and renamed over the old clip, so any failure before that leaves the old clip in place.
//   BLE callbacks run on the BLE stack's own task and only queue data; loop() does the flash writes.
//
// Staying connectable (nobody can press reset once the bird is closed)
//   - Advertising restarts after a disconnection, and is checked every second.
//   - A connection with no transfer for LINK_IDLE_MS is closed, so a forgotten page can't block others.
//   - If the bird can be neither connected to nor seen for UNREACHABLE_MS, it restarts.
//   - A transfer that stalls for STALL_MS is abandoned.
//   Crashes restart the chip by themselves; main.cpp adds a watchdog for hangs.

#include "bluetooth.h"

#include <Arduino.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <LittleFS.h>

#include "esp_rom_crc.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"

// The UUIDs, message types and START layout must match docs/index.html (shared with ../Xiao S3).
constexpr const char* BLE_NAME = "Calling bird";
constexpr const char* SERVICE_UUID = "0dd0f64f-a1b7-4851-bfb7-364003accf57";
constexpr const char* BUILD_UUID = "0dd0f640-a1b7-4851-bfb7-364003accf57";    // read: build date and time
constexpr const char* CONTROL_UUID = "0dd0f641-a1b7-4851-bfb7-364003accf57";  // write: START
constexpr const char* DATA_UUID = "0dd0f642-a1b7-4851-bfb7-364003accf57";     // write without response
constexpr const char* STATUS_UUID = "0dd0f643-a1b7-4851-bfb7-364003accf57";   // notify: message below

constexpr uint8_t CMD_START = 1;  // u8 command, u32 file length, u32 CRC-32 (little-endian)

constexpr uint8_t MSG_READY = 0;     // u8 type, u16 chunk size, u16 window
constexpr uint8_t MSG_PROGRESS = 1;  // u8 type, u32 bytes stored
constexpr uint8_t MSG_DONE = 2;      // u8 type
constexpr uint8_t MSG_ERROR = 3;     // u8 type, text

constexpr const char* TEMP_PATH = "/clip.tmp";
// The old and new clips are both stored during a transfer, so a clip can use just under half of the
// partition (1.875 MiB with no_ota.csv on the C6; kept at the S3's limit). 700,000 bytes is 21.8 s.
constexpr uint32_t MAX_CLIP_BYTES = 700000;
constexpr size_t FS_MARGIN_BYTES = 32768;

constexpr uint16_t WINDOW_BYTES = 8192;
constexpr uint32_t PROGRESS_BYTES = 2048;      // must be well under the window
constexpr size_t RX_BUFFER_BYTES = 2 * WINDOW_BYTES;

constexpr uint32_t STALL_MS = 10 * 1000;
constexpr uint32_t LINK_IDLE_MS = 10 * 60 * 1000;
constexpr uint32_t UNREACHABLE_MS = 60 * 1000;

struct StartRequest {
  uint32_t bytes;
  uint32_t crc;
};

static bool initialized = false;       // stack and GATT server set up
static volatile bool running = false;  // advertising or connected: between bleStart() and bleStop()
static volatile bool linkUp = false;
static volatile bool overflow = false;
static bool clipReceived = false;  // a clip was saved; read and cleared by bleClipReceived()
static volatile uint32_t lastActivity = 0;  // connection made or clip data stored
static uint32_t lastReachable = 0;

static BLECharacteristic* statusChr = nullptr;
static QueueHandle_t startQueue = nullptr;     // START requests, BLE task -> loop()
static StreamBufferHandle_t rxBuffer = nullptr;  // clip data, BLE task -> loop()

static bool receiving = false;
static File tempFile;
static StartRequest request;
static uint32_t stored;
static uint32_t reported;

// ---- Callbacks: on the BLE stack's task, so quick and no flash access ----

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    lastActivity = millis();
    linkUp = true;
    logf("BLE connected\n");
  }
  void onDisconnect(BLEServer*) override {
    linkUp = false;
    if (!running) return;
    logf("BLE disconnected, advertising again\n");
    BLEDevice::startAdvertising();  // advertising stops on connection and the library doesn't restart it
  }
};

static uint32_t le32(const uint8_t* b) { return b[0] | b[1] << 8 | b[2] << 16 | uint32_t(b[3]) << 24; }

class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* chr) override {
    const uint8_t* d = chr->getData();
    if (chr->getLength() != 9 || d[0] != CMD_START) return;
    StartRequest r = {le32(d + 1), le32(d + 5)};
    xQueueOverwrite(startQueue, &r);
  }
};

class DataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* chr) override {
    size_t len = chr->getLength();
    if (xStreamBufferSend(rxBuffer, chr->getData(), len, 0) != len) overflow = true;
  }
};

// ---- Messages to the page ----

static void notify(const uint8_t* data, size_t len) {
  statusChr->setValue(data, len);
  statusChr->notify();
}

static void notifyReady() {
  // Web Bluetooth allows at most 512 bytes per write, and a write without response must fit in one
  // packet: the negotiated MTU less 3 bytes.
  BLEServer* server = BLEDevice::getServer();
  int chunk = constrain(int(server->getPeerMTU(server->getConnId())) - 3, 20, 512);
  uint8_t msg[] = {MSG_READY, uint8_t(chunk), uint8_t(chunk >> 8), uint8_t(WINDOW_BYTES & 0xff),
                   uint8_t(WINDOW_BYTES >> 8)};
  notify(msg, sizeof(msg));
  logf("Receiving clip: %lu bytes, %d per packet\n", (unsigned long)request.bytes, chunk);
}

static void notifyProgress() {
  uint8_t msg[] = {MSG_PROGRESS, uint8_t(stored), uint8_t(stored >> 8), uint8_t(stored >> 16),
                   uint8_t(stored >> 24)};
  notify(msg, sizeof(msg));
  reported = stored;
}

// ---- Receiving a clip: in loop() ----

static void endTransfer() {
  receiving = false;
  if (tempFile) tempFile.close();
  if (LittleFS.exists(TEMP_PATH)) LittleFS.remove(TEMP_PATH);
}

static void failTransfer(const char* why) {
  logf("Clip not received: %s\n", why);
  endTransfer();
  uint8_t msg[128] = {MSG_ERROR};
  size_t len = strnlen(why, sizeof(msg) - 1);
  memcpy(msg + 1, why, len);
  notify(msg, 1 + len);
}

static void beginTransfer() {
  if (receiving) endTransfer();  // the page gave up on the last one and started again
  if (request.bytes > MAX_CLIP_BYTES) return failTransfer("the clip is too long. The limit is 21.8 seconds.");
  if (!mountFs()) return failTransfer("the bird's storage isn't working.");
  if (LittleFS.exists(TEMP_PATH)) LittleFS.remove(TEMP_PATH);  // left by a restart during a transfer

  // Only a clip over MAX_CLIP_BYTES put there with uploadfs can leave too little room. Keeping it
  // would mean no new clip could ever be sent, so it goes.
  if (LittleFS.totalBytes() - LittleFS.usedBytes() < request.bytes + FS_MARGIN_BYTES) {
    logf("Removing %s to make room\n", CLIP_PATH);
    LittleFS.remove(CLIP_PATH);
  }
  tempFile = LittleFS.open(TEMP_PATH, "w");
  if (!tempFile) return failTransfer("the bird couldn't create a file.");

  // Nothing is being sent now: the page waits for READY.
  xStreamBufferReset(rxBuffer);
  overflow = false;
  stored = reported = 0;
  lastActivity = millis();
  receiving = true;
  notifyReady();
}

// CRC-32 of the file as stored, so that flash errors are caught as well as radio ones.
static uint32_t fileCrc(const char* path) {
  static uint8_t buf[1024];
  uint32_t crc = 0;
  File f = LittleFS.open(path, "r");
  while (size_t n = f ? f.read(buf, sizeof(buf)) : 0) crc = esp_rom_crc32_le(crc, buf, n);
  if (f) f.close();
  return crc;
}

static void finishTransfer() {
  tempFile.close();
  if (fileCrc(TEMP_PATH) != request.crc) return failTransfer("the data was corrupted. Try again.");
  if (!clipValid(TEMP_PATH)) return failTransfer("the bird can't play this file.");
  // LittleFS replaces the old file in one step, so a power cut leaves one clip or the other.
  if (!LittleFS.rename(TEMP_PATH, CLIP_PATH)) return failTransfer("the bird couldn't save the clip.");
  receiving = false;
  uint8_t msg[] = {MSG_DONE};
  notify(msg, sizeof(msg));
  clipReceived = true;
  logf("Clip received: %lu bytes\n", (unsigned long)stored);
}

static void receive() {
  static uint8_t buf[4096];
  if (!linkUp) {
    logf("Clip not received: link lost\n");
    return endTransfer();
  }
  if (overflow) return failTransfer("data arrived too fast. Try again.");
  size_t n = xStreamBufferReceive(rxBuffer, buf, sizeof(buf), 0);
  if (!n) {
    if (millis() - lastActivity > STALL_MS) failTransfer("the data stopped arriving. Try again.");
    return;
  }
  if (stored + n > request.bytes) return failTransfer("too much data arrived. Try again.");
  if (tempFile.write(buf, n) != n) return failTransfer("the bird's storage is full or not working.");
  stored += n;
  lastActivity = millis();
  if (stored == request.bytes) finishTransfer();
  else if (stored - reported >= PROGRESS_BYTES) notifyProgress();
}

// ---- Staying connectable ----

static void restart(const char* why) {
  logf("Restarting: %s\n", why);
  delay(100);  // let the log go out
  ESP.restart();
}

static void superviseLink() {
  if (!running) return;
  static uint32_t lastCheck = 0;
  uint32_t now = millis();
  if (now - lastCheck < 1000) return;
  lastCheck = now;

  if (linkUp) {
    lastReachable = now;
    uint32_t idle = millis() - lastActivity;
    if (idle > LINK_IDLE_MS + 10000) restart("the BLE link won't close");
    if (idle > LINK_IDLE_MS) {
      logf("Closing idle BLE link\n");
      BLEDevice::getServer()->disconnect(BLEDevice::getServer()->getConnId());
    }
  } else if (running && BLEDevice::getAdvertising()->isAdvertising()) {
    lastReachable = now;
  } else {
    if (now - lastReachable > UNREACHABLE_MS) restart("not advertising");
    if (running) BLEDevice::startAdvertising();
  }
}

// ---- Interface ----

void bleStart() {
  static ServerCallbacks serverCallbacks;
  static ControlCallbacks controlCallbacks;
  static DataCallbacks dataCallbacks;

  if (running) return;
  lastReachable = millis();
  if (!initialized) {
    if (!startQueue) startQueue = xQueueCreate(1, sizeof(StartRequest));
    if (!rxBuffer) rxBuffer = xStreamBufferCreate(RX_BUFFER_BYTES, 1);
    if (!startQueue || !rxBuffer || !BLEDevice::init(BLE_NAME)) {
      logf("BLE init FAILED\n");
      return;
    }
    BLEDevice::setMTU(517);  // the most BLE allows; the page's device decides what is used

    BLEServer* server = BLEDevice::createServer();
    server->setCallbacks(&serverCallbacks);
    BLEService* service = server->createService(SERVICE_UUID);
    service->createCharacteristic(BUILD_UUID, BLECharacteristic::PROPERTY_READ)
        ->setValue(__DATE__ " " __TIME__);
    service->createCharacteristic(CONTROL_UUID, BLECharacteristic::PROPERTY_WRITE)
        ->setCallbacks(&controlCallbacks);
    service->createCharacteristic(DATA_UUID, BLECharacteristic::PROPERTY_WRITE_NR)
        ->setCallbacks(&dataCallbacks);
    statusChr = service->createCharacteristic(STATUS_UUID, BLECharacteristic::PROPERTY_NOTIFY);
    service->start();

    // The service UUID goes in the advertisement; the name doesn't fit beside it, so the library
    // puts it in the scan response.
    BLEDevice::getAdvertising()->addServiceUUID(SERVICE_UUID);
    initialized = true;
  }
  running = true;
  BLEDevice::startAdvertising();
  logf("BLE advertising as \"%s\", address %s\n", BLE_NAME, BLEDevice::getAddress().toString().c_str());
}

void bleStop() {
  if (!running) return;
  running = false;  // first, so onDisconnect() doesn't start advertising again
  if (receiving) endTransfer();
  BLEDevice::getAdvertising()->stop();
  if (linkUp) BLEDevice::getServer()->disconnect(BLEDevice::getServer()->getConnId());
}

void bleShutdown() {
  bleStop();
  if (!initialized) return;
  BLEDevice::deinit(false);
  initialized = false;
}

void bleTask() {
  if (running && xQueueReceive(startQueue, &request, 0)) beginTransfer();
  if (receiving) receive();
  superviseLink();
}

bool bleConnected() { return linkUp; }
bool bleAdvertising() { return running && !linkUp && BLEDevice::getAdvertising()->isAdvertising(); }
bool bleBusy() { return receiving; }
bool bleClipReceived() {
  bool r = clipReceived;
  clipReceived = false;
  return r;
}
