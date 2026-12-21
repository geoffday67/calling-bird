// Bluetooth (BLE) link to docs/index.html: advertising, receiving clips, and making sure the bird
// can always be connected to again.
#pragma once

#include <stdint.h>

void bleStart();      // first call initialises the stack; later calls just start advertising again
void bleStop();       // stop advertising and drop any connection; the stack stays initialised
void bleShutdown();   // before deep sleep: bleStop() and deinitialise the stack
void bleTask();       // call often while Bluetooth is on
bool bleConnected();
bool bleAdvertising();  // on, advertising and not connected: can be found and connected to now
bool bleClipReceived();  // true once after a clip has been received and saved
bool bleBusy();       // a clip is being received: keep loop() free for bleTask()

// Provided by main.cpp.
constexpr const char* CLIP_PATH = "/clip.wav";
void logf(const char* fmt, ...);
bool mountFs();
bool clipValid(const char* path);  // a WAV file the player accepts
