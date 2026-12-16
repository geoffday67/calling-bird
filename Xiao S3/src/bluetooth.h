// Bluetooth (BLE) link to docs/index.html: advertising, receiving clips, and making sure the bird
// can always be connected to again.
#pragma once

#include <stdint.h>

void bleStart();
void bleStop();       // before deep sleep
void bleTask();       // call often from loop()
bool bleConnected();
bool bleBusy();       // a clip is being received: keep loop() free for bleTask()

// Provided by main.cpp.
constexpr const char* CLIP_PATH = "/clip.wav";
void logf(const char* fmt, ...);
bool mountFs();
bool clipValid(const char* path);  // a WAV file the player accepts
