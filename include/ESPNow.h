#pragma once
#include <Arduino.h>
enum RadioMode : uint8_t { MODE_STANDARD=0, MODE_LR250=1 };
enum MessageType : uint8_t { MSG_PING=1, MSG_PONG=2 };
struct __attribute__((packed)) RadioMessage { uint8_t type; uint32_t number; uint8_t mode; };
static_assert(sizeof(RadioMessage)==6,"RadioMessage size");
struct RadioStatus {
 bool initialized, connected; RadioMode mode;
 uint32_t receivedPings,sentPongs,sendErrors,modeChanges,lastPingNumber,lastPingTime;
};
bool initESPNow(); void updateESPNow(); RadioStatus getRadioStatus();
RadioMode getRadioMode(); const char* getRadioModeName();
void resetRadioStatistics(); void printRadioInformation();
