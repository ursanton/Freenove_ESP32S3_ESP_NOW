#pragma once

#include <Arduino.h>

// ====================================
// Funkmodi
// ====================================

enum RadioMode : uint8_t
{
    MODE_STANDARD = 0,
    MODE_LR250 = 1
};

// ====================================
// Nachrichtenformat
// ====================================

enum MessageType : uint8_t
{
    MSG_PING = 1,
    MSG_PONG = 2
};

struct __attribute__((packed)) RadioMessage
{
    uint8_t type;
    uint32_t number;
    uint8_t mode;
};

static_assert(
    sizeof(RadioMessage) == 6,
    "RadioMessage muss 6 Bytes haben"
);

// ====================================
// Funkstatus
// ====================================

struct RadioStatus
{
    bool initialized;
    bool connected;

    RadioMode mode;

    uint32_t receivedPings;
    uint32_t sentPongs;
    uint32_t sendErrors;
    uint32_t modeChanges;

    uint32_t lastPingNumber;
    uint32_t lastPingTime;
};

// ====================================
// Funktionen
// ====================================

bool initESPNow();

void updateESPNow();

RadioStatus getRadioStatus();

RadioMode getRadioMode();

const char* getRadioModeName();

void resetRadioStatistics();

void printRadioInformation();