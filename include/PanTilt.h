#pragma once

#include <Arduino.h>

struct PanTiltStatus
{
    bool initialized;
    bool enabled;
    bool moving;

    int pan;
    int tilt;

    int targetPan;
    int targetTilt;
};

// ====================================
// Initialisierung
// ====================================

bool initPanTilt();

void updatePanTilt();

// ====================================
// PWM Steuerung
// ====================================

bool enablePanTilt();

void disablePanTilt();

// ====================================
// Bewegungssteuerung
// ====================================

void setPanAngle(int angle);

void setTiltAngle(int angle);

void setPanTilt(int pan, int tilt);

void movePan(int delta);

void moveTilt(int delta);

void centerPanTilt();

void stopPanTilt();

// ====================================
// Status
// ====================================

PanTiltStatus getPanTiltStatus();