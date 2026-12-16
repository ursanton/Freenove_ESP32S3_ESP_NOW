#pragma once

// ====================================
// Projektversion
// ====================================

#define PROJECT_VERSION "V0.9.4a2"

// ====================================
// Servo-Anschluesse
// ====================================

#define SERVO_PAN_PIN 41
#define SERVO_TILT_PIN 2

// ====================================
// PWM Parameter
// ====================================

#define SERVO_FREQUENCY 50

#define SERVO_MIN_US 700
#define SERVO_MAX_US 2300

// ====================================
// Winkelbereich
// ====================================

#define SERVO_MIN_ANGLE 0
#define SERVO_MAX_ANGLE 180

#define SERVO_START_ANGLE 90

// Vorlaeufige mechanische Grenzen

#define PAN_MIN_ANGLE 60
#define PAN_MAX_ANGLE 120

#define TILT_MIN_ANGLE 60
#define TILT_MAX_ANGLE 120

// ====================================
// Bewegung
// ====================================

#define SERVO_STEP_DEGREES 2
#define SERVO_STEP_DELAY_MS 40

#define SERVO_COMMAND_STEP 10

// ====================================
// Funkparameter fuer spaeter
// ====================================

#define WIFI_CHANNEL 6