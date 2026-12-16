#pragma once

// ====================================
// Projektversion
// ====================================

#define PROJECT_VERSION "V0.9.4a3"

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
// Funkparameter
// ====================================

#define WIFI_CHANNEL 6

#define CONNECTION_TIMEOUT_MS 7000

#define ESP_NOW_QUEUE_LENGTH 10

// ====================================
// MAC-Adressen
// ====================================

static constexpr uint8_t CONTROLLER_MAC[6] =
{
    0x14, 0xC1, 0x9F,
    0xD2, 0x11, 0xE8
};

static constexpr uint8_t FREENOVE_MAC[6] =
{
    0xE0, 0x72, 0xA1,
    0xF3, 0x74, 0x08
};