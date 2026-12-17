#pragma once
#include <Arduino.h>

#define PROJECT_VERSION "V0.9.7b"

// Bewaehrte Pan/Tilt-Konfiguration (MCPWM).
#define SERVO_PAN_PIN 41
#define SERVO_TILT_PIN 2
#define SERVO_FREQUENCY 50
#define SERVO_MIN_US 700
#define SERVO_MAX_US 2300
#define SERVO_MIN_ANGLE 0
#define SERVO_MAX_ANGLE 180
#define SERVO_START_ANGLE 90
#define PAN_START_ANGLE 90
#define TILT_START_ANGLE 180
#define SERVO_CENTER_ANGLE 90
#define SERVO_PARK_SETTLE_MS 500
#define SERVO_LINK_TIMEOUT_MS 4000
#define PAN_MIN_ANGLE 0
#define PAN_MAX_ANGLE 180
#define TILT_MIN_ANGLE 0
#define TILT_MAX_ANGLE 180
#define SERVO_STEP_DEGREES 2
#define SERVO_STEP_DELAY_MS 40
#define SERVO_COMMAND_STEP 10

#define WIFI_CHANNEL 6
#define CONNECTION_TIMEOUT_MS 7000
#define ESP_NOW_QUEUE_LENGTH 10
static constexpr uint8_t CONTROLLER_MAC[6]={0x14,0xC1,0x9F,0xD2,0x11,0xE8};
static constexpr uint8_t FREENOVE_MAC[6]={0xE0,0x72,0xA1,0xF3,0x74,0x08};

// Originales Freenove-Profil ESP32S3_EYE.
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 15
#define CAM_PIN_SIOD 4
#define CAM_PIN_SIOC 5
#define CAM_PIN_D0 11
#define CAM_PIN_D1 9
#define CAM_PIN_D2 8
#define CAM_PIN_D3 10
#define CAM_PIN_D4 12
#define CAM_PIN_D5 18
#define CAM_PIN_D6 17
#define CAM_PIN_D7 16
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF 7
#define CAM_PIN_PCLK 13
#define CAM_XCLK_HZ 10000000
#define CAM_JPEG_QUALITY 15
