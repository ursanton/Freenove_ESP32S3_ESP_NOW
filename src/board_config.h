#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/*
  Zentrale Projekt-Konfiguration
  ------------------------------
  Diese Datei enthaelt die Werte, die man am haeufigsten anpassen muss:
  Kamera-Modell, SD-Karten-Pins, Foto-/Stream-Qualitaet, WLAN-Fallback und
  Servo-Grenzen.

  Wichtig: UXGA-Fotos (1600x1200) benoetigen PSRAM. Das Freenove ESP32-S3
  WROOM N8R8 Board hat PSRAM, deshalb kann die Kamera kurze Zeit in den
  hochaufloesenden Foto-Modus wechseln. Der Live-Stream bleibt absichtlich
  kleiner, damit die Webseite fluessiger reagiert.
*/

// Aktives Kamera-Pinprofil. Fuer dieses Projekt wird das ESP32S3_EYE Profil
// verwendet, weil die Pinbelegung in camera_pins.h zu diesem Board passt.
//#define CAMERA_MODEL_WROVER_KIT // Has PSRAM
//#define CAMERA_MODEL_ESP_EYE  // Has PSRAM
#define CAMERA_MODEL_ESP32S3_EYE // Has PSRAM
//#define CAMERA_MODEL_M5STACK_PSRAM // Has PSRAM
//#define CAMERA_MODEL_M5STACK_V2_PSRAM // M5Camera version B Has PSRAM
//#define CAMERA_MODEL_M5STACK_WIDE // Has PSRAM
//#define CAMERA_MODEL_M5STACK_ESP32CAM // No PSRAM
//#define CAMERA_MODEL_M5STACK_UNITCAM // No PSRAM
//#define CAMERA_MODEL_M5STACK_CAMS3_UNIT  // Has PSRAM
//#define CAMERA_MODEL_AI_THINKER // Has PSRAM
//#define CAMERA_MODEL_TTGO_T_JOURNAL // No PSRAM
//#define CAMERA_MODEL_XIAO_ESP32S3 // Has PSRAM
// ** Espressif Internal Boards **
//#define CAMERA_MODEL_ESP32_CAM_BOARD
//#define CAMERA_MODEL_ESP32S2_CAM_BOARD
//#define CAMERA_MODEL_ESP32S3_CAM_LCD
//#define CAMERA_MODEL_DFRobot_FireBeetle2_ESP32S3 // Has PSRAM
//#define CAMERA_MODEL_DFRobot_Romeo_ESP32S3 // Has PSRAM

// SD-Karte
// Die SD_MMC-Schnittstelle laeuft hier im 1-Bit-Modus. Das braucht nur D0,
// CMD und CLK und ist fuer die verwendete Verdrahtung stabiler als 4-Bit.
// FORMAT_IF_MOUNT_FAILED=true formatiert eine nicht lesbare Karte automatisch.
// Falls wichtige Daten auf der Karte sind, diesen Wert vor Experimenten auf
// false setzen.
#define SD_CARD_MOUNT_POINT "/sdcard"
#define SD_CARD_1BIT_MODE true
#define SD_CARD_FORMAT_IF_MOUNT_FAILED true
#define SD_CARD_MAX_OPEN_FILES 5
#define SD_MMC_CLK 39
#define SD_MMC_CMD 38
#define SD_MMC_D0 40

// Kameraqualitaet
// STREAM_* gilt fuer das Livebild/MJPEG. VGA und Qualitaet 15 sind ein guter
// Kompromiss aus Geschwindigkeit, WLAN-Last und Stabilitaet.
// STILL_SAVE_* gilt nur beim Speichern eines Einzelbilds. Dafuer wird die
// Kamera kurz auf UXGA und bessere JPEG-Qualitaet umgestellt und danach wieder
// fuer den Stream zurueckgesetzt.
#define STREAM_FRAME_SIZE FRAMESIZE_VGA
#define STREAM_JPEG_QUALITY 15
#define STILL_SAVE_FRAME_SIZE FRAMESIZE_UXGA
#define STILL_SAVE_QUALITY 10
#define STILL_SAVE_SETTLE_MS 600
#define STILL_SAVE_DISCARD_FRAMES 5
#define BEST_PHOTO_SETTLE_MS 1800
#define BEST_PHOTO_DISCARD_FRAMES 10

// WLAN
// Zuerst versucht das Board, sich mit WIFI_SSID/WIFI_PASSWORD aus
// wifi_secrets.h zu verbinden. Wenn das nicht klappt, startet es einen eigenen
// Access Point. So bleibt die Weboberflaeche auch ohne Heimnetz erreichbar.
#define WIFI_CONNECT_TIMEOUT_MS 15000
#define WIFI_AP_SSID "ESP32S3-CAM"
#define WIFI_AP_PASSWORD "12345678"
#define TIME_ZONE_INFO "CET-1CEST,M3.5.0,M10.5.0/3"
#define NTP_SERVER_1 "pool.ntp.org"
#define NTP_SERVER_2 "time.nist.gov"

// Pan/Tilt-Servos
// Die Servos muessen extern versorgt werden. GND der externen Versorgung muss
// mit GND des ESP32 verbunden sein, sonst haben die PWM-Signale keinen
// gemeinsamen Bezug.
// Die Winkelgrenzen sind logische Sollwerte fuer die Weboberflaeche. Die
// Umrechnung in PWM-Pulsbreite geschieht in app_httpd.cpp.
#define PAN_TILT_ENABLED true
#define SERVO_PAN_PIN 41
#define SERVO_TILT_PIN 2
#define SERVO_MIN_ANGLE 0
#define SERVO_MAX_ANGLE 180
#define SERVO_PAN_MIN_ANGLE 0
#define SERVO_PAN_MAX_ANGLE 180
#define SERVO_TILT_MIN_ANGLE 0
#define SERVO_TILT_MAX_ANGLE 180
#define SERVO_MIN_US 700
#define SERVO_MAX_US 2300
#define SERVO_START_ANGLE 90
#define SERVO_BOOT_TEST false
#define SERVO_STEP_DEGREES 2
#define SERVO_STEP_DELAY_MS 40
#define SERVO_MIN_STEP_DELAY_MS 5
#define SERVO_MAX_STEP_DELAY_MS 250
#define SERVO_DEADBAND_DEGREES 1
// Set >0 to switch off the servo PWM shortly after each movement. This prevents
// analog SG90/MG995 servos from hunting around the target angle.
#define SERVO_RELEASE_AFTER_MOVE_MS 0
#include "camera_pins.h"

#endif  // BOARD_CONFIG_H
