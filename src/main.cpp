#include <Arduino.h>
#include "Config.h"
#include "PanTilt.h"
#include "ESPNow.h"
#include "Camera.h"
#include "JpegTransfer.h"
#include "JpegProtocol.h"
static uint8_t localQuality=JpegWire::QUALITY_NORMAL;

static void printHelp() {
    Serial.println("\nSERIELLE BEDIENUNG");
    Serial.println("E = Servos EIN");
    Serial.println("X = Servos AUS");
    Serial.println("A/D = PAN links/rechts");
    Serial.println("W/S = TILT hoch/runter");
    Serial.println("C = Mitte");
    Serial.println("B = STOP");
    Serial.println("F = Funkinformationen");
    Serial.println("R = Funkstatistik RESET");
    Serial.println("G = VGA-Einzelbild lokal testen");
    Serial.println("Q = QVGA-Einzelbild lokal testen");
    Serial.println("1 = Q10 | 2 = Q15 | 3 = Q25 (lokal)");
    Serial.println("I = Systeminformationen");
    Serial.println("H = Hilfe");
}

static void printInformation() {
    Serial.printf("\nFREENOVE ESP32-S3 %s\n", PROJECT_VERSION);
    Serial.printf("CPU: %u MHz | Flash: %u Bytes\n", (unsigned)ESP.getCpuFreqMHz(), (unsigned)ESP.getFlashChipSize());
    Serial.printf("Freier Heap: %u Bytes | PSRAM gesamt: %u | frei: %u Bytes\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getPsramSize(), (unsigned)ESP.getFreePsram());
    PanTiltStatus s = getPanTiltStatus();
    Serial.printf("SERVOS: Init %s | PWM %s | Bewegung %s\n",
                  s.initialized ? "OK" : "NEIN", s.enabled ? "EIN" : "AUS", s.moving ? "JA" : "NEIN");
    Serial.printf("PAN: %d -> %d | TILT: %d -> %d Grad\n",
                  (int)s.pan, (int)s.targetPan, (int)s.tilt, (int)s.targetTilt);
    printRadioInformation();
    printCameraInformation();
}

static void processSerial() {
    // Begrenzen, damit auch bei vielen Terminalzeichen Funk/Servos weiterlaufen.
    for (int i = 0; i < 16 && Serial.available(); ++i) {
        char c = (char)Serial.read();
        if (c >= 'a' && c <= 'z') c -= ('a' - 'A');
        switch (c) {
            case 'E': Serial.println(enablePanTilt() ? "SERVOS EIN" : "SERVO FEHLER"); break;
            case 'X': disablePanTilt(); Serial.println("SERVOS AUS"); break;
            case 'A': movePan(-SERVO_COMMAND_STEP); break;
            case 'D': movePan(SERVO_COMMAND_STEP); break;
            case 'W': moveTilt(SERVO_COMMAND_STEP); break;
            case 'S': moveTilt(-SERVO_COMMAND_STEP); break;
            case 'C': centerPanTilt(); break;
            case 'B': stopPanTilt(); break;
            case 'F': printRadioInformation(); break;
            case 'R': resetRadioStatistics(); break;
            case 'G': requestCameraSnapshot(false,false,localQuality); break;
            case 'Q': requestCameraSnapshot(false,true,localQuality); break;
            case '1': localQuality=JpegWire::QUALITY_HIGH; Serial.println("Lokal Q10 HOCH"); break;
            case '2': localQuality=JpegWire::QUALITY_NORMAL; Serial.println("Lokal Q15 NORMAL"); break;
            case '3': localQuality=JpegWire::QUALITY_ECO; Serial.println("Lokal Q25 SPARSAM"); break;
            case 'I': printInformation(); break;
            case 'H': printHelp(); break;
            default: break;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.printf("\n==========================\nFREENOVE ESP32-S3 %s\n==========================\n", PROJECT_VERSION);
    Serial.println(initPanTilt() ? "PAN/TILT INIT OK" : "PAN/TILT INIT FEHLER");
    if (!initCamera()) Serial.println("Kameratest nicht verfuegbar. Funk und Servos bleiben aktiv.");
    Serial.println(initESPNow() ? "ESP-NOW INIT OK" : "ESP-NOW INIT FEHLER");
    printHelp();
    printInformation();
    Serial.println("SYSTEM BEREIT");
}

void loop() {
    updateESPNow();
    processSerial();
    updatePanTilt();
    updateCamera();
    serviceJpegTransfer(getRadioStatus().connected, getRadioMode());
    delay(5);
}
