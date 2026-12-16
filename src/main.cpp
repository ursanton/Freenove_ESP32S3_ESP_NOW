#include <Arduino.h>

#include "Config.h"
#include "PanTilt.h"
#include "ESPNow.h"

// ====================================
// Bedienungshinweise
// ====================================

static void printHelp()
{
    Serial.println();
    Serial.println("========================");
    Serial.println("FREENOVE LAB BEDIENUNG");
    Serial.println("========================");

    Serial.println();
    Serial.println("SERVOSTEUERUNG");

    Serial.println("E = Servo PWM EIN");
    Serial.println("X = Servo PWM AUS");

    Serial.println("A = PAN links");
    Serial.println("D = PAN rechts");

    Serial.println("W = TILT oben");
    Serial.println("S = TILT unten");

    Serial.println("C = CENTER");
    Serial.println("B = STOP");

    Serial.println();
    Serial.println("FUNKSTEUERUNG");

    Serial.println("F = Funkinformationen");
    Serial.println("R = Funkstatistik RESET");

    Serial.println();
    Serial.println("SYSTEM");

    Serial.println("I = Gesamtinformation");
    Serial.println("H = HILFE");

    Serial.println("========================");
    Serial.println();
}

// ====================================
// Servo Informationen
// ====================================

static void printServoInformation()
{
    PanTiltStatus s =
        getPanTiltStatus();

    Serial.println();
    Serial.println("========================");
    Serial.println("PAN TILT INFORMATION");
    Serial.println("========================");

    Serial.printf(
        "Initialisiert: %s\n",
        s.initialized ? "JA" : "NEIN"
    );

    Serial.printf(
        "Servo PWM: %s\n",
        s.enabled ? "EIN" : "AUS"
    );

    Serial.printf(
        "PAN Sollwert: %d Grad\n",
        s.pan
    );

    Serial.printf(
        "PAN Ziel: %d Grad\n",
        s.targetPan
    );

    Serial.printf(
        "TILT Sollwert: %d Grad\n",
        s.tilt
    );

    Serial.printf(
        "TILT Ziel: %d Grad\n",
        s.targetTilt
    );

    Serial.printf(
        "Bewegung: %s\n",
        s.moving ? "JA" : "NEIN"
    );

    Serial.println("========================");
}

// ====================================
// Gesamtinformationen
// ====================================

static void printInformation()
{
    Serial.println();
    Serial.println("========================");
    Serial.println("FREENOVE SYSTEM");
    Serial.println("========================");

    Serial.printf(
        "Version: %s\n",
        PROJECT_VERSION
    );

    Serial.printf(
        "CPU: %lu MHz\n",
        (unsigned long)
            ESP.getCpuFreqMHz()
    );

    Serial.printf(
        "Flash: %lu Bytes\n",
        (unsigned long)
            ESP.getFlashChipSize()
    );

    Serial.printf(
        "Freier Heap: %lu Bytes\n",
        (unsigned long)
            ESP.getFreeHeap()
    );

    Serial.printf(
        "PSRAM: %lu Bytes\n",
        (unsigned long)
            ESP.getPsramSize()
    );

    Serial.println("========================");

    printServoInformation();

    printRadioInformation();
}

// ====================================
// Serielle Bedienung
// ====================================

static void processSerial()
{
    while (Serial.available())
    {
        char command = Serial.read();

        if (
            command >= 'a' &&
            command <= 'z'
        )
        {
            command =
                command - 'a' + 'A';
        }

        switch (command)
        {
            // ------------------------
            // Servo PWM
            // ------------------------

            case 'E':

                if (!enablePanTilt())
                {
                    Serial.println(
                        "PWM FEHLER"
                    );
                }

                break;

            case 'X':

                disablePanTilt();
                break;

            // ------------------------
            // PAN
            // ------------------------

            case 'A':

                movePan(
                    -SERVO_COMMAND_STEP
                );

                break;

            case 'D':

                movePan(
                    SERVO_COMMAND_STEP
                );

                break;

            // ------------------------
            // TILT
            // ------------------------

            case 'W':

                moveTilt(
                    SERVO_COMMAND_STEP
                );

                break;

            case 'S':

                moveTilt(
                    -SERVO_COMMAND_STEP
                );

                break;

            // ------------------------
            // CENTER
            // ------------------------

            case 'C':

                centerPanTilt();
                break;

            // ------------------------
            // STOP
            // ------------------------

            case 'B':

                stopPanTilt();

                Serial.println("STOP");

                break;

            // ------------------------
            // Funkinformationen
            // ------------------------

            case 'F':

                printRadioInformation();
                break;

            // ------------------------
            // Funkstatistik RESET
            // ------------------------

            case 'R':

                resetRadioStatistics();
                break;

            // ------------------------
            // Systeminformationen
            // ------------------------

            case 'I':

                printInformation();
                break;

            // ------------------------
            // HILFE
            // ------------------------

            case 'H':

                printHelp();
                break;

            default:

                break;
        }
    }
}

// ====================================
// Initialisierung
// ====================================

void setup()
{
    Serial.begin(115200);

    delay(2000);

    Serial.println();
    Serial.println("========================");
    Serial.println("FREENOVE ESP32-S3");

    Serial.printf(
        "LAB %s\n",
        PROJECT_VERSION
    );

    Serial.println("========================");

    // Servosteuerung

    if (!initPanTilt())
    {
        Serial.println(
            "PanTilt Initialisierung FEHLER"
        );
    }

    // Funkkommunikation

    if (!initESPNow())
    {
        Serial.println(
            "ESP-NOW Initialisierung FEHLER"
        );
    }

    printHelp();

    printInformation();
}

// ====================================
// Hauptschleife
// ====================================

void loop()
{
    // Funkkommunikation

    updateESPNow();

    // Lokale Bedienung

    processSerial();

    // Nicht blockierende Servobewegung

    updatePanTilt();

    delay(5);
}