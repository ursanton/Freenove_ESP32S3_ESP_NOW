#include <Arduino.h>

#include "Config.h"
#include "PanTilt.h"

// ====================================
// Bedienungshinweise
// ====================================

static void printHelp()
{
    Serial.println();
    Serial.println("========================");
    Serial.println("PAN TILT BEDIENUNG");
    Serial.println("========================");

    Serial.println("E = Servo PWM EIN");
    Serial.println("X = Servo PWM AUS");

    Serial.println("A = PAN links");
    Serial.println("D = PAN rechts");

    Serial.println("W = TILT oben");
    Serial.println("S = TILT unten");

    Serial.println("C = CENTER");
    Serial.println("B = STOP");

    Serial.println("I = INFORMATION");
    Serial.println("H = HILFE");

    Serial.println("========================");
    Serial.println();
}

// ====================================
// Systeminformationen
// ====================================

static void printInformation()
{
    PanTiltStatus s = getPanTiltStatus();

    Serial.println();
    Serial.println("========================");
    Serial.println("PAN TILT INFORMATION");
    Serial.println("========================");

    Serial.printf(
        "Version: %s\n",
        PROJECT_VERSION
    );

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

    Serial.printf(
        "Freier Heap: %lu Bytes\n",
        (unsigned long)ESP.getFreeHeap()
    );

    Serial.println("========================");
    Serial.println();
}

// ====================================
// Serielle Bedienung
// ====================================

static void processSerial()
{
    while (Serial.available())
    {
        char command = Serial.read();

        if (command >= 'a' && command <= 'z')
            command = command - 'a' + 'A';

        switch (command)
        {
            case 'E':

                if (!enablePanTilt())
                    Serial.println("PWM FEHLER");

                break;

            case 'X':

                disablePanTilt();
                break;

            case 'A':

                movePan(-SERVO_COMMAND_STEP);
                break;

            case 'D':

                movePan(SERVO_COMMAND_STEP);
                break;

            case 'W':

                moveTilt(SERVO_COMMAND_STEP);
                break;

            case 'S':

                moveTilt(-SERVO_COMMAND_STEP);
                break;

            case 'C':

                centerPanTilt();
                break;

            case 'B':

                stopPanTilt();
                Serial.println("STOP");

                break;

            case 'I':

                printInformation();
                break;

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

    if (!initPanTilt())
    {
        Serial.println(
            "PanTilt Initialisierung FEHLER"
        );

        return;
    }

    printHelp();

    printInformation();
}

// ====================================
// Hauptschleife
// ====================================

void loop()
{
    processSerial();

    updatePanTilt();

    delay(5);
}