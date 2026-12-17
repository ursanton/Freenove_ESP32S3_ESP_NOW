#include "PanTilt.h"
#include "Config.h"

#include <driver/mcpwm.h>

// ====================================
// Zustand
// ====================================

static PanTiltStatus status = {};

static uint32_t lastStep = 0;
static uint32_t settledAt = 0;
static bool settling = false;
static void powerOffNow();

// ====================================
// Winkel in Pulsbreite umrechnen
// ====================================

static uint32_t angleToPulse(int angle)
{
    angle = constrain(
        angle,
        SERVO_MIN_ANGLE,
        SERVO_MAX_ANGLE
    );

    return SERVO_MIN_US +
        (
            (SERVO_MAX_US - SERVO_MIN_US) *
            (angle - SERVO_MIN_ANGLE)
        ) /
        (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE);
}

// ====================================
// PAN PWM
// ====================================

static void writePan(int angle)
{
    if (!status.enabled)
        return;

    mcpwm_set_duty_in_us(
        MCPWM_UNIT_0,
        MCPWM_TIMER_0,
        MCPWM_OPR_A,
        angleToPulse(angle)
    );
}

// ====================================
// TILT PWM
// ====================================

static void writeTilt(int angle)
{
    if (!status.enabled)
        return;

    mcpwm_set_duty_in_us(
        MCPWM_UNIT_0,
        MCPWM_TIMER_1,
        MCPWM_OPR_A,
        angleToPulse(angle)
    );
}

// ====================================
// Initialisierung
// ====================================

bool initPanTilt()
{
    status = {};

    status.pan = constrain(PAN_START_ANGLE, PAN_MIN_ANGLE, PAN_MAX_ANGLE);
    status.tilt = constrain(TILT_START_ANGLE, TILT_MIN_ANGLE, TILT_MAX_ANGLE);
    status.targetPan = status.pan;
    status.targetTilt = status.tilt;
    settling = false;

    // PWM Parameter

    mcpwm_config_t config = {};

    config.frequency = SERVO_FREQUENCY;
    config.cmpr_a = 0;
    config.cmpr_b = 0;

    config.counter_mode = MCPWM_UP_COUNTER;
    config.duty_mode = MCPWM_DUTY_MODE_0;

    // PAN Timer

    if (
        mcpwm_init(
            MCPWM_UNIT_0,
            MCPWM_TIMER_0,
            &config
        ) != ESP_OK
    )
    {
        Serial.println("PAN MCPWM FEHLER");
        return false;
    }

    // TILT Timer

    if (
        mcpwm_init(
            MCPWM_UNIT_0,
            MCPWM_TIMER_1,
            &config
        ) != ESP_OK
    )
    {
        Serial.println("TILT MCPWM FEHLER");
        return false;
    }

    // Servo-Ausgaenge vorbereiten

    pinMode(SERVO_PAN_PIN, OUTPUT);
    pinMode(SERVO_TILT_PIN, OUTPUT);

    digitalWrite(SERVO_PAN_PIN, LOW);
    digitalWrite(SERVO_TILT_PIN, LOW);

    status.initialized = true;
    status.enabled = false;
    status.moving = false;

    Serial.println("PanTilt initialisiert");
    if (!enablePanTilt())
    {
        Serial.println("START PWM FEHLER");
        return false;
    }
    Serial.printf("START: PAN=%d TILT=%d | PWM EIN\n",status.pan,status.tilt);
    return true;
}

// ====================================
// PWM einschalten
// ====================================

bool enablePanTilt()
{
    if (!status.initialized)
        return false;

    if (status.parking)
        return false;
    if (status.enabled)
        return true;

    if (mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A,
                             angleToPulse(status.pan)) != ESP_OK ||
        mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A,
                             angleToPulse(status.tilt)) != ESP_OK)
    {
        powerOffNow();
        return false;
    }

    if (
        mcpwm_gpio_init(
            MCPWM_UNIT_0,
            MCPWM0A,
            SERVO_PAN_PIN
        ) != ESP_OK
    )
    {
        powerOffNow();
        return false;
    }

    if (
        mcpwm_gpio_init(
            MCPWM_UNIT_0,
            MCPWM1A,
            SERVO_TILT_PIN
        ) != ESP_OK
    )
    {
        powerOffNow();
        return false;
    }

    status.enabled = true;
    status.targetPan = status.pan;
    status.targetTilt = status.tilt;

    lastStep = millis();

    Serial.println("Servo PWM EIN");

    return true;
}

// ====================================
// PWM ausschalten
// ====================================

static void powerOffNow()
{
    stopPanTilt();

    mcpwm_set_duty_in_us(
        MCPWM_UNIT_0,
        MCPWM_TIMER_0,
        MCPWM_OPR_A,
        0
    );

    mcpwm_set_duty_in_us(
        MCPWM_UNIT_0,
        MCPWM_TIMER_1,
        MCPWM_OPR_A,
        0
    );

    status.enabled = false;

    Serial.println("Servo PWM AUS");
}

void disablePanTilt()
{
    if (!status.initialized || !status.enabled || status.parking)
        return;

    // Park first; never block the radio or camera while moving.
    status.targetPan = constrain(SERVO_CENTER_ANGLE,PAN_MIN_ANGLE,PAN_MAX_ANGLE);
    status.targetTilt = constrain(SERVO_CENTER_ANGLE,TILT_MIN_ANGLE,TILT_MAX_ANGLE);
    status.parking = true;
    status.moving = true;
    settling = false;
    Serial.println("PWM AUS angefordert: fahre Mitte 90/90");
}

// ====================================
// PAN Zielwinkel
// ====================================

void setPanAngle(int angle)
{
    if (!status.initialized || !status.enabled || status.parking) return;
    status.targetPan = constrain(
        angle,
        PAN_MIN_ANGLE,
        PAN_MAX_ANGLE
    );
    status.moving = status.pan != status.targetPan || status.tilt != status.targetTilt;
}

// ====================================
// TILT Zielwinkel
// ====================================

void setTiltAngle(int angle)
{
    if (!status.initialized || !status.enabled || status.parking) return;
    status.targetTilt = constrain(
        angle,
        TILT_MIN_ANGLE,
        TILT_MAX_ANGLE
    );
    status.moving = status.pan != status.targetPan || status.tilt != status.targetTilt;
}

// ====================================
// Beide Zielwinkel
// ====================================

void setPanTilt(int pan, int tilt)
{
    setPanAngle(pan);
    setTiltAngle(tilt);
}

// ====================================
// Relative Bewegung
// ====================================

void movePan(int delta)
{
    setPanAngle(status.targetPan + delta);
}

void moveTilt(int delta)
{
    setTiltAngle(status.targetTilt + delta);
}

// ====================================
// Mittelstellung
// ====================================

void centerPanTilt()
{
    if (!status.enabled || status.parking) return;
    setPanTilt(
        SERVO_CENTER_ANGLE,
        SERVO_CENTER_ANGLE
    );

    Serial.println("CENTER");
}

// ====================================
// Bewegung stoppen
// ====================================

void stopPanTilt()
{
    status.parking = false;
    settling = false;
    status.targetPan = status.pan;
    status.targetTilt = status.tilt;

    status.moving = false;
}

// ====================================
// Naechster Winkelschritt
// ====================================

static int nextAngle(
    int current,
    int target
)
{
    if (current < target)
    {
        current += SERVO_STEP_DEGREES;

        if (current > target)
            current = target;
    }
    else if (current > target)
    {
        current -= SERVO_STEP_DEGREES;

        if (current < target)
            current = target;
    }

    return current;
}

// ====================================
// Laufende Servobewegung
// ====================================

void updatePanTilt()
{
    if (!status.initialized)
        return;

    if (!status.enabled)
        return;

    uint32_t now = millis();

    if (now - lastStep < SERVO_STEP_DELAY_MS)
        return;

    lastStep = now;

    bool wasMoving = status.moving;

    // PAN bewegen

    if (status.pan != status.targetPan)
    {
        status.pan = nextAngle(
            status.pan,
            status.targetPan
        );

        writePan(status.pan);
    }

    // TILT bewegen

    if (status.tilt != status.targetTilt)
    {
        status.tilt = nextAngle(
            status.tilt,
            status.targetTilt
        );

        writeTilt(status.tilt);
    }

    bool atTarget = status.pan == status.targetPan && status.tilt == status.targetTilt;
    if (status.parking && atTarget)
    {
        if (!settling)
        {
            settling = true;
            settledAt = now;
            Serial.println("MITTE erreicht (Sollwinkel), PWM noch EIN");
        }
        else if (now - settledAt >= SERVO_PARK_SETTLE_MS)
        {
            powerOffNow();
            return;
        }
    }

    status.moving = status.parking || !atTarget;

    // Ziel erreicht

    if (wasMoving && !status.moving)
    {
        Serial.printf(
            "ZIEL ERREICHT: PAN=%d TILT=%d\n",
            status.pan,
            status.tilt
        );
    }
}

// ====================================
// Status abrufen
// ====================================

PanTiltStatus getPanTiltStatus()
{
    return status;
}
