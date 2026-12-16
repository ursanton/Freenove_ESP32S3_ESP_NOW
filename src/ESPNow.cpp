#include "ESPNow.h"
#include "Config.h"

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ====================================
// Empfangene Nachricht
// ====================================

struct ReceivedMessage
{
    RadioMessage message;
    uint32_t receivedAt;
};

// ====================================
// Warteschlange
// ====================================

static QueueHandle_t receiveQueue = nullptr;

// ====================================
// Funkstatus
// ====================================

static RadioStatus radioStatus = {};

static RadioMode currentMode =
    MODE_STANDARD;

// ====================================
// Fehlerpruefung
// ====================================

static bool checkResult(
    const char* text,
    esp_err_t result
)
{
    if (result == ESP_OK)
    {
        Serial.printf(
            "%s: OK\n",
            text
        );

        return true;
    }

    Serial.printf(
        "%s: FEHLER %s\n",
        text,
        esp_err_to_name(result)
    );

    return false;
}

// ====================================
// Funkmodus abrufen
// ====================================

RadioMode getRadioMode()
{
    return currentMode;
}

const char* getRadioModeName()
{
    if (currentMode == MODE_LR250)
        return "LR-250";

    return "STANDARD";
}

// ====================================
// Funkmodus einstellen
// ====================================

static bool applyRadioMode(
    RadioMode mode
)
{
    wifi_phy_rate_t rate;

    if (mode == MODE_LR250)
    {
        rate = WIFI_PHY_RATE_LORA_250K;
    }
    else if (mode == MODE_STANDARD)
    {
        rate = WIFI_PHY_RATE_1M_L;
    }
    else
    {
        return false;
    }

    esp_err_t result =
        esp_wifi_config_espnow_rate(
            WIFI_IF_STA,
            rate
        );

    if (result != ESP_OK)
    {
        Serial.printf(
            "Funkmodus FEHLER: %s\n",
            esp_err_to_name(result)
        );

        return false;
    }

    if (mode != currentMode)
    {
        radioStatus.modeChanges++;
    }

    currentMode = mode;

    radioStatus.mode = mode;

    Serial.print("Funkmodus: ");
    Serial.println(getRadioModeName());

    return true;
}

// ====================================
// Empfangs-Callback
// ====================================

static void onDataReceived(
    const uint8_t* mac,
    const uint8_t* data,
    int len
)
{
    if (!mac || !data || !receiveQueue)
        return;

    // Nur Nachrichten vom Controller

    if (
        memcmp(
            mac,
            CONTROLLER_MAC,
            6
        ) != 0
    )
        return;

    // Nachrichtenlaenge pruefen

    if (len != sizeof(RadioMessage))
        return;

    ReceivedMessage received = {};

    memcpy(
        &received.message,
        data,
        sizeof(RadioMessage)
    );

    received.receivedAt = millis();

    // Verarbeitung erfolgt spaeter
    // in der normalen Hauptschleife

    xQueueSend(
        receiveQueue,
        &received,
        0
    );
}

// ====================================
// PONG senden
// ====================================

static void sendPong(
    uint32_t number
)
{
    RadioMessage response = {};

    response.type = MSG_PONG;
    response.number = number;
    response.mode = currentMode;

    esp_err_t result = esp_now_send(
        CONTROLLER_MAC,
        reinterpret_cast<uint8_t*>(
            &response
        ),
        sizeof(response)
    );

    if (result == ESP_OK)
    {
        radioStatus.sentPongs++;

        Serial.printf(
            "%s | PONG: %lu\n",
            getRadioModeName(),
            (unsigned long)number
        );
    }
    else
    {
        radioStatus.sendErrors++;

        Serial.printf(
            "PONG FEHLER: %s\n",
            esp_err_to_name(result)
        );
    }
}

// ====================================
// PING verarbeiten
// ====================================

static void processPing(
    const ReceivedMessage& received
)
{
    const RadioMessage& message =
        received.message;

    if (message.type != MSG_PING)
        return;

    if (
        message.mode != MODE_STANDARD &&
        message.mode != MODE_LR250
    )
        return;

    radioStatus.receivedPings++;

    radioStatus.lastPingNumber =
        message.number;

    radioStatus.lastPingTime =
        received.receivedAt;

    // Vom Controller angeforderten
    // Funkmodus uebernehmen

    RadioMode requestedMode =
        static_cast<RadioMode>(
            message.mode
        );

    if (requestedMode != currentMode)
    {
        Serial.println();
        Serial.println(
            "FUNKMODUSWECHSEL ANGEFORDERT"
        );

        if (!applyRadioMode(requestedMode))
        {
            radioStatus.sendErrors++;
            return;
        }

        Serial.println(
            "FUNKMODUS UEBERNOMMEN"
        );
    }

    if (!radioStatus.connected)
    {
        radioStatus.connected = true;

        Serial.println();
        Serial.println(
            "CONTROLLER VERBUNDEN"
        );
    }

    // Antwort im angeforderten Modus

    sendPong(message.number);
}

// ====================================
// Warteschlange verarbeiten
// ====================================

static void processMessages()
{
    ReceivedMessage received;

    while (
        receiveQueue &&
        xQueueReceive(
            receiveQueue,
            &received,
            0
        ) == pdTRUE
    )
    {
        processPing(received);
    }
}

// ====================================
// Verbindung ueberwachen
// ====================================

static void checkConnection()
{
    if (!radioStatus.connected)
        return;

    uint32_t now = millis();

    if (
        now - radioStatus.lastPingTime
        >= CONNECTION_TIMEOUT_MS
    )
    {
        radioStatus.connected = false;

        Serial.println();
        Serial.println(
            "CONTROLLER OFFLINE"
        );

        Serial.print(
            "Funkmodus bleibt: "
        );

        Serial.println(
            getRadioModeName()
        );
    }
}

// ====================================
// Initialisierung bereinigen
// ====================================

static void cleanupESPNow(
    bool espNowStarted
)
{
    if (espNowStarted)
    {
        esp_now_deinit();
    }

    if (receiveQueue)
    {
        vQueueDelete(receiveQueue);

        receiveQueue = nullptr;
    }

    radioStatus.initialized = false;
    radioStatus.connected = false;
}

// ====================================
// ESP-NOW initialisieren
// ====================================

bool initESPNow()
{
    radioStatus = {};

    Serial.println();
    Serial.println("========================");
    Serial.println("ESP-NOW INITIALISIERUNG");
    Serial.println("========================");

    // WLAN Station Mode

    WiFi.mode(WIFI_STA);

    WiFi.disconnect();

    delay(200);

    // Eigene MAC-Adresse pruefen

    uint8_t ownMAC[6];

    WiFi.macAddress(ownMAC);

    Serial.print("Eigene MAC: ");
    Serial.println(WiFi.macAddress());

    if (
        memcmp(
            ownMAC,
            FREENOVE_MAC,
            6
        ) != 0
    )
    {
        Serial.println(
            "FEHLER: Falsches Zielgeraet"
        );

        return false;
    }

    // Energiesparmodus deaktivieren

    if (!checkResult(
        "Power Save AUS",
        esp_wifi_set_ps(
            WIFI_PS_NONE
        )
    ))
        return false;

    // STANDARD und LR empfangen

    uint8_t protocol =
        WIFI_PROTOCOL_11B |
        WIFI_PROTOCOL_11G |
        WIFI_PROTOCOL_11N |
        WIFI_PROTOCOL_LR;

    if (!checkResult(
        "STANDARD + LR",
        esp_wifi_set_protocol(
            WIFI_IF_STA,
            protocol
        )
    ))
        return false;

    // Funkkanal

    if (!checkResult(
        "Funkkanal",
        esp_wifi_set_channel(
            WIFI_CHANNEL,
            WIFI_SECOND_CHAN_NONE
        )
    ))
        return false;

    // Empfangswarteschlange

    receiveQueue = xQueueCreate(
        ESP_NOW_QUEUE_LENGTH,
        sizeof(ReceivedMessage)
    );

    if (!receiveQueue)
    {
        Serial.println(
            "FEHLER: Empfangsqueue"
        );

        return false;
    }

    // ESP-NOW starten

    if (!checkResult(
        "ESP-NOW",
        esp_now_init()
    ))
    {
        cleanupESPNow(false);

        return false;
    }

    // Controller registrieren

    esp_now_peer_info_t peer = {};

    memcpy(
        peer.peer_addr,
        CONTROLLER_MAC,
        6
    );

    peer.channel = WIFI_CHANNEL;

    peer.ifidx = WIFI_IF_STA;

    peer.encrypt = false;

    if (!checkResult(
        "Controller registrieren",
        esp_now_add_peer(&peer)
    ))
    {
        cleanupESPNow(true);

        return false;
    }

    // Empfangsfunktion

    if (!checkResult(
        "Empfang registrieren",
        esp_now_register_recv_cb(
            onDataReceived
        )
    ))
    {
        cleanupESPNow(true);

        return false;
    }

    // Start im STANDARD-Modus

    if (!applyRadioMode(
        MODE_STANDARD
    ))
    {
        cleanupESPNow(true);

        return false;
    }

    radioStatus.initialized = true;

    Serial.println(
        "Partner: 14:C1:9F:D2:11:E8"
    );

    Serial.printf(
        "Funkkanal: %d\n",
        WIFI_CHANNEL
    );

    Serial.println(
        "ESP-NOW bereit"
    );

    Serial.println("========================");
    Serial.println();

    return true;
}

// ====================================
// Laufende Verarbeitung
// ====================================

void updateESPNow()
{
    if (!radioStatus.initialized)
        return;

    processMessages();

    checkConnection();
}

// ====================================
// Status abrufen
// ====================================

RadioStatus getRadioStatus()
{
    return radioStatus;
}

// ====================================
// Statistik zuruecksetzen
// ====================================

void resetRadioStatistics()
{
    radioStatus.receivedPings = 0;

    radioStatus.sentPongs = 0;

    radioStatus.sendErrors = 0;

    radioStatus.modeChanges = 0;

    Serial.println(
        "Funkstatistik RESET"
    );
}

// ====================================
// Funkinformationen
// ====================================

void printRadioInformation()
{
    Serial.println();
    Serial.println("========================");
    Serial.println("ESP-NOW INFORMATION");
    Serial.println("========================");

    Serial.printf(
        "Initialisiert: %s\n",
        radioStatus.initialized
            ? "JA"
            : "NEIN"
    );

    Serial.printf(
        "Verbindung: %s\n",
        radioStatus.connected
            ? "AKTIV"
            : "OFFLINE"
    );

    Serial.print("Funkmodus: ");
    Serial.println(getRadioModeName());

    Serial.printf(
        "Kanal: %d\n",
        WIFI_CHANNEL
    );

    Serial.printf(
        "PING empfangen: %lu\n",
        (unsigned long)
            radioStatus.receivedPings
    );

    Serial.printf(
        "PONG zum Senden angenommen: %lu\n",
        (unsigned long)
            radioStatus.sentPongs
    );

    Serial.printf(
        "Sendefehler: %lu\n",
        (unsigned long)
            radioStatus.sendErrors
    );

    Serial.printf(
        "Moduswechsel: %lu\n",
        (unsigned long)
            radioStatus.modeChanges
    );

    Serial.printf(
        "Letzter PING: %lu\n",
        (unsigned long)
            radioStatus.lastPingNumber
    );

    Serial.println("========================");
    Serial.println();
}