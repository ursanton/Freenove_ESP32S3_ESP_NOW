/**********************************************************************
  Filename    : Camera Web Server
  Description : The camera images captured by the ESP32S3 are displayed on the web page.
  Auther      : www.freenove.com
  Modification: 2026/05/16
**********************************************************************/
#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include <time.h>
#include "board_config.h"
#include "wifi_secrets.h"
/*
  Hauptdatei des Projekts
  -----------------------
  Diese Datei startet die Hardware und uebergibt danach an den Webserver.
  Die eigentliche Weboberflaeche, SD-Galerie, Foto-Speicherung und Servo-Logik
  liegen in app_httpd.cpp. Dadurch bleibt diese Datei bewusst kurz:

  1. Serielle Ausgabe starten
  2. Servo-Pins in einen ruhigen Zustand setzen
  3. Kamera initialisieren
  4. SD-Karte einbinden
  5. Pan/Tilt-System vorbereiten
  6. WLAN verbinden oder Access Point starten
  7. Uhrzeit per NTP setzen
  8. HTTP-Server starten
*/

// Ausgewaehltes Kamera-Pinprofil. Die konkrete Pinbelegung steht in
// camera_pins.h. Nur ein CAMERA_MODEL_* darf aktiv sein.
//#define CAMERA_MODEL_WROVER_KIT // Has PSRAM
//#define CAMERA_MODEL_ESP_EYE // Has PSRAM
#define CAMERA_MODEL_ESP32S3_EYE // Has PSRAM
//#define CAMERA_MODEL_M5STACK_PSRAM // Has PSRAM
//#define CAMERA_MODEL_M5STACK_V2_PSRAM // M5Camera version B Has PSRAM
//#define CAMERA_MODEL_M5STACK_WIDE // Has PSRAM
//#define CAMERA_MODEL_M5STACK_ESP32CAM // No PSRAM
//#define CAMERA_MODEL_M5STACK_UNITCAM // No PSRAM
//#define CAMERA_MODEL_AI_THINKER // Has PSRAM
//#define CAMERA_MODEL_TTGO_T_JOURNAL // No PSRAM
// ** Espressif Internal Boards **
//#define CAMERA_MODEL_ESP32_CAM_BOARD
//#define CAMERA_MODEL_ESP32S2_CAM_BOARD
//#define CAMERA_MODEL_ESP32S3_CAM_LCD

#include "camera_pins.h"

camera_config_t config;

void startCameraServer();
void initSdCard();
void initPanTilt();
void camera_init();
IPAddress connectWiFiOrStartAp();
void syncTimeIfConnected();

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

#if PAN_TILT_ENABLED
  // Beim Booten sollen die Servo-Signalpins nicht zufaellig pulsen. Deshalb
  // werden sie zuerst als normale Ausgaenge auf LOW gelegt. Die PWM wird erst
  // spaeter aktiviert, wenn der Benutzer Servo On oder eine Bewegung ausloest.
  pinMode(SERVO_PAN_PIN, OUTPUT);
  pinMode(SERVO_TILT_PIN, OUTPUT);
  digitalWrite(SERVO_PAN_PIN, LOW);
  digitalWrite(SERVO_TILT_PIN, LOW);
#endif

  camera_init();
  initSdCard();
  initPanTilt();

  IPAddress cameraIp = connectWiFiOrStartAp();
  syncTimeIfConnected();

  startCameraServer();

  Serial.print("Camera Ready! Use 'http://");
  Serial.print(cameraIp);
  Serial.println("' to connect");
}

IPAddress connectWiFiOrStartAp() {
  // Normaler Betriebsfall: Verbindung mit dem gespeicherten WLAN aus
  // wifi_secrets.h. WiFi-Sleep bleibt aus, damit der MJPEG-Stream und Downloads
  // nicht durch Energiesparpausen ruckeln.
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to WiFi");
  const unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < WIFI_CONNECT_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }

  const unsigned long ipStart = millis();
  while (WiFi.status() == WL_CONNECTED && WiFi.localIP() == IPAddress(0, 0, 0, 0) && millis() - ipStart < 5000) {
    Serial.print(".");
    delay(500);
  }

  if (WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0)) {
    Serial.println("");
    Serial.print("WiFi connected: ");
    Serial.println(WiFi.localIP());
    return WiFi.localIP();
  }

  // Fallback: Wenn der Router nicht erreichbar ist, startet das Board ein
  // eigenes WLAN. Damit kann man die Kamera auch vor Ort konfigurieren, ohne
  // dass das Heimnetz funktioniert.
  Serial.println("");
  Serial.println("WiFi not reachable. Starting access point.");
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD)) {
    Serial.println("Access point start failed");
    return IPAddress(0, 0, 0, 0);
  }

  IPAddress apIp = WiFi.softAPIP();
  Serial.print("Access point SSID: ");
  Serial.println(WIFI_AP_SSID);
  Serial.print("Access point IP: ");
  Serial.println(apIp);
  return apIp;
}

void syncTimeIfConnected() {
  // Datum und Uhrzeit werden nur im Router-WLAN synchronisiert. Im Access-Point-
  // Modus gibt es normalerweise keinen Internetzugang, daher wird dort nicht
  // gewartet. Ohne NTP nutzt das Projekt millis() als Dateiname-Fallback.
  if (WiFi.getMode() != WIFI_MODE_STA || WiFi.status() != WL_CONNECTED) {
    return;
  }

  configTzTime(TIME_ZONE_INFO, NTP_SERVER_1, NTP_SERVER_2);
  Serial.print("Synchronizing time");
  time_t now = time(nullptr);
  const unsigned long startAttempt = millis();
  while (now < 1700000000 && millis() - startAttempt < 5000) {
    delay(250);
    Serial.print(".");
    now = time(nullptr);
  }
  Serial.println(now > 1700000000 ? " done" : " skipped");
}

void loop() {
  // Die eigentliche Arbeit laeuft in Tasks des ESP-IDF-Webservers. loop() muss
  // deshalb nichts zyklisch abarbeiten.
  delay(10000);
}

void camera_init() {
  // camera_config_t ist die zentrale Struktur der esp32-camera Bibliothek.
  // Hier werden Datenpins, Takt, Pixel-Format, Framebuffer und Start-Aufloesung
  // festgelegt. Gespeicherte Fotos koennen spaeter temporaer andere Werte
  // verwenden; die Stream-Grundeinstellung kommt aus board_config.h.
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000;
  config.frame_size = STREAM_FRAME_SIZE;
  config.pixel_format = PIXFORMAT_JPEG; // for streaming
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.jpeg_quality = STREAM_JPEG_QUALITY;
  config.fb_count = 2;
  
  // Kamera starten. Manche Sensor/Board-Kombinationen akzeptieren JPEG beim
  // ersten Versuch nicht; dann wird einmal mit RGB565 probiert, damit zumindest
  // eine aussagekraeftige Fehlermeldung bzw. ein Fallback moeglich ist.
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    if(err==ESP_ERR_NOT_SUPPORTED){
      config.pixel_format = PIXFORMAT_RGB565;
      esp_err_t err = esp_camera_init(&config);
      if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x", err);
        return;
      }
    }
  }

  sensor_t * s = esp_camera_sensor_get();
  // Sensorabhaengige Spiegelung. Verschiedene Kamera-Module sind mechanisch
  // unterschiedlich montiert. Diese Werte sorgen fuer ein brauchbares Livebild.
  uint16_t pid = s->id.PID;
  if(pid == OV2640_PID){
    s->set_hmirror(s, 1);
    s->set_vflip(s, 1);     
  }
  else if(pid == OV3660_PID){
    s->set_hmirror(s, 1);
    s->set_vflip(s, 0);     
  }
  else if(pid == GC2145_PID){
    s->set_hmirror(s, 0);
    delay(500);
    s->set_vflip(s, 0);      
  }
  else if(pid == GC0308_PID){
    s->set_hmirror(s, 0);
    delay(500);
    s->set_vflip(s, 0);     
  }
  else{
    s->set_hmirror(s, 1);
    s->set_vflip(s, 0);       
  }
  // Grundwerte fuer die OV5640/ESP32S3-Weboberflaeche. Diese Werte sind bewusst
  // moderat: scharf genug fuer Vorschau und Fokus, aber nicht so aggressiv,
  // dass Rauschen oder Artefakte sofort stark zunehmen.
  s->set_framesize(s, STREAM_FRAME_SIZE);
  s->set_quality(s, STREAM_JPEG_QUALITY);
  s->set_brightness(s, 0);
  s->set_contrast(s, 0);
  s->set_saturation(s, 0);
  s->set_sharpness(s, 2);
  s->set_denoise(s, 1);
  s->set_whitebal(s, 1);
  s->set_awb_gain(s, 1);
  s->set_wb_mode(s, 0);
  s->set_exposure_ctrl(s, 1);
  s->set_gain_ctrl(s, 1);
  s->set_gainceiling(s, GAINCEILING_4X);
  s->set_aec2(s, 1);
  s->set_ae_level(s, -1);
  s->set_raw_gma(s, 1);
  s->set_lenc(s, 1);
  s->set_dcw(s, 1);
  s->set_bpc(s, 1);
  s->set_wpc(s, 1);
}
