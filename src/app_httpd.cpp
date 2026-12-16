// Copyright 2015-2016 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "FS.h"
#include "img_converters.h"
#include "SD_MMC.h"
#include "fb_gfx.h"
#include <WiFi.h>
#include <time.h>
#include <Preferences.h>
#include "driver/mcpwm.h"
#include "esp32-hal-ledc.h"
#include "sdkconfig.h"
#include "camera_index.h"
#include "board_config.h"

/*
  Webserver, Kamera-Funktionen, SD-Galerie und Servo-Steuerung
  ------------------------------------------------------------
  Diese Datei ist der groesste Teil des Projekts. Sie stellt zwei HTTP-Server
  bereit:

  - Port 80: Weboberflaeche, Status, Kamera-Steuerbefehle, Speichern,
             SD-Galerie, Download und Loeschen.
  - Port 81: MJPEG-Livestream. Der Stream laeuft getrennt, damit ein
             dauernder Videostream die normale Weboberflaeche nicht blockiert.

  Wichtige Design-Entscheidungen:
  - Live-Stream bleibt klein und schnell.
  - Save Still/Best Photo schalten die Kamera nur fuer die Aufnahme auf UXGA.
  - Die SD-Galerie scannt keine Ordner, weil das auf diesem Aufbau Neustarts
    ausgeloest hat. Stattdessen wird ein kleiner Index /Download/gallery.txt
    gepflegt.
  - Servo-PWM wird vorsichtig aktiviert, damit Servos nach Power On nicht
    unkontrolliert loslaufen.
*/

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"
#endif

// LED FLASH setup
#if defined(LED_GPIO_NUM)
#define CONFIG_LED_MAX_INTENSITY 255

int led_duty = 0;
bool isStreaming = false;

#endif

typedef struct {
  httpd_req_t *req;
  size_t len;
} jpg_chunking_t;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n\r\n";

static int parse_get_var(char *buf, const char *key, int def);
static bool write_jpeg_file(const char *path, const uint8_t *buf, size_t len);

httpd_handle_t stream_httpd = NULL;
httpd_handle_t camera_httpd = NULL;
extern camera_config_t config;

// Laufzeitstatus. Diese Werte sind nicht dauerhaft, sondern gelten nur bis zum
// Neustart. Dauerhafte Servo-Parameter werden bei Bedarf ueber Preferences im
// Flash gespeichert.
static bool sdCardReady = false;
static bool saveStreamEnabled = false;
static File streamFile;
static int panAngle = SERVO_START_ANGLE;
static int tiltAngle = SERVO_START_ANGLE;
static int savedPanAngle = SERVO_START_ANGLE;
static int savedTiltAngle = SERVO_START_ANGLE;
static int servoStepDelayMs = SERVO_STEP_DELAY_MS;
static int servoPanOffset = 0;
static int servoTiltOffset = 0;
static int servoPanMin = SERVO_PAN_MIN_ANGLE;
static int servoPanMax = SERVO_PAN_MAX_ANGLE;
static int servoTiltMin = SERVO_TILT_MIN_ANGLE;
static int servoTiltMax = SERVO_TILT_MAX_ANGLE;
static bool servoPowerEnabled = true;
static bool servoPanAttached = false;
static bool servoTiltAttached = false;
static bool servoPanPositionKnown = false;
static bool servoTiltPositionKnown = false;
static bool servoPwmInitialized = false;
static SemaphoreHandle_t cameraMutex = NULL;
static float streamFps = 0.0f;
static Preferences servoPrefs;

// Scanfreie Galerie:
// Jeder erfolgreiche Foto-Speichervorgang schreibt eine Zeile in diese Datei.
// Die Galerie liest nur diese Indexdatei. Das ist absichtlich so, weil ein
// rekursiver oder auch einfacher SD-Verzeichnis-Scan auf dem getesteten Aufbau
// den ESP32 neu gestartet hat.
static const char *GALLERY_INDEX_PATH = "/Download/gallery.txt";
#define GALLERY_MAX_LISTED 40
static char galleryLines[GALLERY_MAX_LISTED][160];
static char lastSavedImagePath[96] = "";
static char lastSavedPreviewPath[96] = "";
static uint16_t lastSavedImageWidth = 0;
static uint16_t lastSavedImageHeight = 0;
static size_t lastSavedImageBytes = 0;

// Deutsche Wochentagsnamen fuer die Galerie. tm_wday liefert 0=Sonntag bis
// 6=Samstag.
static const char *weekday_name_de(int day) {
  static const char *names[] = {"Sonntag", "Montag", "Dienstag", "Mittwoch", "Donnerstag", "Freitag", "Samstag"};
  if (day < 0 || day > 6) {
    return "-";
  }
  return names[day];
}

static void append_gallery_entry(const char *path, uint16_t width, uint16_t height, size_t bytes) {
  // Eine Indexzeile hat folgendes Format:
  // Pfad|Breite|Hoehe|Bytes|YYYY-MM-DD HH:MM:SS|Wochentag
  // Beispiel:
  // /Download/20260720/still_20260720_143512.jpg|1600|1200|245123|2026-07-20 14:35:12|Montag
  // Die Galerie bleibt abwaertskompatibel: alte Zeilen ohne Datum werden
  // weiterhin gelesen, zeigen dann aber "-" fuer Zeit/Wochentag.
  if (!sdCardReady || !path || !path[0]) {
    return;
  }
  SD_MMC.mkdir("/Download");
  File file = SD_MMC.open(GALLERY_INDEX_PATH, FILE_APPEND);
  if (!file) {
    return;
  }
  char dateTime[24] = "-";
  const char *weekday = "-";
  time_t now = time(nullptr);
  struct tm timeinfo;
  if (now > 1700000000 && localtime_r(&now, &timeinfo)) {
    snprintf(dateTime, sizeof(dateTime), "%04d-%02d-%02d %02d:%02d:%02d",
             timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
             timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
    weekday = weekday_name_de(timeinfo.tm_wday);
  }
  file.printf("%s|%u|%u|%u|%s|%s\n", path, width, height, (unsigned int)bytes, dateTime, weekday);
  file.close();
}

static void remove_gallery_entry(const char *removePath) {
  // Beim Loeschen wird der Galerie-Index neu geschrieben. Das ist einfacher und
  // robuster als mitten in einer Textdatei eine Zeile zu entfernen.
  if (!sdCardReady || !removePath || !removePath[0]) {
    return;
  }
  File source = SD_MMC.open(GALLERY_INDEX_PATH, FILE_READ);
  if (!source) {
    return;
  }
  File target = SD_MMC.open("/Download/gallery.tmp", FILE_WRITE);
  if (!target) {
    source.close();
    return;
  }
  while (source.available()) {
    String line = source.readStringUntil('\n');
    line.trim();
    int sep = line.indexOf('|');
    String path = sep >= 0 ? line.substring(0, sep) : line;
    if (path != removePath && line.length() > 0) {
      target.println(line);
    }
  }
  source.close();
  target.close();
  SD_MMC.remove(GALLERY_INDEX_PATH);
  SD_MMC.rename("/Download/gallery.tmp", GALLERY_INDEX_PATH);
}

static void remember_saved_image(const char *path, const char *previewPath, uint16_t width, uint16_t height, size_t bytes) {
  // Merkt das letzte Bild im RAM und schreibt es zusaetzlich in den
  // scanfreien Galerie-Index. Der RAM-Teil ist nur Komfort fuer die aktuelle
  // Sitzung; die Indexdatei ueberlebt Neustarts.
  if (!path || !path[0]) {
    return;
  }
  strncpy(lastSavedImagePath, path, sizeof(lastSavedImagePath) - 1);
  lastSavedImagePath[sizeof(lastSavedImagePath) - 1] = 0;
  if (previewPath && previewPath[0]) {
    strncpy(lastSavedPreviewPath, previewPath, sizeof(lastSavedPreviewPath) - 1);
  } else {
    strncpy(lastSavedPreviewPath, path, sizeof(lastSavedPreviewPath) - 1);
  }
  lastSavedPreviewPath[sizeof(lastSavedPreviewPath) - 1] = 0;
  lastSavedImageWidth = width;
  lastSavedImageHeight = height;
  lastSavedImageBytes = bytes;
  append_gallery_entry(path, width, height, bytes);
}

static void init_camera_mutex() {
  if (!cameraMutex) {
    cameraMutex = xSemaphoreCreateMutex();
  }
}

static bool lock_camera(TickType_t timeoutTicks) {
  // Kamera-Zugriffe werden mit einem Mutex geschuetzt. Ohne diesen Schutz
  // koennten Stream, Capture und Save Still gleichzeitig esp_camera_fb_get()
  // aufrufen. Das fuehrt schnell zu schwarzen Bildern, Timeouts oder Reboots.
  init_camera_mutex();
  return cameraMutex && xSemaphoreTake(cameraMutex, timeoutTicks) == pdTRUE;
}

static void unlock_camera() {
  if (cameraMutex) {
    xSemaphoreGive(cameraMutex);
  }
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32-S3 Camera</title>
  <style>
    *{box-sizing:border-box}
    body{margin:0;font-family:Arial,sans-serif;background:#111;color:#eee;-webkit-text-size-adjust:100%}
    main{max-width:1120px;margin:0 auto;padding:16px}
    .streamBox{width:100%;max-height:68vh;overflow:hidden;background:#000;border-radius:6px}
    img{display:block;width:100%;max-height:68vh;object-fit:contain;background:#000;transition:transform .2s ease}
    body.focus-mode #stream{transform:scale(2);transform-origin:center center}
    .bar,.grid{display:flex;gap:8px;flex-wrap:wrap;margin:12px 0}
    .panel{border-top:1px solid #2f3b45;margin-top:14px;padding-top:14px}
    .group{min-width:240px;flex:1;background:#1b2228;border:1px solid #2f3b45;border-radius:6px;padding:12px}
    .group h2{font-size:15px;margin:0 0 10px}
    .row{display:grid;grid-template-columns:110px 1fr 42px;align-items:center;gap:8px;margin:8px 0}
    .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:8px;margin:12px 0}
    .stat{background:#172027;border:1px solid #2f3b45;border-radius:6px;padding:8px}
    .stat b{display:block;font-size:12px;color:#90a4ae;margin-bottom:4px}
    .stat span{font-weight:700;color:#fff}
    .toggles{display:grid;grid-template-columns:repeat(auto-fit,minmax(94px,1fr));gap:8px}
    button,select{border:0;border-radius:6px;padding:10px 12px;background:#1976d2;color:#fff;font-weight:700;cursor:pointer;min-height:42px}
    select{background:#26343d;width:100%}
    button.secondary{background:#455a64}
    button.toggle{background:#26343d}
    button.toggle.on{background:#2e7d32}
    button.recording{background:#c62828}
    input[type=range]{width:100%}
    #status{min-height:22px;color:#cfd8dc}
    @media(max-width:700px){
      main{padding:8px}
      .streamBox,img{max-height:48vh;border-radius:4px}
      .bar{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin:8px 0}
      .grid{display:block;margin:8px 0}
      .panel{margin-top:10px;padding-top:10px}
      .group{min-width:0;width:100%;margin:8px 0;padding:10px;border-radius:6px}
      .group h2{font-size:14px;margin-bottom:8px}
      .row{grid-template-columns:82px minmax(0,1fr) 38px;gap:6px;margin:10px 0;font-size:13px}
      .stats{grid-template-columns:repeat(2,minmax(0,1fr));gap:6px;margin:8px 0}
      .stat{padding:7px;min-width:0}
      .stat b{font-size:11px;margin-bottom:3px}
      .stat span{font-size:13px;overflow-wrap:anywhere}
      .toggles{grid-template-columns:repeat(2,minmax(0,1fr));gap:6px}
      button,select{width:100%;min-height:44px;padding:10px 8px;font-size:14px}
      input[type=range]{height:34px}
      #status{font-size:13px;min-height:20px;overflow-wrap:anywhere}
    }
    @media(max-width:380px){
      .bar,.toggles,.stats{grid-template-columns:1fr}
      .row{grid-template-columns:76px minmax(0,1fr) 34px}
    }
  </style>
</head>
<body>
  <main>
    <div class="streamBox"><img id="stream" src="" alt="camera stream"></div>
    <canvas id="focusCanvas" width="160" height="120" style="display:none"></canvas>
    <div class="bar">
      <button id="start">Start Stream</button>
      <button id="saveStill">save Still</button>
      <button id="bestPhoto">Best Photo</button>
      <button id="interval1" class="secondary">10x 1 Min</button>
      <button id="interval10" class="secondary">10x 10 Min</button>
      <button id="interval30" class="secondary">10x 30 Min</button>
      <button id="intervalStop" class="secondary">Intervall Stop</button>
      <button id="saveStream" class="secondary">save Stream</button>
      <button id="gallery" class="secondary" onclick="location.href='/gallery'">Galerie SD</button>
    </div>
    <div id="status"></div>
    <div class="stats">
      <div class="stat"><b>SD</b><span id="sdState">-</span></div>
      <div class="stat"><b>Speicher</b><span id="sdSpace">-</span></div>
      <div class="stat"><b>WLAN</b><span id="wifiState">-</span></div>
      <div class="stat"><b>IP</b><span id="ipState">-</span></div>
      <div class="stat"><b>Aufloesung</b><span id="resState">-</span></div>
      <div class="stat"><b>Aufnahme</b><span id="recState">-</span></div>
      <div class="stat"><b>Live FPS</b><span id="fpsState">-</span></div>
      <div class="stat"><b>Belichtung</b><span id="exposureState">-</span></div>
      <div class="stat"><b>Fokus</b><span id="focusState">aus</span></div>
    </div>
    <section class="panel">
      <div class="grid">
        <div class="group">
          <h2>Resolution</h2>
          <select id="framesize" data-var="framesize">
            <option value="3">HQVGA 240x176</option>
            <option value="5">QVGA 320x240</option>
            <option value="6">CIF 400x296</option>
            <option value="7">HVGA 480x320</option>
            <option value="8">VGA 640x480</option>
            <option value="9">SVGA 800x600</option>
            <option value="10">XGA 1024x768</option>
            <option value="11">HD 1280x720</option>
            <option value="12">SXGA 1280x1024</option>
            <option value="13">UXGA 1600x1200</option>
          </select>
        </div>
        <div class="group">
          <h2>Schnellmodus</h2>
          <div class="bar">
            <button class="secondary" id="modePreview">Preview</button>
            <button class="secondary" id="modePhoto">Photo</button>
            <button class="secondary" id="modeLowLight">Low light</button>
            <button class="secondary" id="modeFocus">Focus</button>
          </div>
        </div>
        <div class="group">
          <h2>Pan Tilt</h2>
          <div class="row"><label for="pan_angle">Pan</label><input id="pan_angle" data-var="pan_angle" type="range" min="0" max="180" step="1"><span></span></div>
          <div class="row"><label for="tilt_angle">Tilt</label><input id="tilt_angle" data-var="tilt_angle" type="range" min="0" max="180" step="1"><span></span></div>
          <div class="row"><label for="servo_speed">Rueckfahrt</label><input id="servo_speed" data-var="servo_speed" type="range" min="5" max="250" step="1"><span></span></div>
          <div class="bar">
            <button class="secondary" id="servoCenter">Center</button>
            <button class="secondary" id="servoLeft">Links</button>
            <button class="secondary" id="servoRight">Rechts</button>
            <button class="secondary" id="servoUp">Oben</button>
            <button class="secondary" id="servoDown">Unten</button>
            <button class="toggle on" id="servoPower" data-var="servo_power">Servo Off</button>
            <button class="secondary" id="servoSave">Position speichern</button>
            <button class="secondary" id="servoGotoSaved">Position einstellen</button>
          </div>
        </div>
        <div class="group">
          <h2>Servo Kalibrierung</h2>
          <div class="row"><label for="servo_pan_offset">Pan Mitte</label><input id="servo_pan_offset" data-var="servo_pan_offset" type="range" min="-30" max="30" step="1"><span></span></div>
          <div class="row"><label for="servo_tilt_offset">Tilt Mitte</label><input id="servo_tilt_offset" data-var="servo_tilt_offset" type="range" min="-30" max="30" step="1"><span></span></div>
          <div class="row"><label for="servo_pan_min">Pan Min</label><input id="servo_pan_min" data-var="servo_pan_min" type="range" min="0" max="90" step="1"><span></span></div>
          <div class="row"><label for="servo_pan_max">Pan Max</label><input id="servo_pan_max" data-var="servo_pan_max" type="range" min="90" max="180" step="1"><span></span></div>
          <div class="row"><label for="servo_tilt_min">Tilt Min</label><input id="servo_tilt_min" data-var="servo_tilt_min" type="range" min="0" max="90" step="1"><span></span></div>
          <div class="row"><label for="servo_tilt_max">Tilt Max</label><input id="servo_tilt_max" data-var="servo_tilt_max" type="range" min="90" max="180" step="1"><span></span></div>
          <div class="bar">
            <button class="secondary" id="servoTestCenter">Test Center</button>
            <button class="secondary" id="servoTestPanMin">Pan Min</button>
            <button class="secondary" id="servoTestPanMax">Pan Max</button>
            <button class="secondary" id="servoTestTiltMin">Tilt Min</button>
            <button class="secondary" id="servoTestTiltMax">Tilt Max</button>
            <button class="secondary" id="servoCalReset">Reset Kalibrierung</button>
          </div>
        </div>
        <div class="group">
          <h2>Image</h2>
          <div class="row"><label for="quality">Quality</label><input id="quality" data-var="quality" type="range" min="4" max="63" step="1"><span></span></div>
          <div class="row"><label for="brightness">Brightness</label><input id="brightness" data-var="brightness" type="range" min="-2" max="2" step="1"><span></span></div>
          <div class="row"><label for="contrast">Contrast</label><input id="contrast" data-var="contrast" type="range" min="-2" max="2" step="1"><span></span></div>
          <div class="row"><label for="saturation">Saturation</label><input id="saturation" data-var="saturation" type="range" min="-2" max="2" step="1"><span></span></div>
          <div class="row"><label for="sharpness">Sharpness</label><input id="sharpness" data-var="sharpness" type="range" min="-2" max="2" step="1"><span></span></div>
          <div class="row"><label for="ae_level">AE Level</label><input id="ae_level" data-var="ae_level" type="range" min="-2" max="2" step="1"><span></span></div>
          <div class="row"><label for="aec_value">AEC Value</label><input id="aec_value" data-var="aec_value" type="range" min="0" max="1200" step="1"><span></span></div>
          <div class="row"><label for="agc_gain">AGC Gain</label><input id="agc_gain" data-var="agc_gain" type="range" min="0" max="30" step="1"><span></span></div>
        </div>
        <div class="group">
          <h2>Modes</h2>
          <div class="toggles">
            <button class="toggle" data-var="awb">AWB</button>
            <button class="toggle" data-var="awb_gain">AWB Gain</button>
            <button class="toggle" data-var="aec">AEC</button>
            <button class="toggle" data-var="aec2">AEC DSP</button>
            <button class="toggle" data-var="agc">AGC</button>
            <button class="toggle" data-var="hmirror">H-Mirror</button>
            <button class="toggle" data-var="vflip">V-Flip</button>
            <button class="toggle" data-var="lenc">Lens</button>
            <button class="toggle" data-var="dcw">DCW</button>
            <button class="toggle" data-var="bpc">BPC</button>
            <button class="toggle" data-var="wpc">WPC</button>
            <button class="toggle" data-var="raw_gma">Raw GMA</button>
            <button class="toggle" data-var="colorbar">Colorbar</button>
          </div>
        </div>
        <div class="group">
          <h2>Color</h2>
          <select id="special_effect" data-var="special_effect">
            <option value="0">No Effect</option>
            <option value="1">Negative</option>
            <option value="2">Grayscale</option>
            <option value="3">Red Tint</option>
            <option value="4">Green Tint</option>
            <option value="5">Blue Tint</option>
            <option value="6">Sepia</option>
          </select>
          <div style="height:8px"></div>
          <select id="wb_mode" data-var="wb_mode">
            <option value="0">Auto WB</option>
            <option value="1">Sunny</option>
            <option value="2">Cloudy</option>
            <option value="3">Office</option>
            <option value="4">Home</option>
          </select>
          <div style="height:8px"></div>
          <select id="gainceiling" data-var="gainceiling">
            <option value="0">Gain 2x</option>
            <option value="1">Gain 4x</option>
            <option value="2">Gain 8x</option>
            <option value="3">Gain 16x</option>
            <option value="4">Gain 32x</option>
            <option value="5">Gain 64x</option>
            <option value="6">Gain 128x</option>
          </select>
        </div>
      </div>
    </section>
  </main>
  <script>
    const baseHost = location.hostname || '192.168.4.1';
    const streamUrl = `${location.protocol}//${baseHost}:81/stream`;
    const stream = document.getElementById('stream');
    stream.crossOrigin = 'anonymous';
    const statusLine = document.getElementById('status');
    const saveStreamButton = document.getElementById('saveStream');
    const focusCanvas = document.getElementById('focusCanvas');
    const focusState = document.getElementById('focusState');
    let recording = false;
    let focusAssist = false;
    let focusPending = false;
    let intervalRun = null;
    const frameLabels = {
      3: 'HQVGA 240x176',
      5: 'QVGA 320x240',
      6: 'CIF 400x296',
      7: 'HVGA 480x320',
      8: 'VGA 640x480',
      9: 'SVGA 800x600',
      10: 'XGA 1024x768',
      11: 'HD 1280x720',
      12: 'SXGA 1280x1024',
      13: 'UXGA 1600x1200'
    };

    function status(text) {
      statusLine.textContent = text;
    }

    async function setControl(name, value) {
      const response = await fetch(`/control?var=${name}&val=${value}`);
      if (!response.ok) status(`Parameter nicht gesetzt: ${name}`);
      else status(`${name}: ${value}`);
      return response.ok;
    }

    async function loadStatus() {
      const response = await fetch('/status');
      if (!response.ok) return;
      const data = await response.json();
      document.querySelectorAll('[data-var]').forEach((control) => {
        const name = control.dataset.var;
        if (data[name] === undefined) return;
        if (control.type === 'range') {
          control.value = data[name];
          control.nextElementSibling.textContent = data[name];
        } else if (control.tagName === 'SELECT') {
          control.value = data[name];
        } else if (control.classList.contains('toggle')) {
          control.dataset.value = data[name] ? 1 : 0;
          control.classList.toggle('on', !!data[name]);
        }
      });
      const servoPower = document.getElementById('servoPower');
      servoPower.textContent = data.servo_power ? 'Servo Off' : 'Servo On';
      document.getElementById('sdState').textContent = data.sd_ready ? 'bereit' : 'nicht bereit';
      document.getElementById('sdSpace').textContent = data.sd_ready ? `${data.sd_used_mb}/${data.sd_total_mb} MB` : '-';
      document.getElementById('wifiState').textContent = data.wifi_mode || '-';
      document.getElementById('ipState').textContent = data.ip || '-';
      document.getElementById('resState').textContent = frameLabels[data.framesize] || data.framesize;
      document.getElementById('recState').textContent = data.recording ? 'laeuft' : 'aus';
      document.getElementById('fpsState').textContent = Number(data.fps || 0).toFixed(1);
      document.getElementById('exposureState').textContent = data.exposure_reciprocal ? `1/${data.exposure_reciprocal}s` : '-';
      recording = !!data.recording;
      saveStreamButton.classList.toggle('recording', recording);
      saveStreamButton.textContent = recording ? 'stop Stream' : 'save Stream';
    }

    document.getElementById('start').onclick = () => {
      stream.src = `${streamUrl}?t=${Date.now()}`;
      status('MJPEG-Stream laeuft');
    };

    document.getElementById('saveStill').onclick = async () => {
      status('Speichere UXGA Einzelbild...');
      const response = await fetch('/save-still');
      status(await response.text());
      stream.src = `${streamUrl}?t=${Date.now()}`;
    };

    document.getElementById('bestPhoto').onclick = async () => {
      status('Best Photo: Belichtung wird eingemessen...');
      const response = await fetch('/save-still?best=1');
      status(await response.text());
      stream.src = `${streamUrl}?t=${Date.now()}`;
    };

    function sleep(ms) {
      return new Promise(resolve => setTimeout(resolve, ms));
    }

    async function startIntervalCapture(minutes) {
      if (intervalRun && intervalRun.active) {
        status('Intervallaufnahme laeuft bereits');
        return;
      }
      intervalRun = {active: true};
      const delayMs = minutes * 60 * 1000;
      for (let i = 1; i <= 10 && intervalRun.active; i++) {
        status(`Intervall ${minutes} Min: Bild ${i}/10 wird gespeichert...`);
        const response = await fetch('/save-still');
        status(await response.text());
        stream.src = `${streamUrl}?t=${Date.now()}`;
        if (i < 10 && intervalRun.active) {
          status(`Intervall ${minutes} Min: warte auf Bild ${i + 1}/10`);
          await sleep(delayMs);
        }
      }
      if (intervalRun && intervalRun.active) {
        status(`Intervall ${minutes} Min: 10 Bilder fertig`);
      } else {
        status('Intervallaufnahme gestoppt');
      }
      intervalRun = null;
    }

    document.getElementById('interval1').onclick = () => startIntervalCapture(1);
    document.getElementById('interval10').onclick = () => startIntervalCapture(10);
    document.getElementById('interval30').onclick = () => startIntervalCapture(30);
    document.getElementById('intervalStop').onclick = () => {
      if (intervalRun) intervalRun.active = false;
      else status('Keine Intervallaufnahme aktiv');
    };

    saveStreamButton.onclick = async () => {
      recording = !recording;
      const state = recording ? 1 : 0;
      if (recording && !stream.src) stream.src = `${streamUrl}?t=${Date.now()}`;
      const response = await fetch(`/save-stream?state=${state}`);
      status(await response.text());
      saveStreamButton.classList.toggle('recording', recording);
      saveStreamButton.textContent = recording ? 'stop Stream' : 'save Stream';
      if (!response.ok) recording = !recording;
    };

    async function setQuickMode(mode, label) {
      status(`Modus ${label}...`);
      if (await setControl('quick_mode', mode)) {
        stream.src = `${streamUrl}?t=${Date.now()}`;
        await loadStatus();
        status(`Modus aktiv: ${label}`);
      }
    }

    document.getElementById('modePreview').onclick = () => setQuickMode(0, 'Preview');
    document.getElementById('modePhoto').onclick = () => setQuickMode(1, 'Photo');
    document.getElementById('modeLowLight').onclick = () => setQuickMode(2, 'Low light');
    document.getElementById('modeFocus').onclick = async () => {
      focusAssist = !focusAssist;
      document.body.classList.toggle('focus-mode', focusAssist);
      document.getElementById('modeFocus').classList.toggle('recording', focusAssist);
      if (focusAssist) {
        focusState.textContent = 'messe...';
        await setQuickMode(3, 'Focus');
      } else {
        focusState.textContent = 'aus';
        await setQuickMode(0, 'Preview');
      }
    };

    function updateFocusScore() {
      if (!focusAssist || focusPending) return;
      focusPending = true;
      const focusImage = new Image();
      const focusTimeout = setTimeout(() => {
        focusState.textContent = 'warte...';
        focusPending = false;
      }, 2500);
      focusImage.onload = () => {
        clearTimeout(focusTimeout);
        calculateFocusScore(focusImage);
        focusPending = false;
      };
      focusImage.onerror = () => {
        clearTimeout(focusTimeout);
        focusState.textContent = 'n/a';
        focusPending = false;
      };
      focusImage.src = `/capture?focus=1&t=${Date.now()}`;
    }

    function calculateFocusScore(image) {
      const ctx = focusCanvas.getContext('2d', {willReadFrequently: true});
      const w = focusCanvas.width;
      const h = focusCanvas.height;
      try {
        ctx.drawImage(image, 0, 0, w, h);
        const pixels = ctx.getImageData(0, 0, w, h).data;
        let sum = 0;
        let count = 0;
        for (let y = 20; y < h - 20; y += 2) {
          for (let x = 20; x < w - 20; x += 2) {
            const i = (y * w + x) * 4;
            const left = (y * w + x - 1) * 4;
            const right = (y * w + x + 1) * 4;
            const up = ((y - 1) * w + x) * 4;
            const down = ((y + 1) * w + x) * 4;
            const c = pixels[i] * 0.299 + pixels[i + 1] * 0.587 + pixels[i + 2] * 0.114;
            const l = pixels[left] * 0.299 + pixels[left + 1] * 0.587 + pixels[left + 2] * 0.114;
            const r = pixels[right] * 0.299 + pixels[right + 1] * 0.587 + pixels[right + 2] * 0.114;
            const u = pixels[up] * 0.299 + pixels[up + 1] * 0.587 + pixels[up + 2] * 0.114;
            const d = pixels[down] * 0.299 + pixels[down + 1] * 0.587 + pixels[down + 2] * 0.114;
            sum += Math.abs((4 * c) - l - r - u - d);
            count++;
          }
        }
        focusState.textContent = Math.round(sum / Math.max(count, 1));
      } catch (e) {
        focusState.textContent = 'n/a';
      }
    }

    document.querySelectorAll('input[type=range][data-var]').forEach((control) => {
      control.oninput = () => control.nextElementSibling.textContent = control.value;
      control.onchange = () => setControl(control.dataset.var, control.value);
    });

    document.querySelectorAll('select[data-var]').forEach((control) => {
      control.onchange = async () => {
        await setControl(control.dataset.var, control.value);
        if (control.dataset.var === 'framesize') stream.src = `${streamUrl}?t=${Date.now()}`;
      };
    });

    document.querySelectorAll('button.toggle[data-var]').forEach((button) => {
      button.onclick = async () => {
        const next = button.dataset.value === '1' ? 0 : 1;
        if (await setControl(button.dataset.var, next)) {
          button.dataset.value = next;
          button.classList.toggle('on', next === 1);
          if (button.id === 'servoPower') button.textContent = next ? 'Servo Off' : 'Servo On';
        }
      };
    });

    document.getElementById('servoCenter').onclick = async () => {
      await setControl('pan_angle', 90);
      await setControl('tilt_angle', 90);
      await loadStatus();
    };

    document.getElementById('servoLeft').onclick = async () => {
      await setControl('pan_angle', 0);
      await loadStatus();
    };

    document.getElementById('servoRight').onclick = async () => {
      await setControl('pan_angle', 180);
      await loadStatus();
    };

    document.getElementById('servoUp').onclick = async () => {
      await setControl('tilt_angle', 0);
      await loadStatus();
    };

    document.getElementById('servoDown').onclick = async () => {
      await setControl('tilt_angle', 180);
      await loadStatus();
    };

    document.getElementById('servoSave').onclick = async () => {
      if (await setControl('servo_save', 1)) {
        await loadStatus();
        status('Servoposition gespeichert');
      }
    };

    document.getElementById('servoGotoSaved').onclick = async () => {
      if (await setControl('servo_goto_saved', 1)) {
        await loadStatus();
        status('Gespeicherte Servoposition langsam eingestellt');
      }
    };

    document.getElementById('servoTestCenter').onclick = async () => {
      await setControl('pan_angle', 90);
      await setControl('tilt_angle', 90);
      await loadStatus();
    };

    document.getElementById('servoTestPanMin').onclick = async () => {
      const value = document.getElementById('servo_pan_min').value;
      await setControl('pan_angle', value);
      await loadStatus();
    };

    document.getElementById('servoTestPanMax').onclick = async () => {
      const value = document.getElementById('servo_pan_max').value;
      await setControl('pan_angle', value);
      await loadStatus();
    };

    document.getElementById('servoTestTiltMin').onclick = async () => {
      const value = document.getElementById('servo_tilt_min').value;
      await setControl('tilt_angle', value);
      await loadStatus();
    };

    document.getElementById('servoTestTiltMax').onclick = async () => {
      const value = document.getElementById('servo_tilt_max').value;
      await setControl('tilt_angle', value);
      await loadStatus();
    };

    document.getElementById('servoCalReset').onclick = async () => {
      if (await setControl('servo_cal_reset', 1)) {
        await loadStatus();
        status('Servo-Kalibrierung zurueckgesetzt');
      }
    };

    stream.src = `${streamUrl}?t=${Date.now()}`;
    loadStatus();
    setInterval(loadStatus, 1000);
    setInterval(updateFocusScore, 700);
  </script>
</body>
</html>
)rawliteral";

typedef struct {
  size_t size;   //number of values used for filtering
  size_t index;  //current value index
  size_t count;  //value count
  int sum;
  int *values;  //array to be filled with values
} ra_filter_t;

static ra_filter_t ra_filter;

static ra_filter_t *ra_filter_init(ra_filter_t *filter, size_t sample_size) {
  memset(filter, 0, sizeof(ra_filter_t));

  filter->values = (int *)malloc(sample_size * sizeof(int));
  if (!filter->values) {
    return NULL;
  }
  memset(filter->values, 0, sample_size * sizeof(int));

  filter->size = sample_size;
  return filter;
}

static uint32_t servo_pulse_from_angle(int angle) {
  // Rechnet einen logischen Winkel in eine PWM-Pulsbreite um.
  // Die meisten Hobby-Servos erwarten 50 Hz und grob 500-2500 us. Dieses
  // Projekt nutzt die engeren Grenzen aus board_config.h, damit die Servos
  // mechanisch nicht zu hart an Anschlaege fahren.
  const int constrained = angle < SERVO_MIN_ANGLE ? SERVO_MIN_ANGLE : (angle > SERVO_MAX_ANGLE ? SERVO_MAX_ANGLE : angle);
  const int angleRange = SERVO_MAX_ANGLE - SERVO_MIN_ANGLE;
  if (angleRange <= 0) {
    return SERVO_MIN_US;
  }
  return SERVO_MIN_US + ((SERVO_MAX_US - SERVO_MIN_US) * (constrained - SERVO_MIN_ANGLE)) / angleRange;
}

static int clamp_int_value(int value, int minValue, int maxValue) {
  return value < minValue ? minValue : (value > maxValue ? maxValue : value);
}

static int clamp_servo_offset(int offset) {
  return clamp_int_value(offset, -30, 30);
}

static void normalize_servo_calibration() {
#if PAN_TILT_ENABLED
  // Kalibrierwerte koennen aus einer aelteren Firmware im Flash stehen.
  // Deshalb werden sie bei jedem Laden/Benutzen auf gueltige Grenzen geklemmt.
  servoPanOffset = clamp_servo_offset(servoPanOffset);
  servoTiltOffset = clamp_servo_offset(servoTiltOffset);
  servoPanMin = clamp_int_value(servoPanMin, SERVO_PAN_MIN_ANGLE, SERVO_START_ANGLE);
  servoPanMax = clamp_int_value(servoPanMax, SERVO_START_ANGLE, SERVO_PAN_MAX_ANGLE);
  servoTiltMin = clamp_int_value(servoTiltMin, SERVO_TILT_MIN_ANGLE, SERVO_START_ANGLE);
  servoTiltMax = clamp_int_value(servoTiltMax, SERVO_START_ANGLE, SERVO_TILT_MAX_ANGLE);
#endif
}

static int clamp_servo_channel_angle(int channel, int angle) {
#if PAN_TILT_ENABLED
  normalize_servo_calibration();
  if (channel == 0) {
    return clamp_int_value(angle, servoPanMin, servoPanMax);
  }
  return clamp_int_value(angle, servoTiltMin, servoTiltMax);
#else
  return angle;
#endif
}

static uint32_t servo_pulse_from_channel_angle(int channel, int angle) {
#if PAN_TILT_ENABLED
  const int limited = clamp_servo_channel_angle(channel, angle);
  const int offset = channel == 0 ? servoPanOffset : servoTiltOffset;
  return servo_pulse_from_angle(limited + offset);
#else
  return servo_pulse_from_angle(angle);
#endif
}

static float servo_duty_percent_from_angle(int angle) {
  return (servo_pulse_from_angle(angle) * 100.0f) / 20000.0f;
}

static void write_servo_angle(int channel, int angle) {
#if PAN_TILT_ENABLED
  if (!servoPwmInitialized) {
    return;
  }
  const mcpwm_timer_t timer = channel == 0 ? MCPWM_TIMER_0 : MCPWM_TIMER_1;
  mcpwm_set_duty_in_us(MCPWM_UNIT_0, timer, MCPWM_OPR_A, servo_pulse_from_channel_angle(channel, angle));
#endif
}

static int clamp_servo_angle(int angle) {
  return angle < SERVO_MIN_ANGLE ? SERVO_MIN_ANGLE : (angle > SERVO_MAX_ANGLE ? SERVO_MAX_ANGLE : angle);
}

static int clamp_servo_delay(int delayMs) {
  return delayMs < SERVO_MIN_STEP_DELAY_MS ? SERVO_MIN_STEP_DELAY_MS : (delayMs > SERVO_MAX_STEP_DELAY_MS ? SERVO_MAX_STEP_DELAY_MS : delayMs);
}

static void init_servo_pwm_if_needed() {
#if PAN_TILT_ENABLED
  if (servoPwmInitialized) {
    return;
  }

  mcpwm_config_t servo_pwm_config = {};
  servo_pwm_config.frequency = 50;
  servo_pwm_config.cmpr_a = servo_duty_percent_from_angle(SERVO_START_ANGLE);
  servo_pwm_config.cmpr_b = 0;
  servo_pwm_config.counter_mode = MCPWM_UP_COUNTER;
  servo_pwm_config.duty_mode = MCPWM_DUTY_MODE_0;
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &servo_pwm_config);
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_1, &servo_pwm_config);
  servoPwmInitialized = true;
#endif
}

static bool servo_channel_attached(int channel) {
  return channel == 0 ? servoPanAttached : servoTiltAttached;
}

static bool servo_channel_position_known(int channel) {
  return channel == 0 ? servoPanPositionKnown : servoTiltPositionKnown;
}

static void set_servo_channel_position_known(int channel, bool known) {
  if (channel == 0) {
    servoPanPositionKnown = known;
  } else {
    servoTiltPositionKnown = known;
  }
}

static void attach_servo_channel_if_needed(int channel, int angle) {
#if PAN_TILT_ENABLED
  // PWM wird erst beim ersten Bewegungsbefehl an den GPIO gehangen. Dadurch
  // bleiben die Servos nach dem Einschalten ruhig, bis "Servo On" oder eine
  // konkrete Bewegung ausgefuehrt wird.
  init_servo_pwm_if_needed();
  write_servo_angle(channel, angle);
  if (channel == 0) {
    if (!servoPanAttached) {
      mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, SERVO_PAN_PIN);
      servoPanAttached = true;
    }
    mcpwm_start(MCPWM_UNIT_0, MCPWM_TIMER_0);
  } else {
    if (!servoTiltAttached) {
      mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, SERVO_TILT_PIN);
      servoTiltAttached = true;
    }
    mcpwm_start(MCPWM_UNIT_0, MCPWM_TIMER_1);
  }
  write_servo_angle(channel, angle);
#endif
}

static void detach_servo_channel(int channel) {
#if PAN_TILT_ENABLED
  if (!servoPwmInitialized) {
    return;
  }
  if (channel == 0) {
    mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);
    pinMode(SERVO_PAN_PIN, OUTPUT);
    digitalWrite(SERVO_PAN_PIN, LOW);
    servoPanAttached = false;
  } else {
    mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_1);
    pinMode(SERVO_TILT_PIN, OUTPUT);
    digitalWrite(SERVO_TILT_PIN, LOW);
    servoTiltAttached = false;
  }
#endif
}

static void release_servo_channel_after_move(int channel) {
#if PAN_TILT_ENABLED
  // Optionales Loslassen nach der Bewegung. Bei 0 bleibt PWM aktiv und der
  // Servo haelt aktiv. Bei >0 wird PWM nach kurzer Zeit getrennt; das kann
  // Zittern reduzieren, aber unter Last kann der Servo dann nachgeben.
#if SERVO_RELEASE_AFTER_MOVE_MS > 0
  vTaskDelay(SERVO_RELEASE_AFTER_MOVE_MS / portTICK_PERIOD_MS);
  detach_servo_channel(channel);
#endif
#endif
}

static void set_servo_power(bool enabled) {
#if PAN_TILT_ENABLED
  // "Servo Off" schaltet nur das Signal ab, nicht die externe Versorgung.
  // Deshalb ist eine gemeinsame Masse zwischen ESP32 und Servoversorgung
  // weiterhin notwendig.
  servoPowerEnabled = enabled;
  if (enabled) {
    return;
  } else {
    detach_servo_channel(0);
    detach_servo_channel(1);
    servoPanPositionKnown = false;
    servoTiltPositionKnown = false;
  }
#else
  servoPowerEnabled = false;
#endif
}

static void ramp_servo_angle(int channel, int *current_angle, int target_angle, int delayMs = SERVO_STEP_DELAY_MS) {
#if PAN_TILT_ENABLED
  // Faehrt eine Achse in kleinen Schritten an. Das ist schonender fuer MG995
  // und SG90 als ein direkter Sprung, weil Stromspitzen und Ruckeln kleiner
  // werden. Die Rueckfahrgeschwindigkeit kommt aus dem Web-Schieber.
  target_angle = clamp_servo_channel_angle(channel, target_angle);
  if (!servoPowerEnabled) {
    servoPowerEnabled = true;
  }
  if (!servo_channel_attached(channel)) {
    set_servo_power(true);
    if (servo_channel_position_known(channel)) {
      attach_servo_channel_if_needed(channel, clamp_servo_channel_angle(channel, *current_angle));
      vTaskDelay(80 / portTICK_PERIOD_MS);
    } else {
      *current_angle = target_angle;
      attach_servo_channel_if_needed(channel, target_angle);
      set_servo_channel_position_known(channel, true);
      release_servo_channel_after_move(channel);
      return;
    }
  }
  delayMs = clamp_servo_delay(delayMs);
  int current = clamp_servo_channel_angle(channel, *current_angle);
  int delta = target_angle - current;
  if (abs(delta) <= SERVO_DEADBAND_DEGREES) {
    *current_angle = target_angle;
    attach_servo_channel_if_needed(channel, target_angle);
    write_servo_angle(channel, target_angle);
    set_servo_channel_position_known(channel, true);
    release_servo_channel_after_move(channel);
    return;
  }

  const int direction = delta > 0 ? 1 : -1;
  while (current != target_angle) {
    current += direction * SERVO_STEP_DEGREES;
    if ((direction > 0 && current > target_angle) || (direction < 0 && current < target_angle)) {
      current = target_angle;
    }
    write_servo_angle(channel, current);
    vTaskDelay(delayMs / portTICK_PERIOD_MS);
  }
  *current_angle = target_angle;
  set_servo_channel_position_known(channel, true);
  release_servo_channel_after_move(channel);
#endif
}

static void move_pan_tilt(int pan, int tilt) {
#if PAN_TILT_ENABLED
  if (!servoPowerEnabled) {
    set_servo_power(true);
  }
  panAngle = clamp_servo_channel_angle(0, pan);
  tiltAngle = clamp_servo_channel_angle(1, tilt);
  attach_servo_channel_if_needed(0, panAngle);
  attach_servo_channel_if_needed(1, tiltAngle);
  write_servo_angle(0, panAngle);
  write_servo_angle(1, tiltAngle);
  servoPanPositionKnown = true;
  servoTiltPositionKnown = true;
  release_servo_channel_after_move(0);
  release_servo_channel_after_move(1);
#endif
}

static void load_saved_servo_position() {
#if PAN_TILT_ENABLED
  // Preferences ist ein kleiner Flash-Speicherbereich des ESP32. Hier liegen
  // gespeicherte Pan/Tilt-Position, Geschwindigkeit und Kalibriergrenzen.
  if (servoPrefs.begin("pan_tilt", false)) {
    servoStepDelayMs = clamp_servo_delay(servoPrefs.getInt("delay", SERVO_STEP_DELAY_MS));
    servoPanOffset = clamp_servo_offset(servoPrefs.getInt("pan_offset", 0));
    servoTiltOffset = clamp_servo_offset(servoPrefs.getInt("tilt_offset", 0));
    servoPanMin = servoPrefs.getInt("pan_min", SERVO_PAN_MIN_ANGLE);
    servoPanMax = servoPrefs.getInt("pan_max", SERVO_PAN_MAX_ANGLE);
    servoTiltMin = servoPrefs.getInt("tilt_min", SERVO_TILT_MIN_ANGLE);
    servoTiltMax = servoPrefs.getInt("tilt_max", SERVO_TILT_MAX_ANGLE);
    normalize_servo_calibration();
    savedPanAngle = clamp_servo_channel_angle(0, servoPrefs.getInt("pan", SERVO_START_ANGLE));
    savedTiltAngle = clamp_servo_channel_angle(1, servoPrefs.getInt("tilt", SERVO_START_ANGLE));
    servoPrefs.end();
  }
#endif
}

static void save_current_servo_position() {
#if PAN_TILT_ENABLED
  savedPanAngle = clamp_servo_channel_angle(0, panAngle);
  savedTiltAngle = clamp_servo_channel_angle(1, tiltAngle);
  if (servoPrefs.begin("pan_tilt", false)) {
    servoPrefs.putInt("pan", savedPanAngle);
    servoPrefs.putInt("tilt", savedTiltAngle);
    servoPrefs.putInt("delay", servoStepDelayMs);
    servoPrefs.end();
  }
#endif
}

static void save_servo_delay() {
#if PAN_TILT_ENABLED
  if (servoPrefs.begin("pan_tilt", false)) {
    servoPrefs.putInt("delay", servoStepDelayMs);
    servoPrefs.end();
  }
#endif
}

static void save_servo_calibration() {
#if PAN_TILT_ENABLED
  normalize_servo_calibration();
  panAngle = clamp_servo_channel_angle(0, panAngle);
  tiltAngle = clamp_servo_channel_angle(1, tiltAngle);
  savedPanAngle = clamp_servo_channel_angle(0, savedPanAngle);
  savedTiltAngle = clamp_servo_channel_angle(1, savedTiltAngle);
  if (servoPrefs.begin("pan_tilt", false)) {
    servoPrefs.putInt("pan_offset", servoPanOffset);
    servoPrefs.putInt("tilt_offset", servoTiltOffset);
    servoPrefs.putInt("pan_min", servoPanMin);
    servoPrefs.putInt("pan_max", servoPanMax);
    servoPrefs.putInt("tilt_min", servoTiltMin);
    servoPrefs.putInt("tilt_max", servoTiltMax);
    servoPrefs.end();
  }
#endif
}

static void reset_servo_calibration() {
#if PAN_TILT_ENABLED
  // Setzt nur die Servo-Kalibrierung zurueck. Die mechanische Montage wird
  // dadurch nicht veraendert; danach muss die Anlage ggf. neu angefahren und
  // die gewuenschte Position wieder gespeichert werden.
  servoPanOffset = 0;
  servoTiltOffset = 0;
  servoPanMin = SERVO_PAN_MIN_ANGLE;
  servoPanMax = SERVO_PAN_MAX_ANGLE;
  servoTiltMin = SERVO_TILT_MIN_ANGLE;
  servoTiltMax = SERVO_TILT_MAX_ANGLE;
  panAngle = SERVO_START_ANGLE;
  tiltAngle = SERVO_START_ANGLE;
  savedPanAngle = SERVO_START_ANGLE;
  savedTiltAngle = SERVO_START_ANGLE;
  save_servo_calibration();
#endif
}

void initPanTilt() {
#if PAN_TILT_ENABLED
  panAngle = clamp_servo_angle(SERVO_START_ANGLE);
  tiltAngle = clamp_servo_angle(SERVO_START_ANGLE);
  servoPowerEnabled = false;
  servoPanAttached = false;
  servoTiltAttached = false;
  servoPanPositionKnown = false;
  servoTiltPositionKnown = false;
  servoPwmInitialized = false;
  load_saved_servo_position();

#if SERVO_BOOT_TEST
  set_servo_power(true);
  vTaskDelay(400 / portTICK_PERIOD_MS);
  move_pan_tilt(60, 60);
  vTaskDelay(400 / portTICK_PERIOD_MS);
  move_pan_tilt(120, 120);
  vTaskDelay(400 / portTICK_PERIOD_MS);
  move_pan_tilt(SERVO_START_ANGLE, SERVO_START_ANGLE);
#endif
  log_i("Pan/Tilt servos initialized on GPIO %d and GPIO %d", SERVO_PAN_PIN, SERVO_TILT_PIN);
#else
  log_i("Pan/Tilt servos disabled");
#endif
}

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
static int ra_filter_run(ra_filter_t *filter, int value) {
  if (!filter->values) {
    return value;
  }
  filter->sum -= filter->values[filter->index];
  filter->values[filter->index] = value;
  filter->sum += filter->values[filter->index];
  filter->index++;
  filter->index = filter->index % filter->size;
  if (filter->count < filter->size) {
    filter->count++;
  }
  return filter->sum / filter->count;
}
#endif

#if defined(LED_GPIO_NUM)
void enable_led(bool en) {  // Turn LED On or Off
  int duty = en ? led_duty : 0;
  if (en && isStreaming && (led_duty > CONFIG_LED_MAX_INTENSITY)) {
    duty = CONFIG_LED_MAX_INTENSITY;
  }
  ledcWrite(LED_GPIO_NUM, duty);
  //ledc_set_duty(CONFIG_LED_LEDC_SPEED_MODE, CONFIG_LED_LEDC_CHANNEL, duty);
  //ledc_update_duty(CONFIG_LED_LEDC_SPEED_MODE, CONFIG_LED_LEDC_CHANNEL);
  log_i("Set LED intensity to %d", duty);
}
#endif

static esp_err_t bmp_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  uint64_t fr_start = esp_timer_get_time();
#endif
  fb = esp_camera_fb_get();
  if (!fb) {
    log_e("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/x-windows-bmp");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.bmp");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char ts[32];
  snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

  uint8_t *buf = NULL;
  size_t buf_len = 0;
  bool converted = frame2bmp(fb, &buf, &buf_len);
  esp_camera_fb_return(fb);
  if (!converted) {
    log_e("BMP Conversion failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  res = httpd_resp_send(req, (const char *)buf, buf_len);
  free(buf);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  uint64_t fr_end = esp_timer_get_time();
#endif
  log_i("BMP: %llums, %uB", (uint64_t)((fr_end - fr_start) / 1000), buf_len);
  return res;
}

static size_t jpg_encode_stream(void *arg, size_t index, const void *data, size_t len) {
  jpg_chunking_t *j = (jpg_chunking_t *)arg;
  if (!index) {
    j->len = 0;
  }
  if (httpd_resp_send_chunk(j->req, (const char *)data, len) != ESP_OK) {
    return 0;
  }
  j->len += len;
  return len;
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_start = esp_timer_get_time();
#endif

  if (!lock_camera(pdMS_TO_TICKS(2000))) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "Kamera ist beschaeftigt");
  }

#if defined(LED_GPIO_NUM)
  enable_led(true);
  vTaskDelay(150 / portTICK_PERIOD_MS);  // The LED needs to be turned on ~150ms before the call to esp_camera_fb_get()
  fb = esp_camera_fb_get();              // or it won't be visible in the frame. A better way to do this is needed.
  enable_led(false);
#else
  fb = esp_camera_fb_get();
#endif

  if (!fb) {
    unlock_camera();
    log_e("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char ts[32];
  snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  size_t fb_len = 0;
#endif
  if (fb->format == PIXFORMAT_JPEG) {
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    fb_len = fb->len;
#endif
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  } else {
    jpg_chunking_t jchunk = {req, 0};
    res = frame2jpg_cb(fb, 80, jpg_encode_stream, &jchunk) ? ESP_OK : ESP_FAIL;
    httpd_resp_send_chunk(req, NULL, 0);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    fb_len = jchunk.len;
#endif
  }
  esp_camera_fb_return(fb);
  unlock_camera();
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_end = esp_timer_get_time();
#endif
  log_i("JPG: %uB %ums", (uint32_t)(fb_len), (uint32_t)((fr_end - fr_start) / 1000));
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  struct timeval _timestamp;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t *_jpg_buf = NULL;
  char *part_buf[128];

  static int64_t last_frame = 0;
  if (!last_frame) {
    last_frame = esp_timer_get_time();
  }

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) {
    return res;
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Framerate", "60");

#if defined(LED_GPIO_NUM)
  isStreaming = true;
  enable_led(true);
#endif

  while (true) {
    if (!lock_camera(pdMS_TO_TICKS(2000))) {
      log_e("Camera lock timeout");
      res = ESP_FAIL;
      break;
    }

    fb = esp_camera_fb_get();
    if (!fb) {
      log_e("Camera capture failed");
      res = ESP_FAIL;
    } else {
      _timestamp.tv_sec = fb->timestamp.tv_sec;
      _timestamp.tv_usec = fb->timestamp.tv_usec;
      if (fb->format != PIXFORMAT_JPEG) {
        bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
        esp_camera_fb_return(fb);
        fb = NULL;
        if (!jpeg_converted) {
          log_e("JPEG compression failed");
          res = ESP_FAIL;
        }
      } else {
        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;
      }
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (res == ESP_OK) {
      size_t hlen = snprintf((char *)part_buf, 128, _STREAM_PART, _jpg_buf_len, _timestamp.tv_sec, _timestamp.tv_usec);
      res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    }
    if (res == ESP_OK && saveStreamEnabled && streamFile) {
      size_t hlen = snprintf((char *)part_buf, 128, _STREAM_PART, _jpg_buf_len, _timestamp.tv_sec, _timestamp.tv_usec);
      streamFile.write((const uint8_t *)_STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
      streamFile.write((const uint8_t *)part_buf, hlen);
      streamFile.write(_jpg_buf, _jpg_buf_len);
      streamFile.flush();
    }
    if (fb) {
      esp_camera_fb_return(fb);
      fb = NULL;
      _jpg_buf = NULL;
    } else if (_jpg_buf) {
      free(_jpg_buf);
      _jpg_buf = NULL;
    }
    unlock_camera();
    if (res != ESP_OK) {
      log_e("Send frame failed");
      break;
    }
    int64_t fr_end = esp_timer_get_time();

    int64_t frame_time = fr_end - last_frame;
    last_frame = fr_end;

    frame_time /= 1000;
    if (frame_time > 0) {
      streamFps = 1000.0f / (float)frame_time;
    }
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    uint32_t avg_frame_time = ra_filter_run(&ra_filter, frame_time);
#endif
    log_i(
      "MJPG: %uB %ums (%.1ffps), AVG: %ums (%.1ffps)", (uint32_t)(_jpg_buf_len), (uint32_t)frame_time, 1000.0 / (uint32_t)frame_time, avg_frame_time,
      1000.0 / avg_frame_time
    );
  }

#if defined(LED_GPIO_NUM)
  isStreaming = false;
  enable_led(false);
#endif

  return res;
}

static esp_err_t parse_get(httpd_req_t *req, char **obuf) {
  char *buf = NULL;
  size_t buf_len = 0;

  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *)malloc(buf_len);
    if (!buf) {
      httpd_resp_send_500(req);
      return ESP_FAIL;
    }
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
      *obuf = buf;
      return ESP_OK;
    }
    free(buf);
  }
  httpd_resp_send_404(req);
  return ESP_FAIL;
}

void initSdCard() {
  // SD_MMC wird im 1-Bit-Modus gestartet. Das ist langsamer als 4-Bit, braucht
  // aber weniger Leitungen und war in diesem Aufbau stabiler. Die eigentlichen
  // Pins stehen in board_config.h.
#if defined(SD_MMC_CLK) && defined(SD_MMC_CMD) && defined(SD_MMC_D0)
  SD_MMC.setPins(SD_MMC_CLK, SD_MMC_CMD, SD_MMC_D0);
#endif

  sdCardReady = SD_MMC.begin(SD_CARD_MOUNT_POINT, SD_CARD_1BIT_MODE, SD_CARD_FORMAT_IF_MOUNT_FAILED, SDMMC_FREQ_DEFAULT, SD_CARD_MAX_OPEN_FILES);
  if (!sdCardReady || SD_MMC.cardType() == CARD_NONE) {
    sdCardReady = false;
    log_e("SD card mount failed");
    return;
  }

  SD_MMC.mkdir("/Download");
  SD_MMC.mkdir("/still");
  SD_MMC.mkdir("/stream");
  log_i("SD card ready: %lluMB", SD_MMC.cardSize() / (1024 * 1024));
}

static bool write_jpeg_file(const char *path, const uint8_t *buf, size_t len) {
  // Schreibt ein JPEG auf die SD-Karte. Wenn die Daten wie ein JPEG beginnen
  // (Startmarker FF D8), wird direkt danach ein kleines EXIF-Segment eingefuegt.
  // Aktuell steht die EXIF-Orientierung auf "normal/Querformat" (Orientation 1).
  // Der ESP32 muss dadurch keine Pixel drehen, was fuer UXGA viel zu teuer waere.
  File file = SD_MMC.open(path, FILE_WRITE);
  if (!file) {
    return false;
  }

  static const uint8_t exifLandscape[] = {
    0xFF, 0xE1, 0x00, 0x22,
    'E', 'x', 'i', 'f', 0x00, 0x00,
    'I', 'I', 0x2A, 0x00,
    0x08, 0x00, 0x00, 0x00,
    0x01, 0x00,
    0x12, 0x01,
    0x03, 0x00,
    0x01, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00
  };

  size_t written = 0;
  if (len >= 2 && buf[0] == 0xFF && buf[1] == 0xD8) {
    written += file.write(buf, 2);
    written += file.write(exifLandscape, sizeof(exifLandscape));
    written += file.write(buf + 2, len - 2);
    file.close();
    return written == len + sizeof(exifLandscape);
  }

  written = file.write(buf, len);
  file.close();
  return written == len;
}

static void make_timestamp_name(char *buf, size_t len, const char *prefix, const char *ext) {
  // Dateiname mit Datum/Uhrzeit, sobald NTP eine echte Zeit geliefert hat.
  // Ohne gueltige Uhrzeit wird millis() benutzt, damit trotzdem keine Namen
  // kollidieren.
  time_t now = time(nullptr);
  struct tm timeinfo;
  if (now > 1700000000 && localtime_r(&now, &timeinfo)) {
    snprintf(buf, len, "%s_%04d%02d%02d_%02d%02d%02d.%s", prefix, timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
             timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec, ext);
    return;
  }
  snprintf(buf, len, "%s_%lu.%s", prefix, (unsigned long)millis(), ext);
}

static void make_download_folder(char *buf, size_t len) {
  // Tagesordner fuer gespeicherte Bilder. So sammeln sich Fotos unter
  // /Download/YYYYMMDD. Wenn keine Uhrzeit bekannt ist, landet alles in
  // /Download/recent.
  time_t now = time(nullptr);
  struct tm timeinfo;
  if (now > 1700000000 && localtime_r(&now, &timeinfo)) {
    snprintf(buf, len, "/Download/%04d%02d%02d", timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday);
    return;
  }
  snprintf(buf, len, "/Download/recent");
}

static void make_download_path(char *path, size_t pathLen, const char *filename) {
  char folder[32];
  make_download_folder(folder, sizeof(folder));
  SD_MMC.mkdir(folder);
  snprintf(path, pathLen, "%s/%s", folder, filename);
}

static void restore_camera_settings(sensor_t *s, framesize_t frameSize, int quality, int brightness, int contrast, int saturation,
                                    int sharpness, int denoise, int aeLevel, int gainCeiling) {
  s->set_framesize(s, frameSize);
  s->set_quality(s, quality);
  s->set_brightness(s, brightness);
  s->set_contrast(s, contrast);
  s->set_saturation(s, saturation);
  s->set_sharpness(s, sharpness);
  s->set_denoise(s, denoise);
  s->set_ae_level(s, aeLevel);
  s->set_gainceiling(s, (gainceiling_t)gainCeiling);
}

static esp_err_t restart_camera_for_frame(framesize_t frameSize, int quality) {
  // Umschalten der Kamera-Aufloesung durch Neuinitialisierung. Das ist fuer
  // UXGA-Speichern stabiler als ein reines set_framesize() im laufenden Stream.
  esp_camera_deinit();
  vTaskDelay(150 / portTICK_PERIOD_MS);
  camera_config_t nextConfig = config;
  nextConfig.frame_size = frameSize;
  nextConfig.jpeg_quality = quality;
  nextConfig.pixel_format = PIXFORMAT_JPEG;
  nextConfig.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  nextConfig.fb_count = frameSize == STILL_SAVE_FRAME_SIZE ? 1 : (psramFound() ? 2 : 1);
  nextConfig.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t err = esp_camera_init(&nextConfig);
  if (err == ESP_OK) {
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      s->set_framesize(s, frameSize);
      s->set_quality(s, quality);
    }
  }
  return err;
}

static esp_err_t save_still_handler(httpd_req_t *req) {
  // Speichert ein Einzelbild auf SD. Fuer normale Fotos wird kurz auf UXGA
  // geschaltet, danach wieder zurueck auf die Stream-Aufloesung. "best=1"
  // wartet laenger und verwirft mehr Frames, damit Belichtung/Autogain ruhiger
  // werden.
  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  if (!sdCardReady) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "SD-Karte nicht bereit");
  }

  if (!lock_camera(pdMS_TO_TICKS(5000))) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "Kamera ist beschaeftigt, bitte Stream kurz stoppen und erneut speichern");
  }

  char *query = NULL;
  bool bestPhoto = false;
  bool liveStill = false;
  size_t queryLen = httpd_req_get_url_query_len(req) + 1;
  if (queryLen > 1) {
    query = (char *)malloc(queryLen);
  }
  if (query && httpd_req_get_url_query_str(req, query, queryLen) == ESP_OK) {
    bestPhoto = parse_get_var(query, "best", 0) == 1;
    liveStill = parse_get_var(query, "live", 0) == 1;
  }
  if (query) {
    free(query);
  }

  sensor_t *s = esp_camera_sensor_get();

  if (liveStill) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      unlock_camera();
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "Livebild konnte nicht aufgenommen werden");
    }

    uint8_t *jpg_buf = NULL;
    size_t jpg_len = 0;
    const uint8_t *write_buf = fb->buf;
    size_t write_len = fb->len;
    const uint16_t savedWidth = fb->width;
    const uint16_t savedHeight = fb->height;

    if (fb->format != PIXFORMAT_JPEG) {
      if (!frame2jpg(fb, STREAM_JPEG_QUALITY, &jpg_buf, &jpg_len)) {
        esp_camera_fb_return(fb);
        unlock_camera();
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "Livebild-JPEG-Konvertierung fehlgeschlagen");
      }
      write_buf = jpg_buf;
      write_len = jpg_len;
    }

    char filename[48];
    char path[96];
    make_timestamp_name(filename, sizeof(filename), "live", "jpg");
    make_download_path(path, sizeof(path), filename);
    bool ok = write_jpeg_file(path, write_buf, write_len);

    if (jpg_buf) {
      free(jpg_buf);
    }
    esp_camera_fb_return(fb);
    unlock_camera();

    if (!ok) {
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "Livebild speichern fehlgeschlagen");
    }
    remember_saved_image(path, path, savedWidth, savedHeight, write_len);
    char response[140];
    snprintf(response, sizeof(response), "Livebild gespeichert: %s (%ux%u, %u Bytes)", path, savedWidth, savedHeight, (unsigned int)write_len);
    return httpd_resp_sendstr(req, response);
  }

  const framesize_t previousFrameSize = (framesize_t)s->status.framesize;
  const int previousQuality = s->status.quality;
  const int previousBrightness = s->status.brightness;
  const int previousContrast = s->status.contrast;
  const int previousSaturation = s->status.saturation;
  const int previousSharpness = s->status.sharpness;
  const int previousDenoise = s->status.denoise;
  const int previousAeLevel = s->status.ae_level;
  const int previousGainCeiling = s->status.gainceiling;
  bool restoreCamera = false;
  bool highResActive = false;

  saveStreamEnabled = false;
  if (streamFile) {
    streamFile.flush();
    streamFile.close();
  }

  char previewPath[96] = "";
  camera_fb_t *previewFb = esp_camera_fb_get();
  if (previewFb) {
    uint8_t *previewJpg = NULL;
    size_t previewJpgLen = 0;
    const uint8_t *previewBuf = previewFb->buf;
    size_t previewLen = previewFb->len;
    if (previewFb->format != PIXFORMAT_JPEG) {
      if (frame2jpg(previewFb, STREAM_JPEG_QUALITY, &previewJpg, &previewJpgLen)) {
        previewBuf = previewJpg;
        previewLen = previewJpgLen;
      } else {
        previewBuf = NULL;
        previewLen = 0;
      }
    }
    if (previewBuf && previewLen > 0) {
      char previewName[48];
      make_timestamp_name(previewName, sizeof(previewName), "preview", "jpg");
      make_download_path(previewPath, sizeof(previewPath), previewName);
      if (!write_jpeg_file(previewPath, previewBuf, previewLen)) {
        previewPath[0] = 0;
      }
    }
    if (previewJpg) {
      free(previewJpg);
    }
    esp_camera_fb_return(previewFb);
  }

  esp_err_t camErr = restart_camera_for_frame(STILL_SAVE_FRAME_SIZE, STILL_SAVE_QUALITY);
  if (camErr != ESP_OK) {
    restart_camera_for_frame(previousFrameSize, previousQuality);
    s = esp_camera_sensor_get();
    if (s) {
      restore_camera_settings(s, previousFrameSize, previousQuality, previousBrightness, previousContrast, previousSaturation,
                              previousSharpness, previousDenoise, previousAeLevel, previousGainCeiling);
    }
    unlock_camera();
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "Kamera konnte nicht im UXGA-Fotomodus neu gestartet werden");
  }

  s = esp_camera_sensor_get();
  if (!s) {
    restart_camera_for_frame(previousFrameSize, previousQuality);
    unlock_camera();
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "Kamera-Sensor nach UXGA-Neustart nicht erreichbar");
  }

  s->set_quality(s, STILL_SAVE_QUALITY);
  s->set_brightness(s, 0);
  s->set_contrast(s, 1);
  s->set_saturation(s, 1);
  s->set_sharpness(s, 1);
  s->set_denoise(s, 1);
  s->set_exposure_ctrl(s, 1);
  s->set_gain_ctrl(s, 1);
  s->set_aec2(s, 1);
  s->set_ae_level(s, 0);
  s->set_gainceiling(s, GAINCEILING_4X);
  restoreCamera = true;

  if (s->status.framesize != STILL_SAVE_FRAME_SIZE) {
    char message[128];
    snprintf(message, sizeof(message), "UXGA konnte nicht aktiviert werden, Sensor meldet Framesize %u", s->status.framesize);
    restart_camera_for_frame(previousFrameSize, previousQuality);
    s = esp_camera_sensor_get();
    if (s) {
      restore_camera_settings(s, previousFrameSize, previousQuality, previousBrightness, previousContrast, previousSaturation,
                              previousSharpness, previousDenoise, previousAeLevel, previousGainCeiling);
    }
    unlock_camera();
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, message);
  }

  highResActive = true;
  const int settleMs = bestPhoto ? BEST_PHOTO_SETTLE_MS : STILL_SAVE_SETTLE_MS;
  const int discardFrames = bestPhoto ? BEST_PHOTO_DISCARD_FRAMES : STILL_SAVE_DISCARD_FRAMES;
  vTaskDelay(settleMs / portTICK_PERIOD_MS);
  for (int i = 0; i < discardFrames; i++) {
    camera_fb_t *discard = esp_camera_fb_get();
    if (discard) {
      esp_camera_fb_return(discard);
    }
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    if (restoreCamera) {
      restart_camera_for_frame(previousFrameSize, previousQuality);
      s = esp_camera_sensor_get();
      if (s) {
        restore_camera_settings(s, previousFrameSize, previousQuality, previousBrightness, previousContrast, previousSaturation,
                                previousSharpness, previousDenoise, previousAeLevel, previousGainCeiling);
      }
      restoreCamera = false;
      highResActive = false;
    }

    unlock_camera();
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "Kamera konnte kein UXGA-Einzelbild liefern");
  }

  if (fb->width != 1600 || fb->height != 1200) {
    char message[128];
    snprintf(message, sizeof(message), "UXGA nicht aktiv: aufgenommen wurden %ux%u Pixel", fb->width, fb->height);
    esp_camera_fb_return(fb);
    if (restoreCamera) {
      restart_camera_for_frame(previousFrameSize, previousQuality);
      s = esp_camera_sensor_get();
      if (s) {
        restore_camera_settings(s, previousFrameSize, previousQuality, previousBrightness, previousContrast, previousSaturation,
                                previousSharpness, previousDenoise, previousAeLevel, previousGainCeiling);
      }
    }
    unlock_camera();
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, message);
  }

  uint8_t *jpg_buf = NULL;
  size_t jpg_len = 0;
  bool converted = false;
  const uint8_t *write_buf = fb->buf;
  size_t write_len = fb->len;
  const uint16_t savedWidth = fb->width;
  const uint16_t savedHeight = fb->height;

  if (fb->format != PIXFORMAT_JPEG) {
    converted = frame2jpg(fb, 80, &jpg_buf, &jpg_len);
    if (!converted) {
      esp_camera_fb_return(fb);
      if (restoreCamera) {
        restart_camera_for_frame(previousFrameSize, previousQuality);
        s = esp_camera_sensor_get();
        if (s) {
          restore_camera_settings(s, previousFrameSize, previousQuality, previousBrightness, previousContrast, previousSaturation,
                                  previousSharpness, previousDenoise, previousAeLevel, previousGainCeiling);
        }
      }
      unlock_camera();
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "JPEG-Konvertierung fehlgeschlagen");
    }
    write_buf = jpg_buf;
    write_len = jpg_len;
  }

  char filename[48];
  char path[96];
  make_timestamp_name(filename, sizeof(filename), "still", "jpg");
  make_download_path(path, sizeof(path), filename);
  bool ok = write_jpeg_file(path, write_buf, write_len);

  if (jpg_buf) {
    free(jpg_buf);
  }
  esp_camera_fb_return(fb);
  if (restoreCamera) {
    restart_camera_for_frame(previousFrameSize, previousQuality);
    s = esp_camera_sensor_get();
    if (s) {
      restore_camera_settings(s, previousFrameSize, previousQuality, previousBrightness, previousContrast, previousSaturation,
                              previousSharpness, previousDenoise, previousAeLevel, previousGainCeiling);
    }
    vTaskDelay(150 / portTICK_PERIOD_MS);
    camera_fb_t *discard = esp_camera_fb_get();
    if (discard) {
      esp_camera_fb_return(discard);
    }
  }
  unlock_camera();

  if (!ok) {
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "Speichern fehlgeschlagen");
  }
  remember_saved_image(path, previewPath, savedWidth, savedHeight, write_len);
  char response[140];
  snprintf(response, sizeof(response), "%s gespeichert%s: %s (%ux%u, %u Bytes)", bestPhoto ? "Best Photo" : "Einzelbild", highResActive ? " (UXGA)" : "",
           path, savedWidth, savedHeight, (unsigned int)write_len);
  return httpd_resp_sendstr(req, response);
}

static esp_err_t save_stream_handler(httpd_req_t *req) {
  // Startet oder stoppt das Mitschreiben des MJPEG-Streams. Die Datei ist kein
  // MP4, sondern ein Multipart-MJPEG. Das ist fuer den ESP32 einfach zu
  // erzeugen, aber nicht jeder Videoplayer kann es direkt abspielen.
  if (!sdCardReady) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "SD-Karte nicht bereit");
  }

  char *buf = NULL;
  int state = 0;
  if (parse_get(req, &buf) == ESP_OK) {
    state = parse_get_var(buf, "state", 0);
    free(buf);
  }

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  if (state == 1) {
    if (streamFile) {
      streamFile.close();
    }

    char filename[48];
    char path[80];
    make_timestamp_name(filename, sizeof(filename), "stream", "mjpg");
    snprintf(path, sizeof(path), "/stream/%s", filename);
    streamFile = SD_MMC.open(path, FILE_WRITE);
    if (!streamFile) {
      saveStreamEnabled = false;
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "Stream-Datei konnte nicht geoeffnet werden");
    }
    saveStreamEnabled = true;

    char response[96];
    snprintf(response, sizeof(response), "MJPEG-Aufnahme gestartet: %s", path);
    return httpd_resp_sendstr(req, response);
  }

  saveStreamEnabled = false;
  if (streamFile) {
    streamFile.flush();
    streamFile.close();
  }
  return httpd_resp_sendstr(req, "MJPEG-Aufnahme gestoppt");
}

static bool is_allowed_sd_path(const char *path) {
  // Schutz fuer Download/Loeschen. Nur Projektordner duerfen verwendet werden;
  // ein URL-Parameter kann dadurch nicht beliebige SD-Pfade ansprechen.
  return !strncmp(path, "/Download/", 10) || !strncmp(path, "/still/", 7) || !strncmp(path, "/stream/", 8);
}

static const char *format_bytes(uint64_t bytes, char *buf, size_t len) {
  if (bytes >= 1024ULL * 1024ULL) {
    snprintf(buf, len, "%.1f MB", (double)bytes / (1024.0 * 1024.0));
  } else if (bytes >= 1024ULL) {
    snprintf(buf, len, "%.1f KB", (double)bytes / 1024.0);
  } else {
    snprintf(buf, len, "%llu B", bytes);
  }
  return buf;
}

static void send_gallery_section(httpd_req_t *req, const char *title, const char *dir) {
  char chunk[512];
  snprintf(chunk, sizeof(chunk), "<section><h2>%s</h2><ul>", title);
  httpd_resp_send_chunk(req, chunk, HTTPD_RESP_USE_STRLEN);

  File root = SD_MMC.open(dir);
  if (!root) {
    httpd_resp_send_chunk(req, "<li>Nicht lesbar</li></ul></section>", HTTPD_RESP_USE_STRLEN);
    return;
  }

  bool hasFiles = false;
  int shownFiles = 0;
  File file = root.openNextFile();
  while (file && shownFiles < 10) {
    if (!file.isDirectory()) {
      hasFiles = true;
      shownFiles++;
      const char *name = file.name();
      char path[96];
      if (name[0] == '/') {
        snprintf(path, sizeof(path), "%s", name);
      } else {
        snprintf(path, sizeof(path), "%s/%s", dir, name);
      }
      const char *label = strrchr(path, '/');
      label = label ? label + 1 : path;
      snprintf(chunk, sizeof(chunk),
               "<li><label><input class=\"pick\" type=\"checkbox\" value=\"%s\"> <b>%s</b></label><br><a href=\"/download?path=%s\">Download</a> <a class=\"delete\" href=\"/delete?path=%s\">Loeschen</a></li>",
               path, label, path, path);
      httpd_resp_send_chunk(req, chunk, HTTPD_RESP_USE_STRLEN);
    }
    file.close();
    file = root.openNextFile();
  }
  if (file) {
    file.close();
    httpd_resp_send_chunk(req, "<li>Weitere Dateien vorhanden. Es werden maximal 10 angezeigt.</li>", HTTPD_RESP_USE_STRLEN);
  }
  root.close();

  if (!hasFiles) {
    httpd_resp_send_chunk(req, "<li>Noch keine Dateien</li>", HTTPD_RESP_USE_STRLEN);
  }
  httpd_resp_send_chunk(req, "</ul></section>", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t gallery_handler(httpd_req_t *req) {
  // Galerie ohne SD-Ordner-Scan. Das Projekt pflegt stattdessen
  // /Download/gallery.txt. Das war notwendig, weil SD-Verzeichnis-Scans auf
  // diesem Aufbau Reboots ausgeloest haben.
  if (!sdCardReady) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "SD-Karte nicht bereit");
  }

  char todayDir[32];
  char totalText[24];
  char usedText[24];
  char freeText[24];
  uint64_t totalBytes = SD_MMC.totalBytes();
  uint64_t usedBytes = SD_MMC.usedBytes();
  uint64_t freeBytes = totalBytes > usedBytes ? totalBytes - usedBytes : 0;
  make_download_folder(todayDir, sizeof(todayDir));

  char header[512];
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_send_chunk(req, "<!doctype html><html><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>SD Galerie</title><style>body{font-family:Arial,sans-serif;background:#111;color:#eee;margin:0;padding:12px}a{color:#90caf9}button{padding:10px 12px;background:#1976d2;color:white;border:0;border-radius:6px;margin:4px 4px 4px 0}input[type=checkbox]{width:20px;height:20px;vertical-align:middle}h1{font-size:22px}.cards{display:block}.card{border-bottom:1px solid #333;padding:10px 0}.fileIcon{display:none}.meta b{display:block;overflow-wrap:anywhere}.actions a{display:inline-block;margin-right:12px}.delete{color:#ff8a80}.empty{color:#aaa}li{margin:12px 0}</style></head><body>", HTTPD_RESP_USE_STRLEN);
  snprintf(header, sizeof(header),
           "<button onclick=\"location.href='/'\">Zurueck</button><h1>SD Galerie</h1><p class=\"empty\">Heutiger Ordner: %s</p><section><h2>SD Speicher</h2><p>Gesamt: %s<br>Belegt: %s<br>Frei: %s</p></section>",
           todayDir,
           format_bytes(totalBytes, totalText, sizeof(totalText)),
           format_bytes(usedBytes, usedText, sizeof(usedText)),
           format_bytes(freeBytes, freeText, sizeof(freeText)));
  httpd_resp_send_chunk(req, header, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, "<section><h2>Bilder auf SD</h2><p><button onclick=\"setAll(true)\">Alle auswaehlen</button><button onclick=\"setAll(false)\">Auswahl aufheben</button><button onclick=\"downloadSelected()\">Auswahl Download</button><button class=\"delete\" onclick=\"deleteSelected()\">Auswahl Loeschen</button></p><ul>", HTTPD_RESP_USE_STRLEN);

  bool hasImages = false;
  int listed = 0;
  File index = SD_MMC.open(GALLERY_INDEX_PATH, FILE_READ);
  if (index) {
    while (index.available()) {
      String line = index.readStringUntil('\n');
      line.trim();
      if (line.length() == 0) {
        continue;
      }
      if (listed < GALLERY_MAX_LISTED) {
        strncpy(galleryLines[listed], line.c_str(), sizeof(galleryLines[listed]) - 1);
        galleryLines[listed][sizeof(galleryLines[listed]) - 1] = 0;
        listed++;
      } else {
        for (int i = 0; i < GALLERY_MAX_LISTED - 1; i++) {
          strncpy(galleryLines[i], galleryLines[i + 1], sizeof(galleryLines[i]) - 1);
          galleryLines[i][sizeof(galleryLines[i]) - 1] = 0;
        }
        strncpy(galleryLines[GALLERY_MAX_LISTED - 1], line.c_str(), sizeof(galleryLines[GALLERY_MAX_LISTED - 1]) - 1);
        galleryLines[GALLERY_MAX_LISTED - 1][sizeof(galleryLines[GALLERY_MAX_LISTED - 1]) - 1] = 0;
      }
    }
    index.close();
  }

  for (int entry = listed - 1; entry >= 0; entry--) {
      String line = galleryLines[entry];
      int sep1 = line.indexOf('|');
      int sep2 = sep1 >= 0 ? line.indexOf('|', sep1 + 1) : -1;
      int sep3 = sep2 >= 0 ? line.indexOf('|', sep2 + 1) : -1;
      int sep4 = sep3 >= 0 ? line.indexOf('|', sep3 + 1) : -1;
      int sep5 = sep4 >= 0 ? line.indexOf('|', sep4 + 1) : -1;
      String pathStr = sep1 >= 0 ? line.substring(0, sep1) : line;
      if (pathStr.length() == 0 || pathStr.length() >= 96 || !is_allowed_sd_path(pathStr.c_str())) {
        continue;
      }
      uint16_t width = sep1 >= 0 && sep2 > sep1 ? line.substring(sep1 + 1, sep2).toInt() : 0;
      uint16_t height = sep2 >= 0 && sep3 > sep2 ? line.substring(sep2 + 1, sep3).toInt() : 0;
      unsigned int bytes = sep3 >= 0 ? (unsigned int)line.substring(sep3 + 1, sep4 > sep3 ? sep4 : line.length()).toInt() : 0;
      String dateTime = sep4 >= 0 && sep5 > sep4 ? line.substring(sep4 + 1, sep5) : "-";
      String weekday = sep5 >= 0 ? line.substring(sep5 + 1) : "-";
      const char *path = pathStr.c_str();
      const char *label = strrchr(path, '/');
      label = label ? label + 1 : path;
      if (width > 0 && height > 0) {
        snprintf(header, sizeof(header),
                 "<li><label><input class=\"pick\" type=\"checkbox\" value=\"%s\"> <b>%s</b></label><br><span class=\"empty\">Aufnahme: %s, %s<br>%ux%u, %u Bytes</span><br><a href=\"/download?path=%s\">Download</a> <a class=\"delete\" href=\"/delete?path=%s\">Loeschen</a></li>",
                 path, label, weekday.c_str(), dateTime.c_str(), width, height, bytes, path, path);
      } else {
        snprintf(header, sizeof(header),
                 "<li><label><input class=\"pick\" type=\"checkbox\" value=\"%s\"> <b>%s</b></label><br><span class=\"empty\">Aufnahme: %s, %s</span><br><a href=\"/download?path=%s\">Download</a> <a class=\"delete\" href=\"/delete?path=%s\">Loeschen</a></li>",
                 path, label, weekday.c_str(), dateTime.c_str(), path, path);
      }
      httpd_resp_send_chunk(req, header, HTTPD_RESP_USE_STRLEN);
      hasImages = true;
  }
  if (listed >= GALLERY_MAX_LISTED) {
    httpd_resp_send_chunk(req, "<li>Anzeige auf die letzten 40 Eintraege begrenzt.</li>", HTTPD_RESP_USE_STRLEN);
  }
  if (!hasImages) {
    httpd_resp_send_chunk(req, "<li>Noch keine Bilder im Galerie-Index. Neue Bilder werden ab jetzt automatisch eingetragen.</li>", HTTPD_RESP_USE_STRLEN);
  }
  httpd_resp_send_chunk(req, "</ul></section>", HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, "<script>function picks(){return Array.from(document.querySelectorAll('.pick:checked')).map(x=>x.value)}function setAll(v){document.querySelectorAll('.pick').forEach(x=>x.checked=v)}function downloadSelected(){const p=picks();if(!p.length){alert('Keine Bilder ausgewaehlt');return}p.forEach((x,i)=>setTimeout(()=>{const a=document.createElement('a');a.href='/download?path='+x;a.style.display='none';document.body.appendChild(a);a.click();a.remove()},i*700))}async function deleteSelected(){const p=picks();if(!p.length){alert('Keine Bilder ausgewaehlt');return}if(!confirm(p.length+' Bild(er) wirklich loeschen?'))return;for(const x of p){await fetch('/delete?confirm=1&path='+x)}location.reload()}</script>", HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, "</body></html>", HTTPD_RESP_USE_STRLEN);
  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t delete_handler(httpd_req_t *req) {
  // Loescht genau eine Datei. Ohne confirm=1 wird zuerst eine Rueckfrage-Seite
  // angezeigt. Bei confirm=1 wird geloescht und danach der Galerie-Index
  // bereinigt.
  if (!sdCardReady) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "SD-Karte nicht bereit");
  }

  char *buf = NULL;
  char path[96];
  bool confirmed = false;
  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "path", path, sizeof(path)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  confirmed = parse_get_var(buf, "confirm", 0) == 1;
  free(buf);

  if (!is_allowed_sd_path(path)) {
    httpd_resp_set_status(req, "403 Forbidden");
    return httpd_resp_sendstr(req, "Pfad nicht erlaubt");
  }

  File file = SD_MMC.open(path, FILE_READ);
  if (!file || file.isDirectory()) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  file.close();

  if (!confirmed) {
    const char *name = strrchr(path, '/');
    name = name ? name + 1 : path;
    char page[512];
    httpd_resp_set_type(req, "text/html");
    snprintf(page, sizeof(page),
             "<!doctype html><html><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>Loeschen</title></head><body><h1>Datei loeschen?</h1><p>%s</p><p><a href=\"/delete?confirm=1&path=%s\">Ja, loeschen</a></p><p><a href=\"/gallery\">Abbrechen</a></p></body></html>",
             name, path);
    return httpd_resp_sendstr(req, page);
  }

  if (!SD_MMC.remove(path)) {
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "Datei konnte nicht geloescht werden");
  }
  remove_gallery_entry(path);
  if (!strcmp(lastSavedImagePath, path)) {
    lastSavedImagePath[0] = 0;
    lastSavedPreviewPath[0] = 0;
    lastSavedImageWidth = 0;
    lastSavedImageHeight = 0;
    lastSavedImageBytes = 0;
  }
  httpd_resp_set_status(req, "303 See Other");
  httpd_resp_set_hdr(req, "Location", "/gallery");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t file_handler(httpd_req_t *req) {
  // Browser-Ansicht fuer einzelne Dateien. Die Galerie bietet aktuell bewusst
  // keinen "Ansehen"-Link an, weil grosse UXGA-JPEGs im Browser/ESP32 zu
  // Problemen fuehren koennen. Download ist der bevorzugte Weg.
  if (!sdCardReady) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "SD-Karte nicht bereit");
  }

  char *buf = NULL;
  char path[96];
  bool forceDownload = false;
  bool rawFile = false;
  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "path", path, sizeof(path)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  forceDownload = parse_get_var(buf, "download", 0) == 1;
  rawFile = parse_get_var(buf, "raw", 0) == 1;
  free(buf);

  if (!is_allowed_sd_path(path)) {
    httpd_resp_set_status(req, "403 Forbidden");
    return httpd_resp_sendstr(req, "Pfad nicht erlaubt");
  }

  bool isJpeg = strstr(path, ".jpg") || strstr(path, ".JPG") || strstr(path, ".jpeg") || strstr(path, ".JPEG");

  if (!rawFile && !forceDownload && isJpeg) {
    const char *name = strrchr(path, '/');
    name = name ? name + 1 : path;
    char page[768];
    httpd_resp_set_type(req, "text/html");
    snprintf(page, sizeof(page),
             "<!doctype html><html><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>%s</title><style>body{margin:0;background:#111;color:#eee;font-family:Arial,sans-serif;padding:12px}a{color:#90caf9}img{display:block;max-width:100%%;height:auto;background:#000;margin-top:12px}</style></head><body><p><a href=\"/gallery\">Zurueck</a> | <a href=\"/download?path=%s\">Download</a></p><h1>%s</h1><img src=\"/file?raw=1&path=%s\" alt=\"%s\"></body></html>",
             name, path, name, path, name);
    return httpd_resp_sendstr(req, page);
  }

  File file = SD_MMC.open(path, FILE_READ);
  if (!file || file.isDirectory()) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  const char *name = strrchr(path, '/');
  name = name ? name + 1 : path;

  if (rawFile && !forceDownload && isJpeg) {
    size_t fileSize = file.size();
    if (fileSize == 0) {
      file.close();
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "Bilddatei ist leer. Bitte Download pruefen oder neu speichern.");
    }

    if (fileSize > (512 * 1024)) {
      char disposition[128];
      snprintf(disposition, sizeof(disposition), "inline; filename=\"%s\"", name);
      httpd_resp_set_type(req, "image/jpeg");
      httpd_resp_set_hdr(req, "Content-Disposition", disposition);
      httpd_resp_set_hdr(req, "Cache-Control", "no-store");
      httpd_resp_set_hdr(req, "Connection", "close");
      httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

      uint8_t chunk[1024];
      while (file.available()) {
        size_t len = file.read(chunk, sizeof(chunk));
        if (len == 0) {
          break;
        }
        if (httpd_resp_send_chunk(req, (const char *)chunk, len) != ESP_OK) {
          file.close();
          return ESP_FAIL;
        }
        vTaskDelay(1 / portTICK_PERIOD_MS);
      }
      file.close();
      return httpd_resp_send_chunk(req, NULL, 0);
    }

    uint8_t *image = (uint8_t *)heap_caps_malloc(fileSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!image) {
      image = (uint8_t *)malloc(fileSize);
    }
    if (!image) {
      file.close();
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "Nicht genug Speicher fuer Browser-Ansicht. Bitte Download nutzen.");
    }

    size_t readLen = file.read(image, fileSize);
    file.close();
    if (readLen != fileSize) {
      free(image);
      httpd_resp_set_status(req, "500 Internal Server Error");
      return httpd_resp_sendstr(req, "Bild konnte nicht vollstaendig von SD gelesen werden.");
    }

    char disposition[128];
    char contentLength[24];
    snprintf(disposition, sizeof(disposition), "inline; filename=\"%s\"", name);
    snprintf(contentLength, sizeof(contentLength), "%u", (unsigned int)readLen);
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Content-Disposition", disposition);
    httpd_resp_set_hdr(req, "Content-Length", contentLength);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t res = httpd_resp_send(req, (const char *)image, readLen);
    free(image);
    return res;
  }

  char disposition[128];
  snprintf(disposition, sizeof(disposition), "%s; filename=\"%s\"", (!forceDownload && isJpeg) ? "inline" : "attachment", name);
  httpd_resp_set_type(req, isJpeg ? "image/jpeg" : "application/octet-stream");
  httpd_resp_set_hdr(req, "Content-Disposition", disposition);
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  uint8_t chunk[512];
  while (file.available()) {
    size_t len = file.read(chunk, sizeof(chunk));
    if (len == 0) {
      break;
    }
    if (httpd_resp_send_chunk(req, (const char *)chunk, len) != ESP_OK) {
      file.close();
      return ESP_FAIL;
    }
  }
  file.close();
  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t download_handler(httpd_req_t *req) {
  // Stabiler Downloadpfad fuer Windows/Browser. Ein laufendes Stream-Speichern
  // wird vorher geschlossen, damit nicht gleichzeitig in dieselbe Datei
  // geschrieben und gelesen wird.
  if (!sdCardReady) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "SD-Karte nicht bereit");
  }

  saveStreamEnabled = false;
  if (streamFile) {
    streamFile.flush();
    streamFile.close();
  }

  char *buf = NULL;
  char path[96];
  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "path", path, sizeof(path)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  if (!is_allowed_sd_path(path)) {
    httpd_resp_set_status(req, "403 Forbidden");
    return httpd_resp_sendstr(req, "Pfad nicht erlaubt");
  }

  File file = SD_MMC.open(path, FILE_READ);
  if (!file || file.isDirectory()) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  const char *name = strrchr(path, '/');
  name = name ? name + 1 : path;
  char disposition[128];
  snprintf(disposition, sizeof(disposition), "attachment; filename=\"%s\"", name);

  httpd_resp_set_type(req, "application/octet-stream");
  httpd_resp_set_hdr(req, "Content-Disposition", disposition);
  httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Connection", "close");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  uint8_t chunk[512];
  while (file.available()) {
    size_t len = file.read(chunk, sizeof(chunk));
    if (len == 0) {
      break;
    }
    if (httpd_resp_send_chunk(req, (const char *)chunk, len) != ESP_OK) {
      file.close();
      return ESP_FAIL;
    }
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
  file.close();
  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t cmd_handler(httpd_req_t *req) {
  // Zentraler Steuer-Endpunkt der Weboberflaeche:
  // /control?var=<name>&val=<wert>
  // Alle Slider, Toggle-Buttons, Servo-Befehle und Quick-Modes laufen hier
  // zusammen.
  char *buf = NULL;
  char variable[32];
  char value[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "var", variable, sizeof(variable)) != ESP_OK || httpd_query_key_value(buf, "val", value, sizeof(value)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int val = atoi(value);
  log_i("%s = %d", variable, val);
  sensor_t *s = esp_camera_sensor_get();
  int res = 0;

  if (!strcmp(variable, "framesize")) {
    if (s->pixformat == PIXFORMAT_JPEG) {
      res = s->set_framesize(s, (framesize_t)val);
    }
  } else if (!strcmp(variable, "quality")) {
    res = s->set_quality(s, val);
  } else if (!strcmp(variable, "contrast")) {
    res = s->set_contrast(s, val);
  } else if (!strcmp(variable, "brightness")) {
    res = s->set_brightness(s, val);
  } else if (!strcmp(variable, "saturation")) {
    res = s->set_saturation(s, val);
  } else if (!strcmp(variable, "sharpness")) {
    res = s->set_sharpness(s, val);
  } else if (!strcmp(variable, "gainceiling")) {
    res = s->set_gainceiling(s, (gainceiling_t)val);
  } else if (!strcmp(variable, "colorbar")) {
    res = s->set_colorbar(s, val);
  } else if (!strcmp(variable, "awb")) {
    res = s->set_whitebal(s, val);
  } else if (!strcmp(variable, "agc")) {
    res = s->set_gain_ctrl(s, val);
  } else if (!strcmp(variable, "aec")) {
    res = s->set_exposure_ctrl(s, val);
  } else if (!strcmp(variable, "hmirror")) {
    res = s->set_hmirror(s, val);
  } else if (!strcmp(variable, "vflip")) {
    res = s->set_vflip(s, val);
  } else if (!strcmp(variable, "awb_gain")) {
    res = s->set_awb_gain(s, val);
  } else if (!strcmp(variable, "agc_gain")) {
    res = s->set_agc_gain(s, val);
  } else if (!strcmp(variable, "aec_value")) {
    res = s->set_aec_value(s, val);
  } else if (!strcmp(variable, "aec2")) {
    res = s->set_aec2(s, val);
  } else if (!strcmp(variable, "dcw")) {
    res = s->set_dcw(s, val);
  } else if (!strcmp(variable, "bpc")) {
    res = s->set_bpc(s, val);
  } else if (!strcmp(variable, "wpc")) {
    res = s->set_wpc(s, val);
  } else if (!strcmp(variable, "raw_gma")) {
    res = s->set_raw_gma(s, val);
  } else if (!strcmp(variable, "lenc")) {
    res = s->set_lenc(s, val);
  } else if (!strcmp(variable, "special_effect")) {
    res = s->set_special_effect(s, val);
  } else if (!strcmp(variable, "wb_mode")) {
    res = s->set_wb_mode(s, val);
  } else if (!strcmp(variable, "ae_level")) {
    res = s->set_ae_level(s, val);
  } else if (!strcmp(variable, "quick_mode")) {
    if (val == 0) {
      if (s->pixformat == PIXFORMAT_JPEG) {
        res |= s->set_framesize(s, FRAMESIZE_VGA);
      }
      res |= s->set_quality(s, STREAM_JPEG_QUALITY);
      res |= s->set_brightness(s, 0);
      res |= s->set_contrast(s, 0);
      res |= s->set_saturation(s, 0);
      res |= s->set_sharpness(s, 1);
      res |= s->set_denoise(s, 1);
      res |= s->set_exposure_ctrl(s, 1);
      res |= s->set_gain_ctrl(s, 1);
      res |= s->set_aec2(s, 1);
      res |= s->set_ae_level(s, -1);
      res |= s->set_gainceiling(s, GAINCEILING_4X);
    } else if (val == 1) {
      if (s->pixformat == PIXFORMAT_JPEG) {
        res |= s->set_framesize(s, STREAM_FRAME_SIZE);
      }
      res |= s->set_quality(s, STREAM_JPEG_QUALITY);
      res |= s->set_brightness(s, 0);
      res |= s->set_contrast(s, 1);
      res |= s->set_saturation(s, 1);
      res |= s->set_sharpness(s, 1);
      res |= s->set_denoise(s, 1);
      res |= s->set_exposure_ctrl(s, 1);
      res |= s->set_gain_ctrl(s, 1);
      res |= s->set_aec2(s, 1);
      res |= s->set_ae_level(s, 0);
      res |= s->set_gainceiling(s, GAINCEILING_4X);
    } else if (val == 2) {
      if (s->pixformat == PIXFORMAT_JPEG) {
        res |= s->set_framesize(s, FRAMESIZE_QVGA);
      }
      res |= s->set_quality(s, 18);
      res |= s->set_brightness(s, 1);
      res |= s->set_contrast(s, 1);
      res |= s->set_saturation(s, 0);
      res |= s->set_sharpness(s, 0);
      res |= s->set_denoise(s, 1);
      res |= s->set_exposure_ctrl(s, 1);
      res |= s->set_gain_ctrl(s, 1);
      res |= s->set_aec2(s, 1);
      res |= s->set_ae_level(s, 2);
      res |= s->set_gainceiling(s, GAINCEILING_16X);
    } else if (val == 3) {
      if (s->pixformat == PIXFORMAT_JPEG) {
        res |= s->set_framesize(s, FRAMESIZE_VGA);
      }
      res |= s->set_quality(s, 12);
      res |= s->set_brightness(s, 0);
      res |= s->set_contrast(s, 1);
      res |= s->set_saturation(s, 0);
      res |= s->set_sharpness(s, 2);
      res |= s->set_denoise(s, 0);
      res |= s->set_exposure_ctrl(s, 1);
      res |= s->set_gain_ctrl(s, 1);
      res |= s->set_aec2(s, 1);
      res |= s->set_ae_level(s, -1);
      res |= s->set_gainceiling(s, GAINCEILING_4X);
    } else {
      res = -1;
    }
  } else if (!strcmp(variable, "pan_angle")) {
    ramp_servo_angle(0, &panAngle, val);
  } else if (!strcmp(variable, "tilt_angle")) {
    ramp_servo_angle(1, &tiltAngle, val);
  } else if (!strcmp(variable, "servo_power")) {
    set_servo_power(val != 0);
  } else if (!strcmp(variable, "servo_save")) {
    save_current_servo_position();
  } else if (!strcmp(variable, "servo_goto_saved")) {
    ramp_servo_angle(0, &panAngle, savedPanAngle, servoStepDelayMs);
    ramp_servo_angle(1, &tiltAngle, savedTiltAngle, servoStepDelayMs);
  } else if (!strcmp(variable, "servo_speed")) {
    servoStepDelayMs = clamp_servo_delay(val);
    save_servo_delay();
  } else if (!strcmp(variable, "servo_pan_offset")) {
    servoPanOffset = clamp_servo_offset(val);
    save_servo_calibration();
  } else if (!strcmp(variable, "servo_tilt_offset")) {
    servoTiltOffset = clamp_servo_offset(val);
    save_servo_calibration();
  } else if (!strcmp(variable, "servo_pan_min")) {
    servoPanMin = val;
    save_servo_calibration();
  } else if (!strcmp(variable, "servo_pan_max")) {
    servoPanMax = val;
    save_servo_calibration();
  } else if (!strcmp(variable, "servo_tilt_min")) {
    servoTiltMin = val;
    save_servo_calibration();
  } else if (!strcmp(variable, "servo_tilt_max")) {
    servoTiltMax = val;
    save_servo_calibration();
  } else if (!strcmp(variable, "servo_cal_reset")) {
    reset_servo_calibration();
  }
#if defined(LED_GPIO_NUM)
  else if (!strcmp(variable, "led_intensity")) {
    led_duty = val;
    if (isStreaming) {
      enable_led(true);
    }
  }
#endif
  else {
    log_i("Unknown command: %s", variable);
    res = -1;
  }

  if (res < 0) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static int print_reg(char *p, sensor_t *s, uint16_t reg, uint32_t mask) {
  return sprintf(p, "\"0x%x\":%u,", reg, s->get_reg(s, reg, mask));
}

static esp_err_t status_handler(httpd_req_t *req) {
  // Liefert den aktuellen Zustand als JSON an die Weboberflaeche. Die Seite
  // fragt diesen Endpunkt regelmaessig ab und aktualisiert damit SD-Status,
  // WLAN/IP, FPS, Belichtung, Servo-Positionen und Kamera-Parameter.
  static char json_response[2600];

  sensor_t *s = esp_camera_sensor_get();
  char *p = json_response;
  *p++ = '{';

  if (s->id.PID == OV5640_PID || s->id.PID == OV3660_PID) {
    for (int reg = 0x3400; reg < 0x3406; reg += 2) {
      p += print_reg(p, s, reg, 0xFFF);  //12 bit
    }
    p += print_reg(p, s, 0x3406, 0xFF);

    p += print_reg(p, s, 0x3500, 0xFFFF0);  //16 bit
    p += print_reg(p, s, 0x3503, 0xFF);
    p += print_reg(p, s, 0x350a, 0x3FF);   //10 bit
    p += print_reg(p, s, 0x350c, 0xFFFF);  //16 bit

    for (int reg = 0x5480; reg <= 0x5490; reg++) {
      p += print_reg(p, s, reg, 0xFF);
    }

    for (int reg = 0x5380; reg <= 0x538b; reg++) {
      p += print_reg(p, s, reg, 0xFF);
    }

    for (int reg = 0x5580; reg < 0x558a; reg++) {
      p += print_reg(p, s, reg, 0xFF);
    }
    p += print_reg(p, s, 0x558a, 0x1FF);  //9 bit
  } else if (s->id.PID == OV2640_PID) {
    p += print_reg(p, s, 0xd3, 0xFF);
    p += print_reg(p, s, 0x111, 0xFF);
    p += print_reg(p, s, 0x132, 0xFF);
  }

  p += sprintf(p, "\"xclk\":%u,", s->xclk_freq_hz / 1000000);
  p += sprintf(p, "\"pixformat\":%u,", s->pixformat);
  p += sprintf(p, "\"framesize\":%u,", s->status.framesize);
  p += sprintf(p, "\"quality\":%u,", s->status.quality);
  p += sprintf(p, "\"brightness\":%d,", s->status.brightness);
  p += sprintf(p, "\"contrast\":%d,", s->status.contrast);
  p += sprintf(p, "\"saturation\":%d,", s->status.saturation);
  p += sprintf(p, "\"sharpness\":%d,", s->status.sharpness);
  p += sprintf(p, "\"special_effect\":%u,", s->status.special_effect);
  p += sprintf(p, "\"wb_mode\":%u,", s->status.wb_mode);
  p += sprintf(p, "\"awb\":%u,", s->status.awb);
  p += sprintf(p, "\"awb_gain\":%u,", s->status.awb_gain);
  p += sprintf(p, "\"aec\":%u,", s->status.aec);
  p += sprintf(p, "\"aec2\":%u,", s->status.aec2);
  p += sprintf(p, "\"ae_level\":%d,", s->status.ae_level);
  p += sprintf(p, "\"aec_value\":%u,", s->status.aec_value);
  p += sprintf(p, "\"agc\":%u,", s->status.agc);
  p += sprintf(p, "\"agc_gain\":%u,", s->status.agc_gain);
  p += sprintf(p, "\"gainceiling\":%u,", s->status.gainceiling);
  p += sprintf(p, "\"bpc\":%u,", s->status.bpc);
  p += sprintf(p, "\"wpc\":%u,", s->status.wpc);
  p += sprintf(p, "\"raw_gma\":%u,", s->status.raw_gma);
  p += sprintf(p, "\"lenc\":%u,", s->status.lenc);
  p += sprintf(p, "\"hmirror\":%u,", s->status.hmirror);
  p += sprintf(p, "\"vflip\":%u,", s->status.vflip);
  p += sprintf(p, "\"dcw\":%u,", s->status.dcw);
  p += sprintf(p, "\"colorbar\":%u", s->status.colorbar);
#if defined(LED_GPIO_NUM)
  p += sprintf(p, ",\"led_intensity\":%u", led_duty);
#else
  p += sprintf(p, ",\"led_intensity\":%d", -1);
#endif
  uint64_t sdTotalMb = 0;
  uint64_t sdUsedMb = 0;
  if (sdCardReady) {
    sdTotalMb = SD_MMC.totalBytes() / (1024 * 1024);
    sdUsedMb = SD_MMC.usedBytes() / (1024 * 1024);
  }
  IPAddress currentIp = WiFi.getMode() == WIFI_MODE_AP ? WiFi.softAPIP() : WiFi.localIP();
  const char *wifiMode = WiFi.getMode() == WIFI_MODE_AP ? "AP" : (WiFi.status() == WL_CONNECTED ? "WLAN" : "offline");
  uint32_t exposureReciprocal = s->status.aec_value > 0 ? (120000 / s->status.aec_value) : 0;
  if (exposureReciprocal == 0 && s->status.aec_value > 0) {
    exposureReciprocal = 1;
  }

  p += sprintf(p, ",\"pan_angle\":%d,\"tilt_angle\":%d,\"servo_power\":%d", panAngle, tiltAngle, servoPowerEnabled ? 1 : 0);
  p += sprintf(p, ",\"saved_pan_angle\":%d,\"saved_tilt_angle\":%d", savedPanAngle, savedTiltAngle);
  p += sprintf(p, ",\"servo_speed\":%d", servoStepDelayMs);
  p += sprintf(p, ",\"servo_pan_offset\":%d,\"servo_tilt_offset\":%d", servoPanOffset, servoTiltOffset);
  p += sprintf(p, ",\"servo_pan_min\":%d,\"servo_pan_max\":%d", servoPanMin, servoPanMax);
  p += sprintf(p, ",\"servo_tilt_min\":%d,\"servo_tilt_max\":%d", servoTiltMin, servoTiltMax);
  p += sprintf(p, ",\"sd_ready\":%d,\"sd_total_mb\":%llu,\"sd_used_mb\":%llu", sdCardReady ? 1 : 0, sdTotalMb, sdUsedMb);
  p += sprintf(p, ",\"wifi_mode\":\"%s\",\"ip\":\"%u.%u.%u.%u\"", wifiMode, currentIp[0], currentIp[1], currentIp[2], currentIp[3]);
  p += sprintf(p, ",\"recording\":%d,\"fps\":%.1f,\"exposure_reciprocal\":%u", saveStreamEnabled ? 1 : 0, streamFps, exposureReciprocal);
  *p++ = '}';
  *p++ = 0;
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json_response, strlen(json_response));
}

static esp_err_t xclk_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _xclk[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "xclk", _xclk, sizeof(_xclk)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int xclk = atoi(_xclk);
  log_i("Set XCLK: %d MHz", xclk);

  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_xclk(s, LEDC_TIMER_0, xclk);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t reg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32];
  char _mask[32];
  char _val[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK || httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK
      || httpd_query_key_value(buf, "val", _val, sizeof(_val)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int reg = atoi(_reg);
  int mask = atoi(_mask);
  int val = atoi(_val);
  log_i("Set Register: reg: 0x%02x, mask: 0x%02x, value: 0x%02x", reg, mask, val);

  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_reg(s, reg, mask, val);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t greg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32];
  char _mask[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK || httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int reg = atoi(_reg);
  int mask = atoi(_mask);
  sensor_t *s = esp_camera_sensor_get();
  int res = s->get_reg(s, reg, mask);
  if (res < 0) {
    return httpd_resp_send_500(req);
  }
  log_i("Get Register: reg: 0x%02x, mask: 0x%02x, value: 0x%02x", reg, mask, res);

  char buffer[20];
  const char *val = itoa(res, buffer, 10);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, val, strlen(val));
}

static int parse_get_var(char *buf, const char *key, int def) {
  char _int[16];
  if (httpd_query_key_value(buf, key, _int, sizeof(_int)) != ESP_OK) {
    return def;
  }
  return atoi(_int);
}

static esp_err_t pll_handler(httpd_req_t *req) {
  char *buf = NULL;

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }

  int bypass = parse_get_var(buf, "bypass", 0);
  int mul = parse_get_var(buf, "mul", 0);
  int sys = parse_get_var(buf, "sys", 0);
  int root = parse_get_var(buf, "root", 0);
  int pre = parse_get_var(buf, "pre", 0);
  int seld5 = parse_get_var(buf, "seld5", 0);
  int pclken = parse_get_var(buf, "pclken", 0);
  int pclk = parse_get_var(buf, "pclk", 0);
  free(buf);

  log_i("Set Pll: bypass: %d, mul: %d, sys: %d, root: %d, pre: %d, seld5: %d, pclken: %d, pclk: %d", bypass, mul, sys, root, pre, seld5, pclken, pclk);
  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_pll(s, bypass, mul, sys, root, pre, seld5, pclken, pclk);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t win_handler(httpd_req_t *req) {
  char *buf = NULL;

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }

  int startX = parse_get_var(buf, "sx", 0);
  int startY = parse_get_var(buf, "sy", 0);
  int endX = parse_get_var(buf, "ex", 0);
  int endY = parse_get_var(buf, "ey", 0);
  int offsetX = parse_get_var(buf, "offx", 0);
  int offsetY = parse_get_var(buf, "offy", 0);
  int totalX = parse_get_var(buf, "tx", 0);
  int totalY = parse_get_var(buf, "ty", 0);  // codespell:ignore totaly
  int outputX = parse_get_var(buf, "ox", 0);
  int outputY = parse_get_var(buf, "oy", 0);
  bool scale = parse_get_var(buf, "scale", 0) == 1;
  bool binning = parse_get_var(buf, "binning", 0) == 1;
  free(buf);

  log_i(
    "Set Window: Start: %d %d, End: %d %d, Offset: %d %d, Total: %d %d, Output: %d %d, Scale: %u, Binning: %u", startX, startY, endX, endY, offsetX, offsetY,
    totalX, totalY, outputX, outputY, scale, binning  // codespell:ignore totaly
  );
  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_res_raw(s, startX, startY, endX, endY, offsetX, offsetY, totalX, totalY, outputX, outputY, scale, binning);  // codespell:ignore totaly
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

void startCameraServer() {
  // Registriert alle HTTP-Routen. Der normale Server laeuft auf Port 80; der
  // MJPEG-Stream bekommt Port 81. Diese Trennung verhindert, dass ein dauernder
  // Stream normale Bedienaktionen blockiert.
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.max_uri_handlers = 24;
  config.send_wait_timeout = 30;
  config.recv_wait_timeout = 30;

  httpd_uri_t index_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t status_uri = {
    .uri = "/status",
    .method = HTTP_GET,
    .handler = status_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t cmd_uri = {
    .uri = "/control",
    .method = HTTP_GET,
    .handler = cmd_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t capture_uri = {
    .uri = "/capture",
    .method = HTTP_GET,
    .handler = capture_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t save_still_uri = {
    .uri = "/save-still",
    .method = HTTP_GET,
    .handler = save_still_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t save_stream_uri = {
    .uri = "/save-stream",
    .method = HTTP_GET,
    .handler = save_stream_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t gallery_uri = {
    .uri = "/gallery",
    .method = HTTP_GET,
    .handler = gallery_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t file_uri = {
    .uri = "/file",
    .method = HTTP_GET,
    .handler = file_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t delete_uri = {
    .uri = "/delete",
    .method = HTTP_GET,
    .handler = delete_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t download_uri = {
    .uri = "/download",
    .method = HTTP_GET,
    .handler = download_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t stream_uri = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = stream_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t bmp_uri = {
    .uri = "/bmp",
    .method = HTTP_GET,
    .handler = bmp_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t xclk_uri = {
    .uri = "/xclk",
    .method = HTTP_GET,
    .handler = xclk_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t reg_uri = {
    .uri = "/reg",
    .method = HTTP_GET,
    .handler = reg_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t greg_uri = {
    .uri = "/greg",
    .method = HTTP_GET,
    .handler = greg_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t pll_uri = {
    .uri = "/pll",
    .method = HTTP_GET,
    .handler = pll_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t win_uri = {
    .uri = "/resolution",
    .method = HTTP_GET,
    .handler = win_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  ra_filter_init(&ra_filter, 20);

  log_i("Starting web server on port: '%d'", config.server_port);
  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &cmd_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &save_still_uri);
    httpd_register_uri_handler(camera_httpd, &save_stream_uri);
    httpd_register_uri_handler(camera_httpd, &gallery_uri);
    httpd_register_uri_handler(camera_httpd, &file_uri);
    httpd_register_uri_handler(camera_httpd, &delete_uri);
    httpd_register_uri_handler(camera_httpd, &download_uri);
    httpd_register_uri_handler(camera_httpd, &bmp_uri);

    httpd_register_uri_handler(camera_httpd, &xclk_uri);
    httpd_register_uri_handler(camera_httpd, &reg_uri);
    httpd_register_uri_handler(camera_httpd, &greg_uri);
    httpd_register_uri_handler(camera_httpd, &pll_uri);
    httpd_register_uri_handler(camera_httpd, &win_uri);
  }

  config.server_port += 1;
  config.ctrl_port += 1;
  log_i("Starting stream server on port: '%d'", config.server_port);
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

void setupLedFlash() {
#if defined(LED_GPIO_NUM)
  ledcAttach(LED_GPIO_NUM, 5000, 8);
#else
  log_i("LED flash is disabled -> LED_GPIO_NUM undefined");
#endif
}
