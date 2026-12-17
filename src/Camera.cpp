#include <Arduino.h>
#include "Config.h"
#include "Camera.h"
#include "esp_camera.h"
#include "JpegProtocol.h"
#include <esp_heap_caps.h>
#include <stdlib.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace {
struct CaptureRequest { bool retain; bool qvga; uint8_t quality; };
struct Snapshot {
    bool gotFrame;
    bool validJpeg;
    size_t bytes;
    size_t width;
    size_t height;
    uint32_t duration;
    bool retain;
    uint8_t quality;
    CameraImage image;
};

QueueHandle_t requests = nullptr;
QueueHandle_t results = nullptr;
bool ready = false;
bool busy = false;
bool usePsram = false;
uint16_t sensorPid = 0;
uint32_t successCount = 0;
uint32_t errorCount = 0;
Snapshot last = {};
CameraImage retained = {};
bool retainedReady = false;

void captureTask(void*) {
    CaptureRequest request;
    for (;;) {
        if (xQueueReceive(requests, &request, portMAX_DELAY) != pdTRUE) continue;
        Snapshot s = {};
        s.retain = request.retain;
        s.image.result = JpegWire::CAPTURE_ERROR;
        s.quality=request.quality;
        s.image.quality=request.quality;
        const uint32_t start = millis();

        // VGA-Puffer wurden beim Start reserviert. Aufloesung nur in diesem
        // Aufnahmetask wechseln, nicht im ESP-NOW-Callback.
        bool qvga=request.qvga || (!usePsram && !request.retain);
        framesize_t target=qvga?FRAMESIZE_QVGA:FRAMESIZE_VGA;
        uint16_t requestedW=qvga?320:640,requestedH=qvga?240:480;
        sensor_t* sensor=esp_camera_sensor_get();
        bool sizeChanged=sensor&&sensor->status.framesize!=target;
        bool qualityChanged=sensor&&sensor->status.quality!=request.quality;
        bool changed=sizeChanged||qualityChanged;
        camera_fb_t* fb=nullptr;
        if(sensor&&(qvga||usePsram)){
            bool settingOk=!sizeChanged||sensor->set_framesize(sensor,target)==0;
            if(settingOk)
                settingOk=sensor->set_quality && sensor->set_quality(sensor,request.quality)==0;
            // Do not claim a successful quality change if the driver rejected it.
            settingOk=settingOk&&sensor->status.quality==request.quality;
            if(!settingOk)Serial.println("KAMERA: Aufloesung/Qualitaet konnte nicht eingestellt werden");
            if(settingOk){
                if(changed)delay(150);
                // Veraltete gepufferte Frames ausgeben und verwerfen.
                unsigned discard=changed?3:1;
                for(unsigned i=0;i<discard;++i){
                    camera_fb_t* old=esp_camera_fb_get();
                    if(!old)break;
                    esp_camera_fb_return(old);
                }
                // JPEG-SOF pruefen, da der Treiber alte Bilder mit neuer
                // Sensoraufloesung melden kann. Nur passendes JPEG akzeptieren.
                for(unsigned i=0;i<4 && millis()-start<6500;++i){
                    camera_fb_t* candidate=esp_camera_fb_get();
                    if(!candidate)break;
                    uint16_t w=0,h=0;
                    if(candidate->format==PIXFORMAT_JPEG&&
                        JpegWire::markers(candidate->buf,candidate->len)&&
                        JpegWire::jpegDimensions(candidate->buf,candidate->len,w,h)&&
                        w==requestedW&&h==requestedH){
                        fb=candidate;break;
                    }
                    esp_camera_fb_return(candidate);
                }
            }
        }
        if (fb) {
            s.gotFrame = true;
            s.bytes = fb->len;
            s.width = requestedW;
            s.height = requestedH;
            // Pruefung der JPEG-Start- und Endmarken; keine vollstaendige Dekodierung.
            s.validJpeg = fb->format == PIXFORMAT_JPEG &&
                fb->buf && fb->len >= 4 &&
                fb->buf[0] == 0xFF && fb->buf[1] == 0xD8 &&
                fb->buf[fb->len-2] == 0xFF && fb->buf[fb->len-1] == 0xD9;
            if (s.retain && s.validJpeg) {
                if (fb->len > JpegWire::MAX_BYTES) s.image.result = JpegWire::TOO_LARGE;
                else {
                    if (usePsram) s.image.data = static_cast<uint8_t*>(heap_caps_malloc(fb->len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                    if (!s.image.data && ESP.getFreeHeap() > fb->len + 32768u)
                        s.image.data = static_cast<uint8_t*>(malloc(fb->len));
                    if (s.image.data) {
                        memcpy(s.image.data,fb->buf,fb->len);
                        s.image.bytes=fb->len; s.image.width=requestedW; s.image.height=requestedH;
                        s.image.result=JpegWire::OK;
                    }
                }
            }
            esp_camera_fb_return(fb);
        }
        s.duration = millis() - start;
        // Es gibt maximal eine laufende Anforderung. Bei Funkabruf auch die Bildkopie weitergeben.
        xQueueSend(results, &s, portMAX_DELAY);
    }
}
}

bool initCamera() {
    if (ready) return true;
    usePsram = psramFound();
    camera_config_t c = {};
    // Kamera LEDC; Pan/Tilt verwendet gemaess V0.9.4a3 MCPWM.
    c.ledc_channel = LEDC_CHANNEL_0;
    c.ledc_timer = LEDC_TIMER_0;
    c.pin_d0 = CAM_PIN_D0;
    c.pin_d1 = CAM_PIN_D1;
    c.pin_d2 = CAM_PIN_D2;
    c.pin_d3 = CAM_PIN_D3;
    c.pin_d4 = CAM_PIN_D4;
    c.pin_d5 = CAM_PIN_D5;
    c.pin_d6 = CAM_PIN_D6;
    c.pin_d7 = CAM_PIN_D7;
    c.pin_xclk = CAM_PIN_XCLK;
    c.pin_pclk = CAM_PIN_PCLK;
    c.pin_vsync = CAM_PIN_VSYNC;
    c.pin_href = CAM_PIN_HREF;
    c.pin_sccb_sda = CAM_PIN_SIOD;
    c.pin_sccb_scl = CAM_PIN_SIOC;
    c.pin_pwdn = CAM_PIN_PWDN;
    c.pin_reset = CAM_PIN_RESET;
    c.xclk_freq_hz = CAM_XCLK_HZ;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size = usePsram ? FRAMESIZE_VGA : FRAMESIZE_QVGA;
    c.jpeg_quality = CAM_JPEG_QUALITY;
    c.fb_location = usePsram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    c.fb_count = usePsram ? 2 : 1;
    c.grab_mode = usePsram ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

    esp_err_t err = esp_camera_init(&c);
    if (err != ESP_OK) {
        Serial.printf("KAMERA INIT FEHLER: 0x%X (%s)\n", (unsigned)err, esp_err_to_name(err));
        return false;
    }
    sensor_t* sensor = esp_camera_sensor_get();
    if (!sensor) {
        Serial.println("KAMERA: Sensor nicht gefunden");
        esp_camera_deinit();
        return false;
    }
    sensorPid = sensor->id.PID;
    sensor->set_hmirror(sensor, (sensorPid == GC2145_PID || sensorPid == GC0308_PID) ? 0 : 1);
    sensor->set_vflip(sensor, sensorPid == OV2640_PID ? 1 : 0);

    // Gleiche wesentliche JPEG-Parameter wie im Originalprojekt.
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 0);
    sensor->set_saturation(sensor, 0);
    sensor->set_whitebal(sensor, 1);
    sensor->set_awb_gain(sensor, 1);
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);

    requests = xQueueCreate(1, sizeof(CaptureRequest));
    results = xQueueCreate(1, sizeof(Snapshot));
    if (!requests || !results ||
        xTaskCreate(captureTask, "jpeg_test", 4096, nullptr, 1, nullptr) != pdPASS) {
        if (requests) vQueueDelete(requests);
        if (results) vQueueDelete(results);
        requests = results = nullptr;
        esp_camera_deinit();
        Serial.println("KAMERA: Kein Speicher fuer Aufnahmetask");
        return false;
    }
    ready = true;
    Serial.println("KAMERA INIT OK");
    printCameraInformation();
    return true;
}

bool requestCameraSnapshot(bool retain,bool qvga,uint8_t quality) {
    if(!JpegWire::validQuality(quality))return false;
    if (!ready) {
        Serial.println("KAMERA NICHT BEREIT");
        return false;
    }
    if (busy || retainedReady) {
        Serial.println("KAMERA BESCHAEFTIGT");
        return false;
    }
    const CaptureRequest cmd={retain,qvga,quality};
    if (xQueueSend(requests, &cmd, 0) == pdTRUE) {
        busy = true;
        Serial.printf("JPEG-Aufnahme gestartet | %s | Q%u %s\n",(qvga||(!usePsram&&!retain))?"QVGA":"VGA",quality,JpegWire::qualityName(quality));
        return true;
    } else {
        Serial.println("JPEG-Aufnahme konnte nicht gestartet werden");
        return false;
    }
}

void updateCamera() {
    if (!ready || !busy) return;
    Snapshot s;
    if (xQueueReceive(results, &s, 0) != pdTRUE) return;
    busy = false;
    last = s;
    last.image = {};
    if (s.retain) { retained=s.image; retainedReady=true; }
    if (s.gotFrame && s.validJpeg) ++successCount;
    else ++errorCount;

    Serial.println("\n==========================");
    Serial.println(s.validJpeg ? "JPEG TEST OK" : "JPEG TEST FEHLER");
    Serial.printf("JPEG-Qualitaet: %u (%s)\n",s.quality,JpegWire::qualityName(s.quality));
    if (s.gotFrame) {
        Serial.printf("Bildgroesse: %u x %u Pixel\n", (unsigned)s.width, (unsigned)s.height);
        Serial.printf("JPEG-Daten: %u Bytes (%.1f KiB)\n", (unsigned)s.bytes, s.bytes / 1024.0);
        Serial.printf("JPEG-Marker: %s\n", s.validJpeg ? "OK" : "FEHLER");
    } else Serial.println("Kein Kamerabild empfangen");
    Serial.printf("Aufnahme inkl. Verwerfen: %lu ms\n", (unsigned long)s.duration);
    Serial.printf("Erfolg: %lu | Fehler: %lu\n", (unsigned long)successCount, (unsigned long)errorCount);
    Serial.printf("Freier Heap: %u Bytes | Freier PSRAM: %u Bytes\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
    Serial.println("==========================");
}

void printCameraInformation() {
    Serial.printf("KAMERA: %s | %s\n", ready ? "BEREIT" : "NICHT BEREIT", busy ? "AUFNAHME" : "RUHE");
    Serial.printf("PSRAM: %s | Sensor PID: 0x%04X\n", usePsram ? "JA" : "NEIN", (unsigned)sensorPid);
    if (!ready) return;
    Serial.printf("JPEG: %s | Qualitaet: %d | XCLK: %d Hz\n",
                  usePsram ? "VGA / QVGA waehlbar" : "QVGA 320 x 240", CAM_JPEG_QUALITY, CAM_XCLK_HZ);
    Serial.printf("Erfolg: %lu | Fehler: %lu\n", (unsigned long)successCount, (unsigned long)errorCount);
    if (last.gotFrame) Serial.printf("Letztes Bild: %u Bytes | Q%u\n", (unsigned)last.bytes,last.quality);
}

bool takeCameraImage(CameraImage& image) {
    if (!retainedReady) return false;
    image=retained; retained={}; retainedReady=false; return true;
}
