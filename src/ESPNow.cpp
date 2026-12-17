#include "ESPNow.h"
#include "Config.h"
#include "PanTilt.h"
#include "JpegProtocol.h"
#include "JpegTransfer.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
// Wire protocol: existing PING/PONG = 6 bytes; servo packets = 12 bytes.
enum : uint8_t { SERVO_COMMAND=3, SERVO_ACK=4, SERVO_STATUS_REQUEST=5, SERVO_STATUS=6 };
enum : uint8_t { CMD_ENABLE=1,CMD_DISABLE,CMD_LEFT,CMD_RIGHT,CMD_UP,CMD_DOWN,CMD_CENTER,CMD_STOP };
enum : uint8_t { FLAG_ENABLED=1,FLAG_MOVING=2,FLAG_INITIALIZED=4,FLAG_ACCEPTED=8 };
struct __attribute__((packed)) ServoPacket {
 uint8_t type; uint32_t number; uint8_t mode; uint8_t command;
 int16_t pan,tilt; uint8_t flags;
};
static_assert(sizeof(ServoPacket)==12,"ServoPacket size");
struct Rx { uint8_t len; uint8_t data[12]; uint32_t time; };
static QueueHandle_t queue=nullptr;
static RadioStatus st={};
static RadioMode mode=MODE_STANDARD;
static bool servoLinkExpired=false, cached=false;
static ServoPacket lastReply={};
RadioMode getRadioMode(){return mode;}
const char* getRadioModeName(){return mode==MODE_LR250?"LR-250":"STANDARD";}
RadioStatus getRadioStatus(){return st;}
static bool check(const char* label,esp_err_t e){Serial.printf("%s: %s\n",label,esp_err_to_name(e));return e==ESP_OK;}
static bool apply(RadioMode m){
 if(!check("Funkrate",esp_wifi_config_espnow_rate(WIFI_IF_STA,m==MODE_LR250?WIFI_PHY_RATE_LORA_250K:WIFI_PHY_RATE_1M_L)))return false;
 if(mode!=m)st.modeChanges++;
 mode=m;st.mode=m;Serial.printf("Funkmodus: %s\n",getRadioModeName());return true;
}
static void receive(const uint8_t* mac,const uint8_t* data,int len){
 if(!mac||!data||!queue||memcmp(mac,CONTROLLER_MAC,6)||(len!=6&&len!=12&&len!=sizeof(JpegWire::Request)))return;
 Rx r={};r.len=len;r.time=millis();memcpy(r.data,data,len);xQueueSend(queue,&r,0);
}
static bool send(const void* data,size_t n){
 esp_err_t e=esp_now_send(CONTROLLER_MAC,(const uint8_t*)data,n);
 if(e!=ESP_OK){st.sendErrors++;Serial.printf("Sendefehler: %s\n",esp_err_to_name(e));return false;}return true;
}
// Independent local servo watchdog. Radio/JPEG keep their original timeout.
static void serviceServoLink(){
 if(st.connected && !servoLinkExpired && millis()-st.lastPingTime>=SERVO_LINK_TIMEOUT_MS){
  servoLinkExpired=true;
  stopPanTilt(); // also cancels a pending PARK/PWM OFF
  Serial.println("SERVO FUNKAUSFALL: STOP; PWM bleibt unveraendert");
 }
}
static void ping(const Rx& r){
 RadioMessage p;memcpy(&p,r.data,sizeof(p));
 if(p.type!=MSG_PING||p.mode>MODE_LR250||millis()-r.time>=SERVO_LINK_TIMEOUT_MS)return;
 st.receivedPings++;st.lastPingNumber=p.number;st.lastPingTime=r.time;
 if(mode!=(RadioMode)p.mode&&!apply((RadioMode)p.mode))return;
 if(!st.connected)Serial.println("CONTROLLER VERBUNDEN");
 st.connected=true;servoLinkExpired=false;p.type=MSG_PONG;
 if(send(&p,sizeof(p))){st.sentPongs++;Serial.printf("%s | PONG: %lu\n",getRadioModeName(),(unsigned long)p.number);}
}
static ServoPacket reply(const ServoPacket& p,bool accepted){
 PanTiltStatus s=getPanTiltStatus();ServoPacket a={};
 a.type=p.type==SERVO_STATUS_REQUEST?SERVO_STATUS:SERVO_ACK;
 a.number=p.number;a.mode=mode;a.command=p.command;a.pan=s.pan;a.tilt=s.tilt;
 a.flags=(s.enabled?FLAG_ENABLED:0)|(s.moving|| (s.enabled&&(s.pan!=s.targetPan||s.tilt!=s.targetTilt))?FLAG_MOVING:0)|(s.initialized?FLAG_INITIALIZED:0)|(accepted?FLAG_ACCEPTED:0);
 return a;
}
static void servo(const Rx& r){
 ServoPacket p;memcpy(&p,r.data,sizeof(p));
 if((p.type!=SERVO_COMMAND&&p.type!=SERVO_STATUS_REQUEST)||p.mode!=mode||!st.connected||servoLinkExpired||millis()-st.lastPingTime>=SERVO_LINK_TIMEOUT_MS||millis()-r.time>=SERVO_LINK_TIMEOUT_MS)return;
 // A retry gets the original acknowledgement, never a second movement.
 if(cached&&p.number==lastReply.number){send(&lastReply,sizeof(lastReply));return;}
 bool ok=true;PanTiltStatus s=getPanTiltStatus();
 if(p.type==SERVO_COMMAND){
  if(!s.initialized)ok=false;
  else switch(p.command){
   case CMD_ENABLE: ok=enablePanTilt();break;
   case CMD_DISABLE: disablePanTilt();break;
   case CMD_STOP: stopPanTilt();break;
   case CMD_LEFT: case CMD_RIGHT: case CMD_UP: case CMD_DOWN: case CMD_CENTER:
    if(!s.enabled||s.parking){ok=false;break;}
    if(p.command==CMD_LEFT)movePan(-SERVO_COMMAND_STEP);
    if(p.command==CMD_RIGHT)movePan(SERVO_COMMAND_STEP);
    if(p.command==CMD_UP)moveTilt(-SERVO_COMMAND_STEP);
    if(p.command==CMD_DOWN)moveTilt(SERVO_COMMAND_STEP);
    if(p.command==CMD_CENTER)centerPanTilt();
    break;
   default:ok=false;break;
  }
  Serial.printf("SERVO %lu CMD %u: %s\n",(unsigned long)p.number,p.command,ok?"OK":"ABGELEHNT");
 }
 lastReply=reply(p,ok);cached=true;send(&lastReply,sizeof(lastReply));
}
static void cleanup(bool started){if(started)esp_now_deinit();if(queue){vQueueDelete(queue);queue=nullptr;}st.initialized=false;}
bool initESPNow(){
 st={};servoLinkExpired=false;cached=false;WiFi.mode(WIFI_STA);WiFi.disconnect();delay(200);
 uint8_t mac[6];WiFi.macAddress(mac);Serial.println(WiFi.macAddress());
 if(memcmp(mac,FREENOVE_MAC,6)){Serial.println("Falsches Zielgeraet");return false;}
 if(!check("Power Save AUS",esp_wifi_set_ps(WIFI_PS_NONE))||!check("STANDARD + LR",esp_wifi_set_protocol(WIFI_IF_STA,WIFI_PROTOCOL_11B|WIFI_PROTOCOL_11G|WIFI_PROTOCOL_11N|WIFI_PROTOCOL_LR))||!check("Funkkanal",esp_wifi_set_channel(WIFI_CHANNEL,WIFI_SECOND_CHAN_NONE)))return false;
 queue=xQueueCreate(ESP_NOW_QUEUE_LENGTH,sizeof(Rx));if(!queue)return false;
 if(!check("ESP-NOW",esp_now_init())){cleanup(false);return false;}
 esp_now_peer_info_t peer={};memcpy(peer.peer_addr,CONTROLLER_MAC,6);peer.channel=WIFI_CHANNEL;peer.ifidx=WIFI_IF_STA;
 if(!check("Peer",esp_now_add_peer(&peer))||!check("Empfang",esp_now_register_recv_cb(receive))||!apply(MODE_STANDARD)){cleanup(true);return false;}
 st.initialized=true;Serial.println("ESP-NOW V0.9.7b bereit (Freenove)");return true;
}
void updateESPNow(){
 if(!st.initialized)return;
 serviceServoLink();
 Rx r;while(xQueueReceive(queue,&r,0)==pdTRUE){serviceServoLink();if(r.len==6)ping(r);else if(r.len==12)servo(r);else handleJpegRequest(r.data,r.len,mode,st.connected&&millis()-st.lastPingTime<CONNECTION_TIMEOUT_MS);}
 serviceServoLink();
 if(st.connected&&millis()-st.lastPingTime>=CONNECTION_TIMEOUT_MS){st.connected=false;Serial.println("CONTROLLER OFFLINE");}
}
void resetRadioStatistics(){st.receivedPings=st.sentPongs=st.sendErrors=st.modeChanges=0;Serial.println("Funkstatistik RESET");}
void printRadioInformation(){Serial.printf("ESP-NOW V0.9.7b | Init: %s | %s | %s | CH:%d\nPING: %lu | PONG angenommen: %lu | Fehler: %lu | Wechsel: %lu\n",st.initialized?"JA":"NEIN",st.connected?"AKTIV":"OFFLINE",getRadioModeName(),WIFI_CHANNEL,(unsigned long)st.receivedPings,(unsigned long)st.sentPongs,(unsigned long)st.sendErrors,(unsigned long)st.modeChanges);}
