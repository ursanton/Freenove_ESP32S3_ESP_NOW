#include "JpegTransfer.h"
#include "JpegProtocol.h"
#include "Camera.h"
#include "Config.h"
#include <esp_now.h>
#include <stdlib.h>
using namespace JpegWire;
namespace {
enum State {IDLE, CAPTURING, AVAILABLE};
State state=IDLE;
uint32_t session=0, touched=0;
uint8_t sessionMode=0;
CameraImage image={};
uint32_t checksum=0;
void clear(){
 free(image.data);image={};state=IDLE;checksum=0;
}
void sendMeta(){
 Meta m={META,session,sessionMode,image.result,(uint32_t)image.bytes,image.width,image.height,checksum,image.quality};
 esp_now_send(CONTROLLER_MAC,reinterpret_cast<const uint8_t*>(&m),sizeof(m));
}
}
void handleJpegRequest(const uint8_t* data,size_t len,uint8_t mode,bool connected){
 if(!connected||len!=sizeof(Request))return;
 Request p;memcpy(&p,data,sizeof(p));
 if(p.mode!=mode)return;
 if(p.type==GET){
  if(!JpegWire::validOptions(p.index))return;
  if(state==CAPTURING)return; // retry will get metadata after capture
  if(state==AVAILABLE&&p.id==session&&p.mode==sessionMode){touched=millis();sendMeta();return;}
  clear();
  if(!requestCameraSnapshot(true,JpegWire::optionResolution(p.index)==JpegWire::RES_QVGA,JpegWire::optionQuality(p.index)))return; // retry when camera finishes local capture
  session=p.id;sessionMode=p.mode;touched=millis();state=CAPTURING;
  return;
 }
 if(state!=AVAILABLE||p.id!=session||p.mode!=sessionMode)return;
 if(p.type==DONE){Serial.println("JPEG-Transfer beendet; Bildspeicher frei");clear();return;}
 if(p.type!=READ||image.result!=JpegWire::OK||!image.data)return;
 size_t n=payloadSize(image.bytes,p.index);if(!n)return;
 touched=millis();
 Data packet={};packet.header={DATA,session,sessionMode,p.index};
 memcpy(packet.payload,image.data+uint32_t(p.index)*CHUNK,n);
 esp_now_send(CONTROLLER_MAC,reinterpret_cast<const uint8_t*>(&packet),sizeof(Request)+n);
}
void serviceJpegTransfer(bool connected,uint8_t mode){
 if(state==CAPTURING&&takeCameraImage(image)){
  if(!connected||mode!=sessionMode){clear();return;}
  checksum=image.data?crc32(image.data,image.bytes):0;state=AVAILABLE;touched=millis();
  Serial.printf("JPEG bereit: %u Bytes | CRC32: %08lX\n",(unsigned)image.bytes,(unsigned long)checksum);
  sendMeta();
 }
 if(state==AVAILABLE&&(!connected||mode!=sessionMode||millis()-touched>=15000)){
  clear();Serial.println("JPEG-Speicher freigegeben (Timeout/Funkwechsel)");
 }
}
