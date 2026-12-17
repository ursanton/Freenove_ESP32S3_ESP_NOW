#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// Never exceeds the 250-byte ESP-NOW payload used by the existing firmware.
namespace JpegWire {
constexpr uint16_t CHUNK = 224;
constexpr uint32_t MAX_BYTES = 96 * 1024;
enum Type : uint8_t { GET=7, META=8, READ=9, DATA=10, DONE=11 };
// GET.index: bit 0 = resolution, high byte = JPEG quality.
// READ.index remains the chunk number.
enum Resolution : uint16_t { RES_VGA=0, RES_QVGA=1 };
inline bool validResolution(uint16_t r){return r==RES_VGA||r==RES_QVGA;}
inline uint16_t imageWidth(uint16_t r){return r==RES_QVGA?320:640;}
inline uint16_t imageHeight(uint16_t r){return r==RES_QVGA?240:480;}
inline const char* resolutionName(uint16_t r){return r==RES_QVGA?"QVGA":"VGA";}
constexpr uint8_t QUALITY_HIGH=10, QUALITY_NORMAL=15, QUALITY_ECO=25;
inline bool validQuality(uint8_t q){return q==QUALITY_HIGH||q==QUALITY_NORMAL||q==QUALITY_ECO;}
inline const char* qualityName(uint8_t q){return q==QUALITY_HIGH?"HOCH":q==QUALITY_ECO?"SPARSAM":"NORMAL";}
inline uint16_t getOptions(uint16_t resolution,uint8_t quality){return uint16_t(quality)<<8|resolution;}
inline bool validOptions(uint16_t options){return validResolution(options&0xff)&&validQuality(options>>8);}
inline uint16_t optionResolution(uint16_t options){return options&0xff;}
inline uint8_t optionQuality(uint16_t options){return options>>8;}
enum Result : uint8_t { OK=0, CAPTURE_ERROR=1, TOO_LARGE=2 };
struct __attribute__((packed)) Request {
 uint8_t type; uint32_t id; uint8_t mode; uint16_t index;
};
struct __attribute__((packed)) Meta {
 uint8_t type; uint32_t id; uint8_t mode; uint8_t result;
 uint32_t bytes; uint16_t width,height; uint32_t crc; uint8_t quality;
};
struct __attribute__((packed)) Data {
 Request header; uint8_t payload[CHUNK];
};
static_assert(sizeof(Request)==8,"JPEG request size");
static_assert(sizeof(Meta)==20,"JPEG meta size");
static_assert(sizeof(Data)==232,"JPEG data size");
inline uint16_t count(uint32_t size){return (size+CHUNK-1)/CHUNK;}
inline size_t payloadSize(uint32_t size,uint16_t index){
 uint32_t offset=uint32_t(index)*CHUNK;
 if(offset>=size)return 0;
 return size-offset<CHUNK?size-offset:CHUNK;
}
inline uint32_t crc32(const uint8_t* p,size_t n){
 uint32_t crc=0xffffffffu;
 for(size_t i=0;i<n;++i){crc^=p[i];for(int j=0;j<8;++j)crc=(crc>>1)^(0xedb88320u & (0u-(crc&1u)));}
 return ~crc;
}
// Parse the SOF dimensions, including bounds checks. Do not trust
// camera driver dimensions immediately after a sensor resolution switch.
inline bool jpegDimensions(const uint8_t* p,size_t n,uint16_t& w,uint16_t& h){
 if(!p||n<4||p[0]!=0xff||p[1]!=0xd8)return false;
 size_t i=2;
 while(i<n){
  if(p[i++]!=0xff)return false;
  while(i<n&&p[i]==0xff)++i;
  if(i>=n)return false;
  uint8_t m=p[i++];
  if(m==0xda||m==0xd9||m==0)return false;
  if(m==0x01||(m>=0xd0&&m<=0xd7))continue;
  if(n-i<2)return false;
  size_t len=(size_t(p[i])<<8)|p[i+1];
  if(len<2||len>n-i)return false;
  bool sof=(m>=0xc0&&m<=0xcf&&m!=0xc4&&m!=0xc8&&m!=0xcc);
  if(sof){
   if(len<8)return false;
   h=(uint16_t(p[i+3])<<8)|p[i+4];
   w=(uint16_t(p[i+5])<<8)|p[i+6];
   return w&&h;
  }
  i+=len;
 }
 return false;
}
inline bool markers(const uint8_t* p,size_t n){
 return p&&n>=4&&p[0]==0xff&&p[1]==0xd8&&p[n-2]==0xff&&p[n-1]==0xd9;
}
}
