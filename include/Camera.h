#pragma once
#include <Arduino.h>
struct CameraImage {
 uint8_t* data; size_t bytes; uint16_t width,height; uint8_t result; uint8_t quality;
};
bool initCamera();
bool requestCameraSnapshot(bool retain=false, bool qvga=false, uint8_t quality=15);
void updateCamera();
void printCameraInformation();
// Transfers ownership of retained data to caller (free() when finished).
bool takeCameraImage(CameraImage& image);
