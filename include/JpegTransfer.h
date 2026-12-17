#pragma once
#include <Arduino.h>
void handleJpegRequest(const uint8_t* data,size_t len,uint8_t mode,bool connected);
void serviceJpegTransfer(bool connected,uint8_t mode);
