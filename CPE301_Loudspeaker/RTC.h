// CPE 301
// Group 44
// James Giant
// Chantal Ebonia
#pragma once

#include <stdint.h>

// DS3231 bare-register interface over Arduino-ESP32 Wire (I2C).
// No RTClib dependency and no Arduino Serial API.
struct RTCDateTime {
  uint16_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
};

enum RTCStatus : uint8_t {
  RTC_OFFLINE,  // No acknowledgment / I2C transfer failed.
  RTC_UNSET,    // DS3231 OSF set: time must be established.
  RTC_VALID     // Time/date read and OSF cleared.
};

bool rtcBegin(int sdaPin = 21, int sclPin = 22);
RTCStatus rtcRead(RTCDateTime& out);
bool rtcSet(const RTCDateTime& dt);
bool rtcSetFromBuildTime(const char* compileDate, const char* compileTime);
