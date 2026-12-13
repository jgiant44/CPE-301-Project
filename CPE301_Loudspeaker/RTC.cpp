// CPE 301
// Group 44
// James Giant
// Chantal Ebonia
// CPE301: DS3231 RTC reading/writing using its BCD register map.
// GPIO21 SDA, GPIO22 SCL; DS3231 seven-bit I2C address 0x68.
#include <Arduino.h>

#include "RTC.h"
#include <cstdio>
#include <cstring>

namespace {
constexpr uint8_t RTC_ADDR = 0x68;

uint8_t fromBCD(uint8_t raw) {
  return (uint8_t)((raw >> 4) * 10 + (raw & 0x0F));
}
uint8_t toBCD(uint8_t value) {
  return (uint8_t)(((value / 10) << 4) | (value % 10));
}
bool plausibleBCD(uint8_t raw) {
  return ((raw & 0x0F) < 10) && (((raw >> 4) & 0x0F) < 10);
}

bool readRegisters(uint8_t start, uint8_t* buf, size_t count);
bool writeRegisters(uint8_t start, const uint8_t* buf, size_t count);

bool leapYear(int year) {
  return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}
uint8_t daysInMonth(int year, int month) {
  static const uint8_t monthDays[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  if (month < 1 || month > 12) return 0;
  if (month == 2 && leapYear(year)) return 29;
  return monthDays[month - 1];
}

bool validDateTime(const RTCDateTime& t) {
  return t.year >= 2000 && t.year <= 2199 &&
         t.month >= 1 && t.month <= 12 &&
         t.day >= 1 && t.day <= daysInMonth(t.year, t.month) &&
         t.hour <= 23 && t.minute <= 59 && t.second <= 59;
}

// 1=Sunday, ... 7=Saturday (register 03h).
uint8_t weekday(const RTCDateTime& t) {
  static const int monthOffsets[] = {0,3,2,5,0,3,5,1,4,6,2,4};
  int y = t.year;
  if (t.month < 3) --y;
  int day = (y + y/4 - y/100 + y/400 + monthOffsets[t.month-1] + t.day) % 7;
  return (uint8_t)(day + 1);
}
} // namespace

RTCStatus rtcRead(RTCDateTime& out) {
  uint8_t bytes[7] = {};
  uint8_t status = 0;
  if (!readRegisters(0x00, bytes, sizeof(bytes)) ||
      !readRegisters(0x0F, &status, 1)) return RTC_OFFLINE;

  // Datasheet: oscillator-stop flag (OSF) bit 7 must be cleared after setting time.
  if ((status & 0x80) != 0) return RTC_UNSET;

  RTCDateTime t;
  // Strip unrelated control/century bits before BCD decoding.
  uint8_t ss = bytes[0] & 0x7F;
  uint8_t mm = bytes[1] & 0x7F;
  uint8_t hr = bytes[2];
  uint8_t day = bytes[4] & 0x3F;
  uint8_t month = bytes[5] & 0x1F;
  uint8_t year = bytes[6];
  if (!plausibleBCD(ss) || !plausibleBCD(mm) ||
      !plausibleBCD(day) || !plausibleBCD(month) || !plausibleBCD(year))
    return RTC_UNSET;

  t.second = fromBCD(ss);
  t.minute = fromBCD(mm);
  if (hr & 0x40) { // 12-hour mode, bit 5 is PM indicator
    if (!plausibleBCD(hr & 0x1F)) return RTC_UNSET;
    int h12 = fromBCD(hr & 0x1F);
    if (h12 < 1 || h12 > 12) return RTC_UNSET;
    t.hour = (uint8_t)((h12 % 12) + ((hr & 0x20) ? 12 : 0));
  } else {
    if (!plausibleBCD(hr & 0x3F)) return RTC_UNSET;
    t.hour = fromBCD(hr & 0x3F);
  }
  t.day = fromBCD(day);
  t.month = fromBCD(month);
  t.year = (uint16_t)(2000 + fromBCD(year) + ((bytes[5] & 0x80) ? 100 : 0));
  if (!validDateTime(t)) return RTC_UNSET;
  out = t;
  return RTC_VALID;
}

bool rtcSet(const RTCDateTime& t) {
  if (!validDateTime(t)) return false;
  uint8_t registers[7] = {
    toBCD(t.second),
    toBCD(t.minute),
    toBCD(t.hour),  // use 24-hour mode
    toBCD(weekday(t)),
    toBCD(t.day),
    (uint8_t)(toBCD(t.month) | ((t.year >= 2100) ? 0x80 : 0)),
    toBCD((uint8_t)(t.year % 100))
  };
  if (!writeRegisters(0x00, registers, sizeof(registers))) return false;

  // Preserve all other status bits, clear only oscillator-stop flag (OSF).
  uint8_t status = 0;
  if (!readRegisters(0x0F, &status, 1)) return false;
  status &= 0x7F;
  return writeRegisters(0x0F, &status, 1);
}

bool rtcSetFromBuildTime(const char* compileDate, const char* compileTime) {
  // Build host's local wall-clock time; intended for first-time initialization
  // only. The host timezone and compile/upload delay affect initial accuracy.
  static const char* months[] = {"Jan","Feb","Mar","Apr","May","Jun",
                                  "Jul","Aug","Sep","Oct","Nov","Dec"};
  char mon[4] = {};
  int d, y, hh, mm, ss;
  if (sscanf(compileDate, "%3s %d %d", mon, &d, &y) != 3 ||
      sscanf(compileTime, "%d:%d:%d", &hh, &mm, &ss) != 3) return false;
  int month = 0;
  for (int i = 0; i < 12; ++i) {
    if (strcmp(months[i], mon) == 0) { month = i + 1; break; }
  }
  RTCDateTime t;
  t.year = y; t.month = month; t.day = d;
  t.hour = hh; t.minute = mm; t.second = ss;
  return rtcSet(t);
}

// BUS SUPPORT: Wire transports bytes. Register decoding and checks are above.
#include <Wire.h>
bool rtcBegin(int sdaPin, int sclPin) {
  if (!Wire.begin(sdaPin, sclPin, 100000)) return false;
  Wire.setTimeOut(30);
  // A missing module is not fatal: rtcRead() will return RTC_OFFLINE.
  return true;
}

namespace {
bool readRegisters(uint8_t start, uint8_t* buf, size_t count) {
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(start);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(RTC_ADDR, count, true) != count) return false;
  for (size_t i = 0; i < count; ++i) {
    if (!Wire.available()) return false;
    buf[i] = (uint8_t)Wire.read();
  }
  return true;
}

bool writeRegisters(uint8_t start, const uint8_t* buf, size_t count) {
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(start);
  for (size_t i = 0; i < count; ++i) Wire.write(buf[i]);
  return Wire.endTransmission(true) == 0;
}
}
