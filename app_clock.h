#ifndef APP_CLOCK_H
#define APP_CLOCK_H

// ============================================================================
// CLOCK MODULE (SCREEN_CLOCK): DRAW, UTC/GPS/NTP SYNC, FIELD EDIT, TOUCH
// Included from VRXFILE-FW-TWatch-S3.ino after shared globals and RTC drivers.
// ============================================================================

// Compute weekday from date (0 = Sun, 1 = Mon .. 6 = Sat) and apply UTC offset
void applyUtcOffsetToDateTime(uint16_t year, uint8_t month, uint8_t day,
                              uint8_t hour, uint8_t minute, uint8_t second,
                              int8_t offsetHours, DateTimeRTC &out) {
  int16_t h = (int16_t)hour + (int16_t)offsetHours;
  int16_t d = (int16_t)day;
  int16_t m = (int16_t)month;
  int16_t y = (int16_t)year;

  while (h >= 24) {
    h -= 24;
    d++;
    uint8_t dim = getDaysInMonth((uint8_t)m, (uint16_t)y);
    if (d > dim) {
      d = 1;
      m++;
      if (m > 12) {
        m = 1;
        y++;
      }
    }
  }
  while (h < 0) {
    h += 24;
    d--;
    if (d < 1) {
      m--;
      if (m < 1) {
        m = 12;
        y--;
      }
      d = getDaysInMonth((uint8_t)m, (uint16_t)y);
    }
  }

  static const uint8_t sakamoto[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  int16_t sy = (m < 3) ? (y - 1) : y;
  uint8_t dow = (uint8_t)((sy + sy / 4 - sy / 100 + sy / 400 + sakamoto[m - 1] + d) % 7);

  out.year      = (uint16_t)y;
  out.month     = (uint8_t)m;
  out.day       = (uint8_t)d;
  out.hour      = (uint8_t)h;
  out.minute    = minute;
  out.second    = second;
  out.dayOfWeek = dow;
}

// Sync RTC clock from GPS (when valid GPS fix is available)
bool syncClockFromGPS() {
  if (!(gps.location.isValid() && gps.date.isValid() && gps.time.isValid() && gps.date.year() >= 2020)) {
    return false;
  }
  applyUtcOffsetToDateTime((uint16_t)gps.date.year(),
                           (uint8_t)gps.date.month(),
                           (uint8_t)gps.date.day(),
                           (uint8_t)gps.time.hour(),
                           (uint8_t)gps.time.minute(),
                           (uint8_t)gps.time.second(),
                           utcOffset,
                           editTime);
  writeRTC(editTime);
  rtcTime = editTime;
  snprintf(clockSyncStatusMsg, sizeof(clockSyncStatusMsg), "GPS SYNC OK");
  clockSyncStatusMs = millis();
  return true;
}

// Sync RTC clock from standard NTP server (when Wi-Fi is connected)
bool syncClockFromNTP() {
  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    return false;
  }
  snprintf(clockSyncStatusMsg, sizeof(clockSyncStatusMsg), "SYNCING NTP...");
  clockSyncStatusMs = millis();
  renderCurrentScreen();

  configTime((long)utcOffset * 3600L, 0, NTP_SERVER_PRIMARY, NTP_SERVER_SECONDARY);
  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 4000)) {
    editTime.year      = (uint16_t)(timeinfo.tm_year + 1900);
    editTime.month     = (uint8_t)(timeinfo.tm_mon + 1);
    editTime.day       = (uint8_t)timeinfo.tm_mday;
    editTime.hour      = (uint8_t)timeinfo.tm_hour;
    editTime.minute    = (uint8_t)timeinfo.tm_min;
    editTime.second    = (uint8_t)timeinfo.tm_sec;
    editTime.dayOfWeek = (uint8_t)(timeinfo.tm_wday % 7);
    writeRTC(editTime);
    rtcTime = editTime;
    snprintf(clockSyncStatusMsg, sizeof(clockSyncStatusMsg), "NTP SYNC OK");
    clockSyncStatusMs = millis();
    return true;
  }
  snprintf(clockSyncStatusMsg, sizeof(clockSyncStatusMsg), "NTP SYNC ERR");
  clockSyncStatusMs = millis();
  return false;
}

// Adjust selected Clock field by delta (-1 or +1)
void adjustClockField(int8_t delta) {
  switch (activeField) {
    case FIELD_HOUR:
      editTime.hour = (editTime.hour + 24 + delta) % 24;
      break;
    case FIELD_MIN:
      editTime.minute = (editTime.minute + 60 + delta) % 60;
      break;
    case FIELD_SEC:
      editTime.second = (editTime.second + 60 + delta) % 60;
      break;
    case FIELD_UTC:
      utcOffset += delta;
      if (utcOffset > 14)  utcOffset = -12;
      if (utcOffset < -12) utcOffset = 14;
      break;
    case FIELD_MONTH: {
      int16_t m = (int16_t)editTime.month + delta;
      if (m > 12) m = 1;
      if (m < 1)  m = 12;
      editTime.month = (uint8_t)m;
      uint8_t maxD = getDaysInMonth(editTime.month, editTime.year);
      if (editTime.day > maxD) editTime.day = maxD;
      break;
    }
    case FIELD_YEAR: {
      int16_t y = (int16_t)editTime.year + delta;
      if (y > 2099) y = 2000;
      if (y < 2000) y = 2099;
      editTime.year = (uint16_t)y;
      uint8_t maxD = getDaysInMonth(editTime.month, editTime.year);
      if (editTime.day > maxD) editTime.day = maxD;
      break;
    }
    case FIELD_DAY: {
      uint8_t maxD = getDaysInMonth(editTime.month, editTime.year);
      int16_t d = (int16_t)editTime.day + delta;
      if (d > maxD) d = 1;
      if (d < 1)    d = maxD;
      editTime.day = (uint8_t)d;
      break;
    }
    case FIELD_DOW:
      editTime.dayOfWeek = (editTime.dayOfWeek + 7 + delta) % 7;
      break;
  }
}

// Draw Clock screen (view and edit time/date)
void drawClockScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightGearIcon(isEditingClock);

  const DateTimeRTC &dt = isEditingClock ? editTime : rtcTime;

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font2);
  if (isEditingClock) {
    if (clockSyncStatusMsg[0] != '\0' && (millis() - clockSyncStatusMs < 2500UL)) {
      bool syncOk = (strstr(clockSyncStatusMsg, "OK") != NULL);
      canvas.setTextColor(syncOk ? COLOR_GREEN : COLOR_WARN, COLOR_BG);
      canvas.drawString(clockSyncStatusMsg, 120, 38);
    } else {
      canvas.setTextColor(COLOR_WARN, COLOR_BG);
      canvas.drawString("EDIT MODE (Tap value)", 120, 38);
    }
  } else {
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("REAL TIME CLOCK", 120, 38);
  }

  int16_t row1Y = 92;
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);

  char buf[16];
  snprintf(buf, sizeof(buf), "%02u", dt.hour);
  canvas.drawString(buf, 28, row1Y);
  canvas.drawString(":", 52, row1Y);

  snprintf(buf, sizeof(buf), "%02u", dt.minute);
  canvas.drawString(buf, 76, row1Y);
  canvas.drawString(":", 100, row1Y);

  snprintf(buf, sizeof(buf), "%02u", dt.second);
  canvas.drawString(buf, 124, row1Y);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  snprintf(buf, sizeof(buf), "UTC%+d", (int16_t)utcOffset);
  canvas.drawString(buf, 192, row1Y);

  int16_t row2Y = 142;
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);

  snprintf(buf, sizeof(buf), "%02u", dt.day);
  canvas.drawString(buf, 26, row2Y);
  canvas.drawString(".", 48, row2Y);

  snprintf(buf, sizeof(buf), "%02u", dt.month);
  canvas.drawString(buf, 70, row2Y);
  canvas.drawString(".", 92, row2Y);

  snprintf(buf, sizeof(buf), "%04u", dt.year);
  canvas.drawString(buf, 132, row2Y);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_BG);
  canvas.drawString(DOW_NAMES[dt.dayOfWeek % 7], 204, row2Y);

  if (isEditingClock) {
    int16_t ulX = 0, ulW = 30, ulY = row1Y + 16;
    switch (activeField) {
      case FIELD_HOUR:  ulX = 10;  ulW = 36; ulY = row1Y + 16; break;
      case FIELD_MIN:   ulX = 58;  ulW = 36; ulY = row1Y + 16; break;
      case FIELD_SEC:   ulX = 106; ulW = 36; ulY = row1Y + 16; break;
      case FIELD_UTC:   ulX = 160; ulW = 64; ulY = row1Y + 14; break;
      case FIELD_DAY:   ulX = 8;   ulW = 36; ulY = row2Y + 16; break;
      case FIELD_MONTH: ulX = 52;  ulW = 36; ulY = row2Y + 16; break;
      case FIELD_YEAR:  ulX = 98;  ulW = 68; ulY = row2Y + 16; break;
      case FIELD_DOW:   ulX = 180; ulW = 48; ulY = row2Y + 14; break;
    }
    canvas.fillRect(ulX, ulY, ulW, 3, COLOR_WARN);

    // Decrement button (left triangle)
    canvas.fillRoundRect(8, 184, 50, 46, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(8, 184, 50, 46, 8, COLOR_ACCENT);
    canvas.fillTriangle(21, 207, 43, 194, 43, 220, COLOR_ACCENT);

    // GPS sync button (active when GPS fix is available)
    bool gpsReady = gps.location.isValid() && gps.date.isValid() && gps.time.isValid() && (gps.date.year() >= 2020);
    uint16_t gpsFill = gpsReady ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
    uint16_t gpsBord = gpsReady ? COLOR_GREEN : COLOR_HEX_BORDER;
    uint16_t gpsText = gpsReady ? COLOR_GREEN : COLOR_SUBTEXT;
    canvas.fillRoundRect(63, 184, 54, 46, 8, gpsFill);
    canvas.drawRoundRect(63, 184, 54, 46, 8, gpsBord);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(gpsText, gpsFill);
    canvas.drawString("GPS", 90, 207);

    // NTP sync button (active when Wi-Fi is connected)
    bool ntpReady = (WiFi.status() == WL_CONNECTED);
    uint16_t ntpFill = ntpReady ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
    uint16_t ntpBord = ntpReady ? COLOR_ACCENT : COLOR_HEX_BORDER;
    uint16_t ntpText = ntpReady ? COLOR_ACCENT : COLOR_SUBTEXT;
    canvas.fillRoundRect(123, 184, 54, 46, 8, ntpFill);
    canvas.drawRoundRect(123, 184, 54, 46, 8, ntpBord);
    canvas.setTextColor(ntpText, ntpFill);
    canvas.drawString("NTP", 150, 207);

    // Increment button (right triangle)
    canvas.fillRoundRect(182, 184, 50, 46, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(182, 184, 50, 46, 8, COLOR_ACCENT);
    canvas.fillTriangle(219, 207, 197, 194, 197, 220, COLOR_ACCENT);
  }
}

// Handle touch input on Clock screen (SCREEN_CLOCK)
void handleClockScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    isEditingClock = false;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (x >= 196 && y <= 34) {
    if (!isEditingClock) {
      editTime = rtcTime;
      activeField = FIELD_HOUR;
      isEditingClock = true;
    } else {
      writeRTC(editTime);
      rtcTime = editTime;
      isEditingClock = false;
    }
    renderCurrentScreen();
    return;
  }

  if (isEditingClock) {
    if (y >= 70 && y <= 114) {
      if (x < 52)                   activeField = FIELD_HOUR;
      else if (x >= 52 && x < 100)  activeField = FIELD_MIN;
      else if (x >= 100 && x < 152) activeField = FIELD_SEC;
      else                          activeField = FIELD_UTC;
      renderCurrentScreen();
      return;
    }

    if (y >= 120 && y <= 165) {
      if (x < 48)                  activeField = FIELD_DAY;
      else if (x >= 48 && x < 92)  activeField = FIELD_MONTH;
      else if (x >= 92 && x < 172) activeField = FIELD_YEAR;
      else                         activeField = FIELD_DOW;
      renderCurrentScreen();
      return;
    }

    if (y >= 180 && x >= 6 && x <= 60) {
      adjustClockField(-1);
      renderCurrentScreen();
      return;
    }

    // GPS clock sync button
    if (y >= 180 && x >= 61 && x <= 119) {
      syncClockFromGPS();
      renderCurrentScreen();
      return;
    }

    // NTP clock sync button
    if (y >= 180 && x >= 121 && x <= 179) {
      syncClockFromNTP();
      renderCurrentScreen();
      return;
    }

    if (y >= 180 && x >= 180 && x <= 234) {
      adjustClockField(+1);
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_CLOCK_H
