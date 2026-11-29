#ifndef APP_GPS_H
#define APP_GPS_H

// ============================================================================
// GPS MODULE (SCREEN_GPS)
// Extracted from VRXFILE-FW-TWatch-S3.ino: UART control, NMEA GSV/GSA parser,
// u-blox UBX-MON-VER / UBX-MON-RF parser & poller, 3-page UI, and touch handler.
// ============================================================================

// Reset cached u-blox UBX-MON-VER / UBX-MON-RF telemetry and binary RX state
void resetGpsUbxState() {
  memset(&gpsMonVer, 0, sizeof(gpsMonVer));
  memset(&gpsMonRf, 0, sizeof(gpsMonRf));
  ubxRxState = UBX_RX_SYNC1;
  ubxRxLen = 0;
  ubxRxIdx = 0;
  lastGpsUbxVerPollMs = 0;
  lastGpsUbxRfPollMs  = 0;
}

// Configure GPS UART pins: active UART when GPS is enabled, high-impedance INPUT when GPS is disabled
void applyGpsUartState() {
  if (settingPowerGps) {
    if (!gpsUartActive) {
      GPSSerial.begin(currentGpsBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
      gpsUartActive = true;
    }
  } else {
    if (gpsUartActive) {
      GPSSerial.end();
      gpsUartActive = false;
    }
    // High-impedance INPUT (no pull-up / no drive) prevents current leakage into powered-off GPS module
    pinMode(GPS_RX_PIN, INPUT);
    pinMode(GPS_TX_PIN, INPUT);
    resetGpsUbxState();
  }
}

// 3-page toggle button in top-right corner of GPS screen (1/3, 2/3, 3/3)
void drawTopRightGpsPageIcon() {
  uint16_t col = COLOR_ACCENT;
  const char* lbl = "1/3";
  if (gpsPage == 1) {
    col = COLOR_GREEN;
    lbl = "2/3";
  } else if (gpsPage == 2) {
    col = COLOR_WARN;
    lbl = "3/3";
  }

  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, col);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(col, COLOR_HEX_FILL);
  canvas.drawString(lbl, 220, 14);
}

// Satellite color by GNSS constellation (GPS, GLONASS, Galileo, BeiDou)
static uint16_t getGpsSystemColor(char sys) {
  if (sys == 'G') return COLOR_GREEN;
  if (sys == 'R') return COLOR_ACCENT;
  if (sys == 'E') return COLOR_WARN;
  return 0xF81F; // BeiDou / other
}

// Signal quality bar color by SNR value (dB-Hz)
static uint16_t getGpsSnrColor(uint8_t snr) {
  if (snr >= 35) return COLOR_GREEN;
  if (snr >= 25) return COLOR_ACCENT;
  if (snr >= 15) return COLOR_WARN;
  if (snr > 0)   return COLOR_RED;
  return COLOR_HEX_BORDER;
}

// Prune stale satellites (not received in NMEA GSV for over GPS_SAT_STALE_MS)
static void pruneStaleGpsSats() {
  uint32_t now = millis();
  uint8_t dst = 0;
  for (uint8_t i = 0; i < gpsSatCount; i++) {
    if ((uint32_t)(now - gpsSats[i].lastSeenMs) <= GPS_SAT_STALE_MS) {
      if (dst != i) gpsSats[dst] = gpsSats[i];
      dst++;
    }
  }
  gpsSatCount = dst;
}

// GPS page 2: polar satellite skyplot (N/E/S/W, elevation 0/30/60/90 deg)
void drawGpsSkyplotScreen() {
  pruneStaleGpsSats();

  const int16_t cx = 120;
  const int16_t cy = 128;
  const int16_t rOuter = 78;
  const int16_t r60    = 52; // 30 deg elevation
  const int16_t r30    = 26; // 60 deg elevation

  // Background and concentric horizon / 30 / 60 degree circles
  canvas.fillCircle(cx, cy, rOuter, COLOR_TOPBAR);
  canvas.drawCircle(cx, cy, rOuter, COLOR_ACCENT);
  canvas.drawCircle(cx, cy, r60, COLOR_HEX_BORDER);
  canvas.drawCircle(cx, cy, r30, COLOR_HEX_BORDER);

  // N-S and W-E crosshairs
  canvas.drawFastVLine(cx, cy - rOuter, rOuter * 2 + 1, COLOR_HEX_BORDER);
  canvas.drawFastHLine(cx - rOuter, cy, rOuter * 2 + 1, COLOR_HEX_BORDER);

  // Cardinal direction labels
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COLOR_WARN, COLOR_BG);
  canvas.drawString("N", cx, 39);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("S", cx, 215);
  canvas.drawString("W", 30, cy);
  canvas.drawString("E", 210, cy);

  // Plot each visible satellite on the polar projection
  uint8_t fixCount = 0;
  for (uint8_t i = 0; i < gpsSatCount; i++) {
    const GpsSatelliteInfo &s = gpsSats[i];
    if (s.usedInFix) fixCount++;
    int8_t elev = s.elevation;
    if (elev < 0) elev = 0;
    if (elev > 90) elev = 90;
    float radius = ((90.0f - (float)elev) / 90.0f) * (float)(rOuter - 6);
    float rad = (float)s.azimuth * DEG_TO_RAD;
    int16_t sx = cx + (int16_t)lroundf(radius * sinf(rad));
    int16_t sy = cy - (int16_t)lroundf(radius * cosf(rad));

    uint16_t col = getGpsSystemColor(s.system);
    if (s.snr > 0) {
      canvas.fillCircle(sx, sy, 8, col);
      if (s.usedInFix) {
        canvas.drawCircle(sx, sy, 9, COLOR_TEXT);
      }
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_BG, col);
      char prnBuf[6];
      snprintf(prnBuf, sizeof(prnBuf), "%u", (unsigned)s.prn);
      canvas.drawString(prnBuf, sx, sy);
    } else {
      canvas.fillCircle(sx, sy, 7, COLOR_BG);
      canvas.drawCircle(sx, sy, 7, col);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(col, COLOR_BG);
      char prnBuf[6];
      snprintf(prnBuf, sizeof(prnBuf), "%u", (unsigned)s.prn);
      canvas.drawString(prnBuf, sx, sy);
    }
  }

  if (gpsSatCount == 0) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    bool noUart = (gps.charsProcessed() == 0) || (millis() - lastGpsByteMs > 5000UL);
    canvas.setTextColor(noUart ? COLOR_RED : COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString(noUart ? "No GPS UART" : "Searching sats...", cx, cy);
  }

  // Bottom summary line and constellation legend
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  char statBuf[26];
  snprintf(statBuf, sizeof(statBuf), "View:%u Fix:%u", (unsigned)gpsSatCount, (unsigned)fixCount);
  canvas.drawString(statBuf, 8, 231);

  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_GREEN, COLOR_BG);
  canvas.drawString("G", 174, 231);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("R", 192, 231);
  canvas.setTextColor(COLOR_WARN, COLOR_BG);
  canvas.drawString("E", 210, 231);
  canvas.setTextColor(0xF81F, COLOR_BG);
  canvas.drawString("B", 228, 231);
}

// GPS page 3: satellite signal quality bar chart (SNR in dB-Hz)
void drawGpsSnrChartScreen() {
  pruneStaleGpsSats();

  // Sort satellite indices by descending SNR (display up to 12 strongest)
  uint8_t order[GPS_MAX_SATS];
  for (uint8_t i = 0; i < gpsSatCount; i++) order[i] = i;
  for (uint8_t i = 0; i < gpsSatCount; i++) {
    for (uint8_t j = (uint8_t)(i + 1); j < gpsSatCount; j++) {
      if (gpsSats[order[j]].snr > gpsSats[order[i]].snr) {
        uint8_t tmp = order[i];
        order[i] = order[j];
        order[j] = tmp;
      }
    }
  }

  uint8_t trackedCount = 0;
  uint16_t snrSum = 0;
  for (uint8_t i = 0; i < gpsSatCount; i++) {
    if (gpsSats[i].snr > 0) {
      snrSum += gpsSats[i].snr;
      trackedCount++;
    }
  }
  uint8_t avgSnr = (trackedCount > 0) ? (uint8_t)(snrSum / trackedCount) : 0;

  // Chart header
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("GPS SNR (dB-Hz)", 8, 36);

  char avgBuf[24];
  snprintf(avgBuf, sizeof(avgBuf), "Avg:%u Trk:%u/%u",
           (unsigned)avgSnr, (unsigned)trackedCount, (unsigned)gpsSatCount);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(avgBuf, 234, 36);

  // Chart area (0..60 dB-Hz)
  const int16_t gx = 24;
  const int16_t gy = 46;
  const int16_t gw = 210;
  const int16_t gh = 148;
  canvas.fillRoundRect(gx, gy, gw, gh, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(gx, gy, gw, gh, 5, COLOR_HEX_BORDER);

  const int16_t plotTop = gy + 12;
  const int16_t plotBot = gy + gh - 6;
  const int16_t plotH   = plotBot - plotTop;

  // Horizontal grid lines at 0, 20, 40, 60 dB-Hz
  const uint8_t ticks[4] = {0, 20, 40, 60};
  canvas.setTextDatum(middle_right);
  for (uint8_t t = 0; t < 4; t++) {
    int16_t ty = plotBot - (int16_t)(((int32_t)ticks[t] * plotH) / 60);
    if (t > 0) {
      for (int16_t dx = gx + 3; dx < gx + gw - 3; dx += 4) {
        canvas.drawPixel(dx, ty, COLOR_HEX_BORDER);
      }
    }
    char tb[6];
    snprintf(tb, sizeof(tb), "%u", (unsigned)ticks[t]);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(tb, gx - 3, ty);
  }

  uint8_t showCount = (gpsSatCount < 12) ? gpsSatCount : 12;
  if (showCount == 0) {
    canvas.setTextDatum(middle_center);
    bool noUart = (gps.charsProcessed() == 0) || (millis() - lastGpsByteMs > 5000UL);
    canvas.setTextColor(noUart ? COLOR_RED : COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString(noUart ? "No GPS UART" : "Waiting GSV data...", gx + gw / 2, gy + gh / 2);
  } else {
    const int16_t slotW = (gw - 8) / 12; // 16 px
    const int16_t barW  = 11;
    for (uint8_t i = 0; i < showCount; i++) {
      const GpsSatelliteInfo &s = gpsSats[order[i]];
      uint8_t snrClamped = (s.snr > 60) ? 60 : s.snr;
      int16_t bh = (int16_t)(((int32_t)snrClamped * plotH) / 60);
      int16_t bx = gx + 5 + i * slotW + 2;
      int16_t by = plotBot - bh;
      uint16_t col = getGpsSnrColor(s.snr);

      if (bh > 0) {
        canvas.fillRect(bx, by, barW, bh, col);
        if (s.usedInFix) {
          canvas.drawFastHLine(bx, by, barW, COLOR_TEXT);
        }
      } else {
        canvas.drawRect(bx, plotBot - 3, barW, 3, COLOR_HEX_BORDER);
      }

      // Numeric SNR value above bar
      if (s.snr > 0) {
        char sv[6];
        snprintf(sv, sizeof(sv), "%u", (unsigned)s.snr);
        canvas.setTextDatum(bottom_center);
        canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
        canvas.drawString(sv, bx + barW / 2, (by > gy + 11) ? (by - 1) : (gy + 11));
      }

      // Constellation prefix and PRN below X axis (2 compact lines)
      char sysBuf[2] = {s.system, '\0'};
      char prnBuf[5];
      snprintf(prnBuf, sizeof(prnBuf), "%02u", (unsigned)(s.prn % 100));
      canvas.setTextDatum(top_center);
      canvas.setTextColor(getGpsSystemColor(s.system), COLOR_BG);
      canvas.drawString(sysBuf, bx + barW / 2, gy + gh + 3);
      canvas.setTextColor(s.usedInFix ? COLOR_TEXT : COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString(prnBuf, bx + barW / 2, gy + gh + 12);
    }
  }

  // Bottom signal quality scale
  canvas.setTextDatum(middle_left);
  canvas.fillRect(10, 227, 6, 6, COLOR_RED);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("<15", 19, 230);

  canvas.fillRect(54, 227, 6, 6, COLOR_WARN);
  canvas.drawString("15-24", 63, 230);

  canvas.fillRect(112, 227, 6, 6, COLOR_ACCENT);
  canvas.drawString("25-34", 121, 230);

  canvas.fillRect(170, 227, 6, 6, COLOR_GREEN);
  canvas.drawString("35+ dB", 179, 230);
}

// Draw GPS screen (3 pages: telemetry data, satellite skyplot, SNR chart)
void drawGpsScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightGpsPageIcon();

  if (gpsPage == 1) {
    drawGpsSkyplotScreen();
    return;
  }
  if (gpsPage == 2) {
    drawGpsSnrChartScreen();
    return;
  }

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("GPS RECEIVER (MIA-M10Q)", 120, 32);

  canvas.setTextDatum(top_left);
  int16_t startY = 56;
  int16_t stepY  = 25;
  char lineBuf[44];

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Lat:", 12, startY);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  if (gps.location.isValid()) {
    snprintf(lineBuf, sizeof(lineBuf), "%.6f", gps.location.lat());
  } else {
    snprintf(lineBuf, sizeof(lineBuf), "---.------");
  }
  canvas.drawString(lineBuf, 88, startY);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Lon:", 12, startY + stepY);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  if (gps.location.isValid()) {
    snprintf(lineBuf, sizeof(lineBuf), "%.6f", gps.location.lng());
  } else {
    snprintf(lineBuf, sizeof(lineBuf), "---.------");
  }
  canvas.drawString(lineBuf, 88, startY + stepY);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Alt:", 12, startY + stepY * 2);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  if (gps.altitude.isValid()) {
    snprintf(lineBuf, sizeof(lineBuf), "%.1f m", gps.altitude.meters());
  } else {
    snprintf(lineBuf, sizeof(lineBuf), "--- m");
  }
  canvas.drawString(lineBuf, 88, startY + stepY * 2);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Speed:", 12, startY + stepY * 3);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  if (gps.speed.isValid()) {
    snprintf(lineBuf, sizeof(lineBuf), "%.1f km/h", gps.speed.kmph());
  } else {
    snprintf(lineBuf, sizeof(lineBuf), "0.0 km/h");
  }
  canvas.drawString(lineBuf, 88, startY + stepY * 3);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Sat Time:", 12, startY + stepY * 4);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  if (gps.time.isValid()) {
    snprintf(lineBuf, sizeof(lineBuf), "%02u:%02u:%02u UTC",
             gps.time.hour(), gps.time.minute(), gps.time.second());
  } else {
    snprintf(lineBuf, sizeof(lineBuf), "--:--:-- UTC");
  }
  canvas.drawString(lineBuf, 88, startY + stepY * 4);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Sats:", 12, startY + stepY * 5);
  uint32_t sats = gps.satellites.isValid() ? (uint32_t)gps.satellites.value() : 0UL;
  canvas.setTextColor((sats > 0) ? COLOR_GREEN : COLOR_WARN, COLOR_BG);
  snprintf(lineBuf, sizeof(lineBuf), "%" PRIu32, sats);
  canvas.drawString(lineBuf, 88, startY + stepY * 5);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("Status:", 12, startY + stepY * 6);
  bool noUartData = (gps.charsProcessed() == 0) || (millis() - lastGpsByteMs > 5000UL);

  if (noUartData) {
    canvas.setTextColor(COLOR_RED, COLOR_BG);
    snprintf(lineBuf, sizeof(lineBuf), "Error");
  } else if (gnggaHdop.isValid() && gnggaHdop.value()[0] != '\0') {
    canvas.setTextColor(COLOR_GREEN, COLOR_BG);
    snprintf(lineBuf, sizeof(lineBuf), "HDOP: %s", gnggaHdop.value());
  } else if (gps.hdop.isValid()) {
    canvas.setTextColor(COLOR_GREEN, COLOR_BG);
    snprintf(lineBuf, sizeof(lineBuf), "HDOP: %.2f", gps.hdop.hdop());
  } else {
    canvas.setTextColor(COLOR_WARN, COLOR_BG);
    snprintf(lineBuf, sizeof(lineBuf), "HDOP: --");
  }
  canvas.drawString(lineBuf, 88, startY + stepY * 6);
}

// Update or add satellite entry in gpsSats[] from NMEA $xxGSV
static void upsertGpsSatellite(char sys, uint8_t prn, int8_t elev, int16_t azim, uint8_t snr) {
  if (prn == 0) return;
  uint32_t now = millis();
  bool inFix = false;
  for (uint8_t k = 0; k < gpsFixPrnCount; k++) {
    if (gpsFixPrns[k] == prn) {
      inFix = true;
      break;
    }
  }

  for (uint8_t i = 0; i < gpsSatCount; i++) {
    if (gpsSats[i].prn == prn && gpsSats[i].system == sys) {
      gpsSats[i].elevation  = elev;
      gpsSats[i].azimuth    = azim;
      gpsSats[i].snr        = snr;
      gpsSats[i].usedInFix  = inFix;
      gpsSats[i].lastSeenMs = now;
      return;
    }
  }

  if (gpsSatCount < GPS_MAX_SATS) {
    gpsSats[gpsSatCount].prn        = prn;
    gpsSats[gpsSatCount].system     = sys;
    gpsSats[gpsSatCount].elevation  = elev;
    gpsSats[gpsSatCount].azimuth    = azim;
    gpsSats[gpsSatCount].snr        = snr;
    gpsSats[gpsSatCount].usedInFix  = inFix;
    gpsSats[gpsSatCount].lastSeenMs = now;
    gpsSatCount++;
  }
}

// Parse complete NMEA 0183 sentence ($xxGSV and $xxGSA) with checksum verification
static void parseGpsNmeaSentence(const char* line) {
  if (!line || line[0] != '$') return;
  const char* star = strchr(line, '*');
  if (!star || star[1] == '\0' || star[2] == '\0') return;

  uint8_t calcCs = 0;
  for (const char* p = line + 1; p < star; p++) {
    calcCs ^= (uint8_t)(*p);
  }
  char csStr[3] = {star[1], star[2], '\0'};
  uint8_t givenCs = (uint8_t)strtoul(csStr, NULL, 16);
  if (calcCs != givenCs) return;

  // Copy payload without "$" and "*CS" for comma tokenization
  char body[96];
  size_t bodyLen = (size_t)(star - (line + 1));
  if (bodyLen < 6 || bodyLen >= sizeof(body)) return;
  memcpy(body, line + 1, bodyLen);
  body[bodyLen] = '\0';

  char* fields[24];
  uint8_t fCount = 0;
  char* cur = body;
  while (fCount < 24) {
    fields[fCount++] = cur;
    char* comma = strchr(cur, ',');
    if (!comma) break;
    *comma = '\0';
    cur = comma + 1;
  }
  if (fCount < 4) return;

  const char* talker = fields[0];
  size_t tLen = strlen(talker);
  if (tLen < 5) return;

  // Determine GNSS constellation from talker ID (GP, GL, GA, GB/BD)
  char sys = 'G';
  if (talker[0] == 'G' && talker[1] == 'L') sys = 'R';
  else if (talker[0] == 'G' && talker[1] == 'A') sys = 'E';
  else if ((talker[0] == 'G' && talker[1] == 'B') || (talker[0] == 'B' && talker[1] == 'D')) sys = 'B';

  // $xxGSA: active satellite PRNs used in fix (fields 3..14)
  if (strcmp(talker + 2, "GSA") == 0) {
    uint8_t nFix = 0;
    for (uint8_t i = 3; i <= 14 && i < fCount && nFix < 12; i++) {
      if (fields[i][0] != '\0') {
        uint8_t prn = (uint8_t)atoi(fields[i]);
        if (prn > 0) gpsFixPrns[nFix++] = prn;
      }
    }
    gpsFixPrnCount = nFix;
    for (uint8_t s = 0; s < gpsSatCount; s++) {
      bool found = false;
      for (uint8_t k = 0; k < gpsFixPrnCount; k++) {
        if (gpsSats[s].prn == gpsFixPrns[k]) {
          found = true;
          break;
        }
      }
      gpsSats[s].usedInFix = found;
    }
    return;
  }

  // $xxGSV: satellites in view (groups of 4 fields: PRN, Elev, Azim, SNR)
  if (strcmp(talker + 2, "GSV") == 0) {
    for (uint8_t i = 4; (uint8_t)(i + 3) < fCount; i += 4) {
      if (fields[i][0] == '\0') continue;
      uint8_t prn   = (uint8_t)atoi(fields[i]);
      int8_t elev   = (int8_t)atoi(fields[i + 1]);
      int16_t azim  = (int16_t)atoi(fields[i + 2]);
      uint8_t snr   = (fields[i + 3][0] != '\0') ? (uint8_t)atoi(fields[i + 3]) : 0;
      if (elev < 0) elev = 0;
      if (elev > 90) elev = 90;
      if (azim < 0) azim = 0;
      if (azim >= 360) azim = (int16_t)(azim % 360);
      if (snr > 99) snr = 99;
      upsertGpsSatellite(sys, prn, elev, azim, snr);
    }
  }
}

// Character-by-character NMEA sentence assembly alongside TinyGPSPlus
static void feedGpsNmeaChar(char ch) {
  if (ch == '$') {
    gpsNmeaPos = 0;
    gpsNmeaLine[gpsNmeaPos++] = ch;
    return;
  }
  if (gpsNmeaPos == 0) return;
  if (ch == '\r' || ch == '\n') {
    gpsNmeaLine[gpsNmeaPos] = '\0';
    parseGpsNmeaSentence(gpsNmeaLine);
    gpsNmeaPos = 0;
    return;
  }
  if (gpsNmeaPos < sizeof(gpsNmeaLine) - 1) {
    gpsNmeaLine[gpsNmeaPos++] = ch;
  } else {
    gpsNmeaPos = 0;
  }
}

static void copyUbxAsciiField(const uint8_t* src, uint16_t maxSrcLen, char* dst, size_t dstSize) {
  if (dstSize == 0) return;
  size_t out = 0;
  for (uint16_t i = 0; i < maxSrcLen && out + 1 < dstSize; i++) {
    uint8_t c = src[i];
    if (c == 0) break;
    if (c >= 32 && c <= 126) {
      dst[out++] = (char)c;
    }
  }
  while (out > 0 && dst[out - 1] == ' ') out--;
  dst[out] = '\0';
}

// Parse UBX-MON-VER (0x0A 0x04) binary payload: swVersion[30], hwVersion[10], extension[30]*N
static void parseUbxMonVerPayload(const uint8_t* payload, uint16_t len) {
  if (len < 40) return;
  copyUbxAsciiField(payload, 30, gpsMonVer.swVersion, sizeof(gpsMonVer.swVersion));
  copyUbxAsciiField(payload + 30, 10, gpsMonVer.hwVersion, sizeof(gpsMonVer.hwVersion));
  gpsMonVer.protVer[0]    = '\0';
  gpsMonVer.modName[0]    = '\0';
  gpsMonVer.extSummary[0] = '\0';

  char firstExt[32] = "";
  for (uint16_t off = 40; (uint16_t)(off + 30) <= len; off += 30) {
    char ext[32];
    copyUbxAsciiField(payload + off, 30, ext, sizeof(ext));
    if (ext[0] == '\0') continue;
    if (firstExt[0] == '\0') {
      strncpy(firstExt, ext, sizeof(firstExt) - 1);
      firstExt[sizeof(firstExt) - 1] = '\0';
    }
    if (strncmp(ext, "PROTVER=", 8) == 0) {
      strncpy(gpsMonVer.protVer, ext + 8, sizeof(gpsMonVer.protVer) - 1);
      gpsMonVer.protVer[sizeof(gpsMonVer.protVer) - 1] = '\0';
    } else if (strncmp(ext, "MOD=", 4) == 0) {
      strncpy(gpsMonVer.modName, ext + 4, sizeof(gpsMonVer.modName) - 1);
      gpsMonVer.modName[sizeof(gpsMonVer.modName) - 1] = '\0';
    } else if (gpsMonVer.extSummary[0] == '\0' &&
               (strstr(ext, "GPS") != NULL || strstr(ext, "GLO") != NULL || strstr(ext, "GAL") != NULL)) {
      strncpy(gpsMonVer.extSummary, ext, sizeof(gpsMonVer.extSummary) - 1);
      gpsMonVer.extSummary[sizeof(gpsMonVer.extSummary) - 1] = '\0';
    }
  }
  if (gpsMonVer.extSummary[0] == '\0' && firstExt[0] != '\0') {
    strncpy(gpsMonVer.extSummary, firstExt, sizeof(gpsMonVer.extSummary) - 1);
    gpsMonVer.extSummary[sizeof(gpsMonVer.extSummary) - 1] = '\0';
  }
  gpsMonVer.valid    = true;
  gpsMonVer.lastRxMs = millis();
}

// Parse UBX-MON-RF (0x0A 0x38) binary payload: 4-byte header + 24-byte RF block(s)
static void parseUbxMonRfPayload(const uint8_t* payload, uint16_t len) {
  if (len < 28) return;
  uint8_t nBlocks = payload[1];
  if (nBlocks < 1) return;

  gpsMonRf.version      = payload[0];
  gpsMonRf.nBlocks      = nBlocks;
  gpsMonRf.blockId      = payload[4];
  gpsMonRf.jammingState = (uint8_t)(payload[5] & 0x03);
  gpsMonRf.antStatus    = payload[6];
  gpsMonRf.antPower     = payload[7];
  gpsMonRf.noisePerMS   = (uint16_t)payload[16] | ((uint16_t)payload[17] << 8);
  gpsMonRf.agcCnt       = (uint16_t)payload[18] | ((uint16_t)payload[19] << 8);
  gpsMonRf.jamInd       = payload[20];
  gpsMonRf.ofsI         = (int8_t)payload[21];
  gpsMonRf.magI         = payload[22];
  gpsMonRf.ofsQ         = (int8_t)payload[23];
  gpsMonRf.magQ         = payload[24];
  gpsMonRf.valid        = true;
  gpsMonRf.lastRxMs     = millis();
}

// Feed incoming GPS UART byte into UBX binary frame parser (runs alongside NMEA parser)
static void feedGpsUbxByte(uint8_t b) {
  switch (ubxRxState) {
    case UBX_RX_SYNC1:
      if (b == UBX_SYNC1) ubxRxState = UBX_RX_SYNC2;
      break;
    case UBX_RX_SYNC2:
      if (b == UBX_SYNC2) {
        ubxRxState = UBX_RX_CLASS;
        ubxRxCkA = 0;
        ubxRxCkB = 0;
      } else if (b != UBX_SYNC1) {
        ubxRxState = UBX_RX_SYNC1;
      }
      break;
    case UBX_RX_CLASS:
      ubxRxClass = b;
      ubxRxCkA = (uint8_t)(ubxRxCkA + b);
      ubxRxCkB = (uint8_t)(ubxRxCkB + ubxRxCkA);
      ubxRxState = UBX_RX_ID;
      break;
    case UBX_RX_ID:
      ubxRxId = b;
      ubxRxCkA = (uint8_t)(ubxRxCkA + b);
      ubxRxCkB = (uint8_t)(ubxRxCkB + ubxRxCkA);
      ubxRxState = UBX_RX_LEN_L;
      break;
    case UBX_RX_LEN_L:
      ubxRxLen = b;
      ubxRxCkA = (uint8_t)(ubxRxCkA + b);
      ubxRxCkB = (uint8_t)(ubxRxCkB + ubxRxCkA);
      ubxRxState = UBX_RX_LEN_H;
      break;
    case UBX_RX_LEN_H:
      ubxRxLen |= (uint16_t)((uint16_t)b << 8);
      ubxRxCkA = (uint8_t)(ubxRxCkA + b);
      ubxRxCkB = (uint8_t)(ubxRxCkB + ubxRxCkA);
      ubxRxIdx = 0;
      if (ubxRxLen == 0) {
        ubxRxState = UBX_RX_CK_A;
      } else if (ubxRxLen > 512) {
        ubxRxState = UBX_RX_SYNC1;
      } else {
        ubxRxState = UBX_RX_PAYLOAD;
      }
      break;
    case UBX_RX_PAYLOAD:
      if (ubxRxIdx < UBX_RX_MAX_PAYLOAD) {
        ubxRxPayload[ubxRxIdx] = b;
      }
      ubxRxCkA = (uint8_t)(ubxRxCkA + b);
      ubxRxCkB = (uint8_t)(ubxRxCkB + ubxRxCkA);
      ubxRxIdx++;
      if (ubxRxIdx >= ubxRxLen) {
        ubxRxState = UBX_RX_CK_A;
      }
      break;
    case UBX_RX_CK_A:
      if (b == ubxRxCkA) {
        ubxRxState = UBX_RX_CK_B;
      } else {
        ubxRxState = UBX_RX_SYNC1;
      }
      break;
    case UBX_RX_CK_B:
      if (b == ubxRxCkB) {
        uint16_t storedLen = (ubxRxLen <= UBX_RX_MAX_PAYLOAD) ? ubxRxLen : UBX_RX_MAX_PAYLOAD;
        if (ubxRxClass == UBX_CLASS_MON && ubxRxId == UBX_ID_MON_VER) {
          parseUbxMonVerPayload(ubxRxPayload, storedLen);
        } else if (ubxRxClass == UBX_CLASS_MON && ubxRxId == UBX_ID_MON_RF) {
          parseUbxMonRfPayload(ubxRxPayload, storedLen);
        }
      }
      ubxRxState = UBX_RX_SYNC1;
      break;
  }
}

// Send an 8-byte zero-payload UBX poll request frame over GPSSerial (when GPS is powered on)
static void sendUbxPoll(uint8_t msgClass, uint8_t msgId) {
  if (!settingPowerGps || !gpsUartActive) return;
  uint8_t frame[8];
  frame[0] = UBX_SYNC1;
  frame[1] = UBX_SYNC2;
  frame[2] = msgClass;
  frame[3] = msgId;
  frame[4] = 0x00;
  frame[5] = 0x00;
  uint8_t ckA = 0, ckB = 0;
  for (uint8_t i = 2; i < 6; i++) {
    ckA = (uint8_t)(ckA + frame[i]);
    ckB = (uint8_t)(ckB + ckA);
  }
  frame[6] = ckA;
  frame[7] = ckB;
  GPSSerial.write(frame, sizeof(frame));
}

// Poll UBX-MON-VER and UBX-MON-RF for System info (only while GPS is enabled)
void pollGpsUbxSystemInfo(bool force) {
  if (!settingPowerGps || !gpsUartActive) return;
  uint32_t now = millis();
  if (force || (!gpsMonVer.valid && (now - lastGpsUbxVerPollMs >= 4000UL))) {
    sendUbxPoll(UBX_CLASS_MON, UBX_ID_MON_VER);
    lastGpsUbxVerPollMs = now;
  }
  if (force || (now - lastGpsUbxRfPollMs >= 2000UL)) {
    sendUbxPoll(UBX_CLASS_MON, UBX_ID_MON_RF);
    lastGpsUbxRfPollMs = now;
  }
}

// Read incoming GPS UART stream and feed TinyGPSPlus, NMEA GSV/GSA, and UBX parsers
void updateGPS() {
  if (!settingPowerGps || !gpsUartActive) return;
  while (GPSSerial.available() > 0) {
    uint8_t rawByte = (uint8_t)GPSSerial.read();
    char ch = (char)rawByte;
    lastGpsByteMs = millis();
    feedGpsUbxByte(rawByte);
    gps.encode(ch);
    feedGpsNmeaChar(ch);
  }
}

// Handle touch tap on GPS screen (SCREEN_GPS)
void handleGpsScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right button cycles GPS pages (1/3 -> 2/3 -> 3/3)
  if (x >= 196 && y <= 34) {
    gpsPage = (uint8_t)((gpsPage + 1) % GPS_PAGE_COUNT);
    renderCurrentScreen();
    return;
  }
}

#endif // APP_GPS_H
