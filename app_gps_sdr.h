#ifndef APP_GPS_SDR_H
#define APP_GPS_SDR_H

// ============================================================================
// GPS SDR SPECTRUM ANALYZER MODULE (SCREEN_GPS_SDR, UBX-MON-SPAN 0x0A 0x31)
// Analogous to Wi-Fi SDR: 52-bin L1 RF spectrum, Peak Hold, 48-row Inferno/Magma
// waterfall, frequency cursor, SCAN/HOLD toggle, and RSSI audio monitor.
// Launches ONLY when GPS power (settingPowerGps) is enabled in Settings.
// ============================================================================

#define GPS_SDR_RAW_BINS       256
#define GPS_SDR_BINS           52
#define GPS_SDR_WF_ROWS        48
#define GPS_SDR_POLL_MS        350UL

bool     gpsSdrActive          = false;
bool     gpsSdrHoldMode        = false;
bool     gpsSdrAudioDemod      = false;
bool     gpsSdrHasFrame        = false;
uint8_t  gpsSdrCursorBin       = 26;     // Default center cursor (L1 1575.42 MHz)
uint8_t  gpsSdrRfBlocks        = 0;
uint8_t  gpsSdrPgaDb           = 0;
uint32_t gpsSdrCenterHz        = 1575420000UL;
uint32_t gpsSdrSpanHz          = 128000000UL;
uint32_t gpsSdrResHz           = 500000UL;
uint32_t gpsSdrFrameCount      = 0;
uint32_t gpsSdrLastPollMs      = 0;
uint32_t gpsSdrLastRxMs        = 0;
uint8_t  gpsSdrNoiseFloorRaw   = 0;      // Noise floor in UBX 0.25 dB units
uint8_t  gpsSdrPeakMaxRaw      = 0;      // Highest raw bin in current frame
uint8_t  gpsSdrRawBins[GPS_SDR_RAW_BINS];
uint8_t  gpsSdrSpecBins[GPS_SDR_BINS];
uint8_t  gpsSdrPeakBins[GPS_SDR_BINS];
uint8_t  gpsSdrWaterfall[GPS_SDR_WF_ROWS][GPS_SDR_BINS];

// Compute MHz frequency of a 52-bin GPS SDR display index
static float gpsSdrBinToMhz(uint8_t binIdx) {
  if (binIdx >= GPS_SDR_BINS) binIdx = GPS_SDR_BINS - 1;
  double spanMhz = (double)(gpsSdrSpanHz > 0 ? gpsSdrSpanHz : 128000000UL) / 1000000.0;
  double centerMhz = (double)(gpsSdrCenterHz > 0 ? gpsSdrCenterHz : 1575420000UL) / 1000000.0;
  double frac = ((double)binIdx / (double)(GPS_SDR_BINS - 1)) - 0.5;
  return (float)(centerMhz + frac * spanMhz);
}

// Parse u-blox UBX-MON-SPAN (0x0A 0x31) binary payload (4-byte header + N * 272-byte RF blocks)
void parseUbxMonSpanPayload(const uint8_t* payload, uint16_t len) {
  if (payload == NULL || len < 276) return;
  uint8_t numBlocks = payload[1];
  if (numBlocks < 1) return;

  // Use primary RF block (index 0, offset 4..275)
  const uint16_t base = 4;
  memcpy(gpsSdrRawBins, payload + base, GPS_SDR_RAW_BINS);

  uint32_t span = (uint32_t)payload[base + 256] |
                  ((uint32_t)payload[base + 257] << 8) |
                  ((uint32_t)payload[base + 258] << 16) |
                  ((uint32_t)payload[base + 259] << 24);
  uint32_t res  = (uint32_t)payload[base + 260] |
                  ((uint32_t)payload[base + 261] << 8) |
                  ((uint32_t)payload[base + 262] << 16) |
                  ((uint32_t)payload[base + 263] << 24);
  uint32_t ctr  = (uint32_t)payload[base + 264] |
                  ((uint32_t)payload[base + 265] << 8) |
                  ((uint32_t)payload[base + 266] << 16) |
                  ((uint32_t)payload[base + 267] << 24);
  uint8_t pga   = payload[base + 268];

  gpsSdrRfBlocks = numBlocks;
  if (span > 0) gpsSdrSpanHz = span;
  if (res > 0)  gpsSdrResHz = res;
  if (ctr > 0)  gpsSdrCenterHz = ctr;
  gpsSdrPgaDb = pga;
  gpsSdrHasFrame = true;
  gpsSdrLastRxMs = millis();
  gpsSdrFrameCount++;

  if (!gpsSdrActive || gpsSdrHoldMode) return;

  // Downsample 256 UBX spectrum bins into 52 display bins using per-group peak retention
  uint8_t minVal = 255;
  uint8_t maxVal = 0;
  for (uint8_t b = 0; b < GPS_SDR_BINS; b++) {
    uint16_t startIdx = ((uint16_t)b * GPS_SDR_RAW_BINS) / GPS_SDR_BINS;
    uint16_t endIdx   = ((uint16_t)(b + 1) * GPS_SDR_RAW_BINS) / GPS_SDR_BINS;
    if (endIdx <= startIdx) endIdx = startIdx + 1;
    if (endIdx > GPS_SDR_RAW_BINS) endIdx = GPS_SDR_RAW_BINS;

    uint8_t binPeak = 0;
    for (uint16_t k = startIdx; k < endIdx; k++) {
      uint8_t s = gpsSdrRawBins[k];
      if (s > binPeak) binPeak = s;
      if (s < minVal) minVal = s;
      if (s > maxVal) maxVal = s;
    }

    gpsSdrSpecBins[b] = binPeak;
    if (binPeak > gpsSdrPeakBins[b]) {
      gpsSdrPeakBins[b] = binPeak;
    }
  }
  gpsSdrNoiseFloorRaw = minVal;
  gpsSdrPeakMaxRaw    = maxVal;

  // Shift waterfall down by 1 row and write latest spectrum at row 0
  memmove(&gpsSdrWaterfall[1][0], &gpsSdrWaterfall[0][0],
          (size_t)(GPS_SDR_WF_ROWS - 1) * GPS_SDR_BINS);
  memcpy(&gpsSdrWaterfall[0][0], gpsSdrSpecBins, GPS_SDR_BINS);

  if (gpsSdrAudioDemod) {
    uint8_t curVal = gpsSdrSpecBins[gpsSdrCursorBin];
    int16_t aboveFloor = (int16_t)curVal - (int16_t)gpsSdrNoiseFloorRaw;
    if (aboveFloor > 10) {
      float pitchHz = 300.0f + (float)aboveFloor * 14.0f;
      if (pitchHz < 280.0f) pitchHz = 280.0f;
      if (pitchHz > 2400.0f) pitchHz = 2400.0f;
      startCwToneAudio(pitchHz, 0.22f);
      cwToneGateOn = true;
    } else {
      cwToneGateOn = false;
    }
  }

  if (currentScreen == SCREEN_GPS_SDR && blState != BL_STATE_OFF) {
    renderCurrentScreen();
  }
}

void resetGpsSdrPeaks() {
  memcpy(gpsSdrPeakBins, gpsSdrSpecBins, sizeof(gpsSdrPeakBins));
}

void pollGpsUbxMonSpan(bool force) {
  if (!settingPowerGps || !gpsUartActive) return;
  uint32_t now = millis();
  if (force || (now - gpsSdrLastPollMs >= GPS_SDR_POLL_MS)) {
    sendUbxPoll(UBX_CLASS_MON, UBX_ID_MON_SPAN);
    gpsSdrLastPollMs = now;
  }
}

bool startGpsSdr() {
  if (!settingPowerGps) {
    gpsSdrActive = false;
    return false;
  }
  memset(gpsSdrRawBins, 0, sizeof(gpsSdrRawBins));
  memset(gpsSdrSpecBins, 0, sizeof(gpsSdrSpecBins));
  memset(gpsSdrPeakBins, 0, sizeof(gpsSdrPeakBins));
  memset(gpsSdrWaterfall, 0, sizeof(gpsSdrWaterfall));
  gpsSdrHoldMode      = false;
  gpsSdrAudioDemod    = false;
  gpsSdrHasFrame      = false;
  gpsSdrFrameCount    = 0;
  gpsSdrNoiseFloorRaw = 0;
  gpsSdrPeakMaxRaw    = 0;
  gpsSdrCursorBin     = GPS_SDR_BINS / 2;
  gpsSdrActive        = true;
  gpsSdrLastPollMs    = 0;
  pollGpsUbxMonSpan(true);
  return true;
}

void stopGpsSdr() {
  if (gpsSdrAudioDemod) {
    gpsSdrAudioDemod = false;
    stopCwToneAudio();
  }
  gpsSdrActive = false;
}

void updateGpsSdr() {
  if (!gpsSdrActive || !settingPowerGps) return;
  if (!gpsSdrHoldMode) {
    pollGpsUbxMonSpan(false);
  }
}

void drawGpsSdrScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right SCAN / HOLD badge
  uint16_t modeCol = gpsSdrHoldMode ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(200, 2, 36, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 2, 36, 24, 6, modeCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(modeCol, COLOR_HEX_FILL);
  canvas.drawString(gpsSdrHoldMode ? "HOLD" : "SCAN", 218, 14);

  if (!settingPowerGps) {
    canvas.fillRoundRect(10, 82, 220, 76, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(10, 82, 220, 76, 8, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("GPS power OFF", 120, 108);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("Enable in Settings -> Power", 120, 134);
    return;
  }

  // RF Tuner header strip (y = 30..53)
  float cursorMhz = gpsSdrBinToMhz(gpsSdrCursorBin);
  float cursorDb  = (float)gpsSdrSpecBins[gpsSdrCursorBin] * 0.25f;
  canvas.fillRoundRect(6, 30, 228, 23, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 30, 228, 23, 5, COLOR_HEX_BORDER);

  char freqStr[24];
  snprintf(freqStr, sizeof(freqStr), "%.2fMHz", cursorMhz);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(freqStr, 12, 41);

  char lvlStr[28];
  if (gpsSdrHasFrame) {
    snprintf(lvlStr, sizeof(lvlStr), "%.1fdB PGA:%u", cursorDb, (unsigned)gpsSdrPgaDb);
  } else {
    snprintf(lvlStr, sizeof(lvlStr), "UBX-MON-SPAN...");
  }
  uint16_t lvlCol = (cursorDb >= 44.0f) ? COLOR_RED : ((cursorDb >= 26.0f) ? COLOR_WARN : COLOR_GREEN);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(gpsSdrHasFrame ? lvlCol : COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(lvlStr, 228, 41);

  // Spectrum plot (x = 6..234, y = 56..117, width 228, height 61)
  const int16_t spX = 6;
  const int16_t spY = 56;
  const int16_t spW = 228;
  const int16_t spH = 61;
  canvas.fillRect(spX, spY, spW, spH, 0x0022);
  canvas.drawRect(spX, spY, spW, spH, COLOR_HEX_BORDER);

  for (uint8_t g = 1; g <= 3; g++) {
    int16_t gy = spY + (spH * g) / 4;
    canvas.drawFastHLine(spX + 1, gy, spW - 2, 0x10A4);
  }

  int16_t prevPx = -1, prevPy = -1;
  for (uint8_t b = 0; b < GPS_SDR_BINS; b++) {
    int16_t bx = spX + 2 + ((int16_t)b * (spW - 4)) / GPS_SDR_BINS;
    int16_t bw = ((spW - 4) / GPS_SDR_BINS);
    if (bw < 3) bw = 3;

    uint8_t v = gpsSdrSpecBins[b];
    int16_t barH = ((int16_t)v * (spH - 4)) / 255;
    if (barH > 0) {
      uint8_t lutIdx = (uint8_t)(v >> 3);
      if (lutIdx > 31) lutIdx = 31;
      canvas.fillRect(bx, spY + spH - 2 - barH, bw, barH, SPEC_COLOR_LUT[lutIdx]);
    }

    uint8_t pk = gpsSdrPeakBins[b];
    int16_t py = spY + spH - 2 - (((int16_t)pk * (spH - 4)) / 255);
    int16_t px = bx + bw / 2;
    if (prevPx >= 0) {
      canvas.drawLine(prevPx, prevPy, px, py, COLOR_TEXT);
    }
    prevPx = px;
    prevPy = py;
  }

  // Tuned cursor needle
  int16_t tuneX = spX + 4 + (((int16_t)gpsSdrCursorBin * (spW - 8)) / (GPS_SDR_BINS - 1));
  canvas.drawFastVLine(tuneX, spY + 1, spH - 2, COLOR_WARN);

  // Frequency ruler (y = 119..127)
  float fStart = gpsSdrBinToMhz(0);
  float fMid   = gpsSdrBinToMhz(GPS_SDR_BINS / 2);
  float fEnd   = gpsSdrBinToMhz(GPS_SDR_BINS - 1);
  char fBuf[16];
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  snprintf(fBuf, sizeof(fBuf), "%.0f", fStart);
  canvas.setTextDatum(top_left);
  canvas.drawString(fBuf, 8, 119);
  snprintf(fBuf, sizeof(fBuf), "%.1f", fMid);
  canvas.setTextDatum(top_center);
  canvas.drawString(fBuf, 120, 119);
  snprintf(fBuf, sizeof(fBuf), "%.0fMHz", fEnd);
  canvas.setTextDatum(top_right);
  canvas.drawString(fBuf, 234, 119);

  // Scrolling SDR Waterfall spectrogram (x = 6..234, y = 129..187, 48 rows -> 58px)
  const int16_t wfX = 6;
  const int16_t wfY = 129;
  const int16_t wfW = 228;
  const int16_t wfH = 58;
  canvas.fillRect(wfX, wfY, wfW, wfH, 0x0022);
  for (uint8_t r = 0; r < GPS_SDR_WF_ROWS; r++) {
    int16_t ry = wfY + 1 + ((int16_t)r * (wfH - 2)) / GPS_SDR_WF_ROWS;
    int16_t rh = 2;
    if (ry + rh > wfY + wfH - 1) rh = (wfY + wfH - 1) - ry;
    if (rh <= 0) continue;
    for (uint8_t b = 0; b < GPS_SDR_BINS; b++) {
      uint8_t cIdx = (uint8_t)(gpsSdrWaterfall[r][b] >> 3);
      if (cIdx > 31) cIdx = 31;
      int16_t bx = wfX + 2 + ((int16_t)b * (wfW - 4)) / GPS_SDR_BINS;
      canvas.fillRect(bx, ry, 5, rh, SPEC_COLOR_LUT[cIdx]);
    }
  }
  canvas.drawRect(wfX, wfY, wfW, wfH, COLOR_HEX_BORDER);
  canvas.drawFastVLine(tuneX, wfY + 1, wfH - 2, COLOR_WARN);

  // Telemetry summary line (y = 190..204)
  char statBuf[42];
  if (gpsSdrHasFrame) {
    uint32_t spanMhz = gpsSdrSpanHz / 1000000UL;
    uint32_t resKhz  = gpsSdrResHz / 1000UL;
    float nfDb       = (float)gpsSdrNoiseFloorRaw * 0.25f;
    snprintf(statBuf, sizeof(statBuf), "SPAN:%luM RES:%luk NF:%.0fdB #%lu",
             (unsigned long)spanMhz, (unsigned long)resKhz, nfDb, (unsigned long)gpsSdrFrameCount);
  } else {
    snprintf(statBuf, sizeof(statBuf), "Polling UBX-MON-SPAN (0x0A 0x31)...");
  }
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(statBuf, 120, 197);

  // Bottom control bar (y = 209..236)
  canvas.fillRoundRect(6, 209, 56, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 209, 56, 27, 6, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("< FRQ", 34, 222);

  canvas.fillRoundRect(66, 209, 60, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(66, 209, 60, 27, 6, COLOR_HEX_BORDER);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("PK RST", 96, 222);

  uint16_t audCol = gpsSdrAudioDemod ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(130, 209, 46, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(130, 209, 46, 27, 6, audCol);
  canvas.setTextColor(audCol, COLOR_HEX_FILL);
  canvas.drawString(gpsSdrAudioDemod ? "AUD+" : "AUD", 153, 222);

  canvas.fillRoundRect(180, 209, 54, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(180, 209, 54, 27, 6, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("FRQ >", 207, 222);
}

void handleGpsSdrScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop GPS SDR and return to main menu
  if (x <= 44 && y <= 34) {
    stopGpsSdr();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (!settingPowerGps) return;

  // Top-right SCAN / HOLD toggle
  if (x >= 196 && y <= 34) {
    gpsSdrHoldMode = !gpsSdrHoldMode;
    if (!gpsSdrHoldMode) {
      pollGpsUbxMonSpan(true);
    }
    renderCurrentScreen();
    return;
  }

  // Tap directly on spectrum or waterfall to position frequency cursor
  if (x >= 6 && x <= 234 && y >= 56 && y <= 187) {
    int32_t bin = ((int32_t)(x - 6) * (GPS_SDR_BINS - 1) + 114) / 228;
    if (bin < 0) bin = 0;
    if (bin >= GPS_SDR_BINS) bin = GPS_SDR_BINS - 1;
    gpsSdrCursorBin = (uint8_t)bin;
    renderCurrentScreen();
    return;
  }

  // Bottom control bar (y = 208..238)
  if (y >= 208 && y <= 238) {
    if (x <= 64) {
      gpsSdrCursorBin = (gpsSdrCursorBin >= 2) ? (uint8_t)(gpsSdrCursorBin - 2) : (GPS_SDR_BINS - 1);
      renderCurrentScreen();
    } else if (x <= 128) {
      resetGpsSdrPeaks();
      renderCurrentScreen();
    } else if (x <= 178) {
      gpsSdrAudioDemod = !gpsSdrAudioDemod;
      if (!gpsSdrAudioDemod) {
        stopCwToneAudio();
      }
      renderCurrentScreen();
    } else {
      gpsSdrCursorBin = (uint8_t)((gpsSdrCursorBin + 2) % GPS_SDR_BINS);
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_GPS_SDR_H
