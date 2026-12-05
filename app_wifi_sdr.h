#ifndef APP_WIFI_SDR_H
#define APP_WIFI_SDR_H

// ============================================================================
// WI-FI SDR MODULE (2.4 GHZ PROMISCUOUS SPECTRUM, WATERFALL & UI)
// ============================================================================

#define WIFI_SDR_CHANNELS      13
#define WIFI_SDR_BINS          52
#define WIFI_SDR_WF_ROWS       48
#define WIFI_SDR_HOP_MS        65UL
#define WIFI_SDR_LOCK_MS       85UL

portMUX_TYPE wifiSdrMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t  wifiSdrIsrRssiSum   = 0;
volatile int8_t   wifiSdrIsrRssiMax   = -100;
volatile uint32_t wifiSdrIsrMgmt      = 0;
volatile uint32_t wifiSdrIsrData      = 0;
volatile uint32_t wifiSdrIsrCtrl      = 0;
volatile uint32_t wifiSdrIsrTotal     = 0;

bool     wifiSdrWasConnected          = false;
bool     wifiSdrLockMode              = false; // false = SCAN (CH1..13), true = LOCK (tuned CH)
bool     wifiSdrAudioDemod            = false; // Optional RSSI-to-pitch audio feedback (DLDO1 gated)
uint8_t  wifiSdrTuneChan              = 6;     // Tuned center channel (1..13)
uint8_t  wifiSdrScanChan              = 1;     // Active sweep channel (1..13)
uint32_t wifiSdrLastStepMs            = 0;
int8_t   wifiSdrChanDbm[WIFI_SDR_CHANNELS];
int8_t   wifiSdrPeakDbm[WIFI_SDR_CHANNELS];
uint8_t  wifiSdrSpecBins[WIFI_SDR_BINS];
uint8_t  wifiSdrPeakBins[WIFI_SDR_BINS];
uint8_t  wifiSdrWaterfall[WIFI_SDR_WF_ROWS][WIFI_SDR_BINS];
uint16_t wifiSdrPktRate               = 0;
uint16_t wifiSdrDispMgmt              = 0;
uint16_t wifiSdrDispData              = 0;
uint16_t wifiSdrDispCtrl              = 0;
int8_t   wifiSdrNoiseFloor            = -96;

uint16_t wifiSdrChanToMhz(uint8_t ch) {
  if (ch < 1) ch = 1;
  if (ch > 13) ch = 13;
  return (uint16_t)(2407U + (uint16_t)ch * 5U);
}

uint8_t wifiSdrDbmToBin(int16_t dbm) {
  if (dbm <= -100) return 0;
  if (dbm >= -25)  return 255;
  return (uint8_t)(((int32_t)(dbm + 100) * 255L) / 75L);
}

void IRAM_ATTR wifiSdrPromiscuousCb(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (buf == nullptr) return;
  const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
  int8_t rssi = pkt->rx_ctrl.rssi;
  if (rssi < -100) rssi = -100;
  if (rssi > -15)  rssi = -15;

  portENTER_CRITICAL_ISR(&wifiSdrMux);
  wifiSdrIsrTotal++;
  wifiSdrIsrRssiSum += rssi;
  if (rssi > wifiSdrIsrRssiMax) wifiSdrIsrRssiMax = rssi;
  if (type == WIFI_PKT_MGMT)      wifiSdrIsrMgmt++;
  else if (type == WIFI_PKT_DATA) wifiSdrIsrData++;
  else if (type == WIFI_PKT_CTRL) wifiSdrIsrCtrl++;
  portEXIT_CRITICAL_ISR(&wifiSdrMux);
}

void rebuildWifiSdrSpectrumAndWaterfall() {
  // Interpolate 13 channel power readings onto 52 bins (2407..2477 MHz) using 20 MHz OFDM mask
  for (uint8_t b = 0; b < WIFI_SDR_BINS; b++) {
    float freqMhz = 2407.0f + ((float)b / (float)(WIFI_SDR_BINS - 1)) * 70.0f;
    float bestDbm = -98.0f;
    for (uint8_t ch = 1; ch <= WIFI_SDR_CHANNELS; ch++) {
      float chFreq = (float)wifiSdrChanToMhz(ch);
      float df = fabsf(freqMhz - chFreq);
      float pwr = (float)wifiSdrChanDbm[ch - 1];
      float atten = 45.0f;
      if (df <= 8.5f) {
        atten = (df / 8.5f) * 3.0f;
      } else if (df <= 11.5f) {
        atten = 3.0f + ((df - 8.5f) / 3.0f) * 18.0f;
      } else if (df <= 18.0f) {
        atten = 21.0f + ((df - 11.5f) / 6.5f) * 24.0f;
      }
      float contrib = pwr - atten;
      if (contrib > bestDbm) bestDbm = contrib;
    }
    uint8_t lvl = wifiSdrDbmToBin((int16_t)bestDbm);
    wifiSdrSpecBins[b] = lvl;
    if (lvl > wifiSdrPeakBins[b]) {
      wifiSdrPeakBins[b] = lvl;
    }
  }

  // Shift waterfall down by 1 row and write latest spectrum at row 0
  memmove(&wifiSdrWaterfall[1][0], &wifiSdrWaterfall[0][0],
          (size_t)(WIFI_SDR_WF_ROWS - 1) * WIFI_SDR_BINS);
  memcpy(&wifiSdrWaterfall[0][0], wifiSdrSpecBins, WIFI_SDR_BINS);
}

void resetWifiSdrPeaks() {
  for (uint8_t i = 0; i < WIFI_SDR_CHANNELS; i++) {
    wifiSdrPeakDbm[i] = wifiSdrChanDbm[i];
  }
  memcpy(wifiSdrPeakBins, wifiSdrSpecBins, sizeof(wifiSdrPeakBins));
  wifiSdrDispMgmt = 0;
  wifiSdrDispData = 0;
  wifiSdrDispCtrl = 0;
}

void startWifiSdr() {
  if (!settingWifiEnabled) {
    wifiSdrActive = false;
    return;
  }
  if (wifiJamActive) {
    stopWifiJamDetect();
  }
  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();
  wifiSdrWasConnected = (WiFi.status() == WL_CONNECTED);
  WiFi.mode(WIFI_STA);
  if (wifiSdrWasConnected) {
    WiFi.disconnect(false);
  }

  for (uint8_t i = 0; i < WIFI_SDR_CHANNELS; i++) {
    wifiSdrChanDbm[i] = -98;
    wifiSdrPeakDbm[i] = -98;
  }
  memset(wifiSdrSpecBins, 0, sizeof(wifiSdrSpecBins));
  memset(wifiSdrPeakBins, 0, sizeof(wifiSdrPeakBins));
  memset(wifiSdrWaterfall, 0, sizeof(wifiSdrWaterfall));
  wifiSdrPktRate  = 0;
  wifiSdrDispMgmt = 0;
  wifiSdrDispData = 0;
  wifiSdrDispCtrl = 0;
  wifiSdrAudioDemod = false;

  portENTER_CRITICAL(&wifiSdrMux);
  wifiSdrIsrRssiSum = 0;
  wifiSdrIsrRssiMax = -100;
  wifiSdrIsrMgmt    = 0;
  wifiSdrIsrData    = 0;
  wifiSdrIsrCtrl    = 0;
  wifiSdrIsrTotal   = 0;
  portEXIT_CRITICAL(&wifiSdrMux);

  wifi_promiscuous_filter_t filt;
  filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT |
                     WIFI_PROMIS_FILTER_MASK_CTRL |
                     WIFI_PROMIS_FILTER_MASK_DATA;
  esp_wifi_set_promiscuous_filter(&filt);
  esp_wifi_set_promiscuous_rx_cb(&wifiSdrPromiscuousCb);
  esp_wifi_set_promiscuous(true);

  wifiSdrScanChan = wifiSdrLockMode ? wifiSdrTuneChan : 1;
  esp_wifi_set_channel(wifiSdrScanChan, WIFI_SECOND_CHAN_NONE);
  wifiSdrLastStepMs = millis();
  wifiSdrActive = true;
}

void stopWifiSdr() {
  if (wifiSdrAudioDemod) {
    wifiSdrAudioDemod = false;
    stopCwToneAudio();
  }
  if (!wifiSdrActive) return;
  esp_wifi_set_promiscuous(false);
  esp_wifi_set_promiscuous_rx_cb(nullptr);
  wifiSdrActive = false;
  if (wifiSdrWasConnected && settingWifiEnabled) {
    WiFi.reconnect();
  }
  wifiSdrWasConnected = false;
}

void updateWifiSdr() {
  if (!wifiSdrActive || !settingWifiEnabled) return;
  uint32_t now = millis();
  uint32_t dwellMs = wifiSdrLockMode ? WIFI_SDR_LOCK_MS : WIFI_SDR_HOP_MS;
  if (now - wifiSdrLastStepMs < dwellMs) return;
  uint32_t dtMs = now - wifiSdrLastStepMs;
  if (dtMs == 0) dtMs = 1;
  wifiSdrLastStepMs = now;

  int32_t rssiSum;
  int8_t  rssiMax;
  uint32_t cMgmt, cData, cCtrl, cTot;
  portENTER_CRITICAL(&wifiSdrMux);
  rssiSum = wifiSdrIsrRssiSum;
  rssiMax = wifiSdrIsrRssiMax;
  cMgmt   = wifiSdrIsrMgmt;
  cData   = wifiSdrIsrData;
  cCtrl   = wifiSdrIsrCtrl;
  cTot    = wifiSdrIsrTotal;
  wifiSdrIsrRssiSum = 0;
  wifiSdrIsrRssiMax = -100;
  wifiSdrIsrMgmt    = 0;
  wifiSdrIsrData    = 0;
  wifiSdrIsrCtrl    = 0;
  wifiSdrIsrTotal   = 0;
  portEXIT_CRITICAL(&wifiSdrMux);

  uint8_t idx = (uint8_t)(wifiSdrScanChan - 1);
  if (idx < WIFI_SDR_CHANNELS) {
    int8_t measDbm = -98;
    if (cTot > 0) {
      int32_t avgDbm = rssiSum / (int32_t)cTot;
      // Blend average and peak RSSI for crisp RF envelope visibility
      int32_t blended = (avgDbm * 2 + (int32_t)rssiMax) / 3;
      if (blended < -98) blended = -98;
      if (blended > -20) blended = -20;
      measDbm = (int8_t)blended;
    } else {
      // Gentle decay toward noise floor when channel is idle
      int16_t decayed = (int16_t)wifiSdrChanDbm[idx] - 4;
      measDbm = (decayed < -98) ? -98 : (int8_t)decayed;
    }
    wifiSdrChanDbm[idx] = measDbm;
    if (measDbm > wifiSdrPeakDbm[idx]) {
      wifiSdrPeakDbm[idx] = measDbm;
    }
  }

  // Update telemetry counters when measuring the tuned channel (or in LOCK mode)
  if (wifiSdrLockMode || wifiSdrScanChan == wifiSdrTuneChan) {
    uint32_t pps = (cTot * 1000UL) / dtMs;
    if (pps > 9999UL) pps = 9999UL;
    wifiSdrPktRate  = (uint16_t)pps;
    wifiSdrDispMgmt = (uint16_t)((cMgmt * 1000UL) / dtMs);
    wifiSdrDispData = (uint16_t)((cData * 1000UL) / dtMs);
    wifiSdrDispCtrl = (uint16_t)((cCtrl * 1000UL) / dtMs);

    if (wifiSdrAudioDemod) {
      int8_t tunedRssi = wifiSdrChanDbm[wifiSdrTuneChan - 1];
      if (cTot > 0 && tunedRssi > -92) {
        float pitchHz = 280.0f + (float)(tunedRssi + 95) * 24.0f;
        if (pitchHz < 260.0f) pitchHz = 260.0f;
        if (pitchHz > 2400.0f) pitchHz = 2400.0f;
        startCwToneAudio(pitchHz, 0.22f);
        cwToneGateOn = true;
      } else {
        cwToneGateOn = false;
      }
    }
  }

  // Estimate noise floor from quietest channel
  int8_t minDbm = -20;
  for (uint8_t i = 0; i < WIFI_SDR_CHANNELS; i++) {
    if (wifiSdrChanDbm[i] < minDbm) minDbm = wifiSdrChanDbm[i];
  }
  wifiSdrNoiseFloor = minDbm;

  // Hop to next channel in SCAN mode, or stay on tuned channel in LOCK mode
  if (wifiSdrLockMode) {
    wifiSdrScanChan = wifiSdrTuneChan;
    rebuildWifiSdrSpectrumAndWaterfall();
    if (blState != BL_STATE_OFF) renderCurrentScreen();
  } else {
    wifiSdrScanChan = (uint8_t)((wifiSdrScanChan % WIFI_SDR_CHANNELS) + 1);
    esp_wifi_set_channel(wifiSdrScanChan, WIFI_SECOND_CHAN_NONE);
    // Push waterfall and refresh UI every 2 hops (~8 Hz) for smooth scrolling
    if ((wifiSdrScanChan & 0x01) == 1) {
      rebuildWifiSdrSpectrumAndWaterfall();
      if (blState != BL_STATE_OFF) renderCurrentScreen();
    }
  }
}

void drawWifiSdrScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right SCAN / LOCK badge
  uint16_t modeCol = wifiSdrLockMode ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(200, 2, 36, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 2, 36, 24, 6, modeCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(modeCol, COLOR_HEX_FILL);
  canvas.drawString(wifiSdrLockMode ? "LOCK" : "SCAN", 218, 14);

  if (!settingWifiEnabled) {
    canvas.fillRoundRect(10, 82, 220, 76, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(10, 82, 220, 76, 8, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("Wi-Fi disabled", 120, 108);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("Enable in Settings -> Wi-Fi power", 120, 134);
    return;
  }

  // RF Tuner header strip (y = 30..53)
  uint16_t tuneMhz = wifiSdrChanToMhz(wifiSdrTuneChan);
  int8_t   tuneDbm = wifiSdrChanDbm[wifiSdrTuneChan - 1];
  canvas.fillRoundRect(6, 30, 228, 23, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 30, 228, 23, 5, COLOR_HEX_BORDER);

  char freqStr[20];
  snprintf(freqStr, sizeof(freqStr), "%uMHz CH%02u", (unsigned)tuneMhz, (unsigned)wifiSdrTuneChan);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(freqStr, 12, 41);

  char rssiStr[24];
  snprintf(rssiStr, sizeof(rssiStr), "%ddBm %up/s", (int)tuneDbm, (unsigned)wifiSdrPktRate);
  uint16_t rssiCol = (tuneDbm >= -60) ? COLOR_RED : ((tuneDbm >= -78) ? COLOR_WARN : COLOR_GREEN);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(rssiCol, COLOR_TOPBAR);
  canvas.drawString(rssiStr, 228, 41);

  // Spectrum plot (x = 6..234, y = 56..117, width 228, height 61)
  const int16_t spX = 6;
  const int16_t spY = 56;
  const int16_t spW = 228;
  const int16_t spH = 61;
  canvas.fillRect(spX, spY, spW, spH, 0x0022);
  canvas.drawRect(spX, spY, spW, spH, COLOR_HEX_BORDER);

  // Horizontal dBm reference grid lines (-40, -60, -80 dBm)
  for (uint8_t g = 1; g <= 3; g++) {
    int16_t gy = spY + (spH * g) / 4;
    canvas.drawFastHLine(spX + 1, gy, spW - 2, 0x10A4);
  }

  // Spectrum bars + peak-hold envelope across 52 bins
  int16_t prevPx = -1, prevPy = -1;
  for (uint8_t b = 0; b < WIFI_SDR_BINS; b++) {
    int16_t bx = spX + 2 + ((int16_t)b * (spW - 4)) / WIFI_SDR_BINS;
    int16_t bw = ((spW - 4) / WIFI_SDR_BINS);
    if (bw < 3) bw = 3;

    uint8_t v = wifiSdrSpecBins[b];
    int16_t barH = ((int16_t)v * (spH - 4)) / 255;
    if (barH > 0) {
      uint8_t lutIdx = (uint8_t)(v >> 3);
      if (lutIdx > 31) lutIdx = 31;
      canvas.fillRect(bx, spY + spH - 2 - barH, bw, barH, SPEC_COLOR_LUT[lutIdx]);
    }

    uint8_t pk = wifiSdrPeakBins[b];
    int16_t py = spY + spH - 2 - (((int16_t)pk * (spH - 4)) / 255);
    int16_t px = bx + bw / 2;
    if (prevPx >= 0) {
      canvas.drawLine(prevPx, prevPy, px, py, COLOR_TEXT);
    }
    prevPx = px;
    prevPy = py;
  }

  // Tuned center channel cursor needle
  int16_t tuneX = spX + 4 + (((int16_t)(wifiSdrTuneChan - 1) * (spW - 8)) / (WIFI_SDR_CHANNELS - 1));
  canvas.drawFastVLine(tuneX, spY + 1, spH - 2, COLOR_WARN);

  // Frequency ruler (y = 119..127)
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.setTextDatum(top_left);
  canvas.drawString("2412", 8, 119);
  canvas.setTextDatum(top_center);
  canvas.drawString("2437", 120, 119);
  canvas.setTextDatum(top_right);
  canvas.drawString("2472MHz", 234, 119);

  // Scrolling SDR Waterfall spectrogram (x = 6..234, y = 129..187, 48 rows -> 58px)
  const int16_t wfX = 6;
  const int16_t wfY = 129;
  const int16_t wfW = 228;
  const int16_t wfH = 58;
  canvas.fillRect(wfX, wfY, wfW, wfH, 0x0022);
  for (uint8_t r = 0; r < WIFI_SDR_WF_ROWS; r++) {
    int16_t ry = wfY + 1 + ((int16_t)r * (wfH - 2)) / WIFI_SDR_WF_ROWS;
    int16_t rh = 2;
    if (ry + rh > wfY + wfH - 1) rh = (wfY + wfH - 1) - ry;
    if (rh <= 0) continue;
    for (uint8_t b = 0; b < WIFI_SDR_BINS; b++) {
      uint8_t cIdx = (uint8_t)(wifiSdrWaterfall[r][b] >> 3);
      if (cIdx > 31) cIdx = 31;
      int16_t bx = wfX + 2 + ((int16_t)b * (wfW - 4)) / WIFI_SDR_BINS;
      canvas.fillRect(bx, ry, 5, rh, SPEC_COLOR_LUT[cIdx]);
    }
  }
  canvas.drawRect(wfX, wfY, wfW, wfH, COLOR_HEX_BORDER);
  canvas.drawFastVLine(tuneX, wfY + 1, wfH - 2, COLOR_WARN);

  // Frame counters + Noise floor line (y = 190..204)
  char statBuf[38];
  snprintf(statBuf, sizeof(statBuf), "M:%u D:%u C:%u  NF:%ddBm",
           (unsigned)wifiSdrDispMgmt, (unsigned)wifiSdrDispData,
           (unsigned)wifiSdrDispCtrl, (int)wifiSdrNoiseFloor);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(statBuf, 120, 197);

  // Bottom control bar (y = 209..236)
  canvas.fillRoundRect(6, 209, 56, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 209, 56, 27, 6, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("< CH", 34, 222);

  canvas.fillRoundRect(66, 209, 60, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(66, 209, 60, 27, 6, COLOR_HEX_BORDER);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("PK RST", 96, 222);

  uint16_t audCol = wifiSdrAudioDemod ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(130, 209, 46, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(130, 209, 46, 27, 6, audCol);
  canvas.setTextColor(audCol, COLOR_HEX_FILL);
  canvas.drawString(wifiSdrAudioDemod ? "AUD+" : "AUD", 153, 222);

  canvas.fillRoundRect(180, 209, 54, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(180, 209, 54, 27, 6, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("CH >", 207, 222);
}

void handleWifiSdrScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop Wi-Fi SDR promiscuous receiver and return to main menu
  if (x <= 44 && y <= 34) {
    stopWifiSdr();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (!settingWifiEnabled) return;
  // Top-right SCAN / LOCK mode toggle
  if (x >= 196 && y <= 34) {
    wifiSdrLockMode = !wifiSdrLockMode;
    wifiSdrScanChan = wifiSdrTuneChan;
    esp_wifi_set_channel(wifiSdrScanChan, WIFI_SECOND_CHAN_NONE);
    renderCurrentScreen();
    return;
  }
  // Tap directly on spectrum or waterfall to tune channel 1..13
  if (x >= 6 && x <= 234 && y >= 56 && y <= 187) {
    int32_t ch = 1 + ((int32_t)(x - 6) * (WIFI_SDR_CHANNELS - 1) + 114) / 228;
    if (ch < 1) ch = 1;
    if (ch > WIFI_SDR_CHANNELS) ch = WIFI_SDR_CHANNELS;
    wifiSdrTuneChan = (uint8_t)ch;
    if (wifiSdrLockMode) {
      wifiSdrScanChan = wifiSdrTuneChan;
      esp_wifi_set_channel(wifiSdrScanChan, WIFI_SECOND_CHAN_NONE);
    }
    renderCurrentScreen();
    return;
  }
  // Bottom controls bar (y = 208..238)
  if (y >= 208 && y <= 238) {
    if (x <= 64) {
      wifiSdrTuneChan = (wifiSdrTuneChan > 1) ? (uint8_t)(wifiSdrTuneChan - 1) : WIFI_SDR_CHANNELS;
      if (wifiSdrLockMode) {
        wifiSdrScanChan = wifiSdrTuneChan;
        esp_wifi_set_channel(wifiSdrScanChan, WIFI_SECOND_CHAN_NONE);
      }
      renderCurrentScreen();
    } else if (x <= 128) {
      resetWifiSdrPeaks();
      renderCurrentScreen();
    } else if (x <= 178) {
      wifiSdrAudioDemod = !wifiSdrAudioDemod;
      if (!wifiSdrAudioDemod) {
        stopCwToneAudio();
      }
      renderCurrentScreen();
    } else {
      wifiSdrTuneChan = (uint8_t)((wifiSdrTuneChan % WIFI_SDR_CHANNELS) + 1);
      if (wifiSdrLockMode) {
        wifiSdrScanChan = wifiSdrTuneChan;
        esp_wifi_set_channel(wifiSdrScanChan, WIFI_SECOND_CHAN_NONE);
      }
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_WIFI_SDR_H
