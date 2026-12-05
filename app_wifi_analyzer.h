#ifndef APP_WIFI_ANALYZER_H
#define APP_WIFI_ANALYZER_H

// ============================================================================
// WI-FI ANALYZER MODULE (11-CHANNEL OCCUPANCY SCANNER, RENDER & TOUCH HANDLER)
// ============================================================================

// Start asynchronous Wi-Fi scan for channel analyzer (channels 1..11)
void startWifiAnalyzerScan() {
  if (!settingWifiEnabled) {
    wifiAnalyzerScanning = false;
    return;
  }
  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();
  WiFi.mode(WIFI_STA);
  int16_t res = WiFi.scanNetworks(true, true);
  wifiAnalyzerScanning = (res == WIFI_SCAN_RUNNING);
  lastWifiAnalyzerScanMs = millis();
}

// Asynchronous scan and occupancy calculation across 11 Wi-Fi channels in Wi-Fi analyzer
void updateWifiAnalyzerScan(uint32_t now) {
  if (wifiAnalyzerScanning) {
    int16_t n = WiFi.scanComplete();
    if (n >= 0) {
      float rawLoad[WIFI_ANALYZER_CHANNELS];
      uint8_t apCounts[WIFI_ANALYZER_CHANNELS];
      for (uint8_t k = 0; k < WIFI_ANALYZER_CHANNELS; k++) {
        rawLoad[k] = 0.0f;
        apCounts[k] = 0;
      }
      for (int16_t i = 0; i < n; i++) {
        int32_t ch = WiFi.channel(i);
        if (ch < 1 || ch > WIFI_ANALYZER_CHANNELS) continue;
        if (apCounts[ch - 1] < 255) apCounts[ch - 1]++;

        int32_t rssi = WiFi.RSSI(i);
        if (rssi < -100) rssi = -100;
        if (rssi > -30)  rssi = -30;
        float sig = (float)(rssi + 100) / 70.0f;

        for (int8_t k = 0; k < WIFI_ANALYZER_CHANNELS; k++) {
          int32_t dist = abs((int32_t)(k + 1) - ch);
          if (dist == 0) {
            rawLoad[k] += 6.0f + sig * 32.0f;
          } else if (dist == 1) {
            rawLoad[k] += sig * 18.0f;
          } else if (dist == 2) {
            rawLoad[k] += sig * 8.0f;
          }
        }
      }
      for (uint8_t k = 0; k < WIFI_ANALYZER_CHANNELS; k++) {
        int32_t pct = (int32_t)lroundf(rawLoad[k]);
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        wifiAnalyzerLoad[k] = (uint8_t)pct;
        wifiAnalyzerApCount[k] = apCounts[k];
      }
      WiFi.scanDelete();
      wifiAnalyzerScanning = false;
      wifiAnalyzerHasData = true;
      lastWifiAnalyzerScanMs = now;
      if (blState != BL_STATE_OFF) {
        renderCurrentScreen();
      }
    } else if (n == WIFI_SCAN_FAILED) {
      wifiAnalyzerScanning = false;
      lastWifiAnalyzerScanMs = now;
    }
  } else if (blState != BL_STATE_OFF && (now - lastWifiAnalyzerScanMs >= WIFI_ANALYZER_INTERVAL_MS)) {
    startWifiAnalyzerScan();
  }
}

// Draw Wi-Fi analyzer screen (11 Wi-Fi channels with occupancy bars)
void drawWifiAnalyzerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  if (!wifiAnalyzerHasData && wifiAnalyzerScanning) {
    canvas.setTextColor(COLOR_WARN, COLOR_BG);
    canvas.drawString("WI-FI ANALYZER (SCAN...)", 120, 31);
  } else {
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("WI-FI ANALYZER (CH 1-11)", 120, 31);
  }

  const int16_t startY  = 42;
  const int16_t rowStep = 18;
  const int16_t barX    = 38;
  const int16_t barW    = 164;
  const int16_t barH    = 14;

  char chBuf[8];
  char pctBuf[8];

  for (uint8_t ch = 0; ch < WIFI_ANALYZER_CHANNELS; ch++) {
    int16_t ry = (int16_t)(startY + ch * rowStep);
    int16_t midY = (int16_t)(ry + barH / 2);
    uint8_t load = wifiAnalyzerLoad[ch];
    if (load > 100) load = 100;

    // Channel number on left
    snprintf(chBuf, sizeof(chBuf), "Ch%2u", (unsigned)(ch + 1));
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_BG);
    canvas.drawString(chBuf, 6, midY);

    // Channel occupancy bar
    canvas.fillRect(barX, ry, barW, barH, COLOR_TOPBAR);
    for (uint8_t q = 1; q <= 3; q++) {
      int16_t qx = (int16_t)(barX + (barW * q) / 4);
      canvas.drawFastVLine(qx, ry + 1, barH - 2, COLOR_HEX_FILL);
    }

    int16_t fillW = (int16_t)(((int32_t)(barW - 2) * load + 50) / 100);
    uint16_t barCol = (load < 35) ? COLOR_GREEN : ((load < 70) ? COLOR_WARN : COLOR_RED);
    if (fillW > 0) {
      canvas.fillRect(barX + 1, ry + 1, fillW, barH - 2, barCol);
    }
    canvas.drawRect(barX, ry, barW, barH, COLOR_HEX_BORDER);

    // Occupancy percentage on right
    snprintf(pctBuf, sizeof(pctBuf), "%3u%%", (unsigned)load);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor((load == 0) ? COLOR_SUBTEXT : barCol, COLOR_BG);
    canvas.drawString(pctBuf, 235, midY);
  }
}

// Handle touch events on Wi-Fi analyzer screen
void handleWifiAnalyzerScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    if (wifiAnalyzerScanning) {
      WiFi.scanDelete();
      wifiAnalyzerScanning = false;
    }
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_WIFI_ANALYZER_H
