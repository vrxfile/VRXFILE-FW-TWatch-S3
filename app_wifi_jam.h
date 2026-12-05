#ifndef APP_WIFI_JAM_H
#define APP_WIFI_JAM_H

// ============================================================================
// WI-FI JAM DETECT MODULE (PROMISCUOUS DEAUTH/DISASSOC SNIFFER & RENDER)
// ============================================================================

// 802.11 promiscuous packet callback counting Deauth (0x0C) and Disassociation (0x0A) frames
void IRAM_ATTR wifiJamPromiscuousCb(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT || buf == nullptr) return;
  const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
  if (pkt->rx_ctrl.sig_len < 2) return;
  uint8_t fc0 = pkt->payload[0];
  uint8_t frameType = (fc0 >> 2) & 0x03;
  uint8_t frameSub  = (fc0 >> 4) & 0x0F;
  // Management frame (0x00), Subtype 0x0C (Deauthentication) or 0x0A (Disassociation)
  if (frameType == 0x00 && (frameSub == 0x0C || frameSub == 0x0A)) {
    portENTER_CRITICAL_ISR(&wifiJamMux);
    wifiJamCurrPkts++;
    portEXIT_CRITICAL_ISR(&wifiJamMux);
  }
}

// Start Wi-Fi jam detector (hop channels 1..11 in promiscuous mode)
void startWifiJamDetect() {
  if (!settingWifiEnabled) {
    wifiJamActive = false;
    return;
  }
  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();
  wifiJamWasConnected = (WiFi.status() == WL_CONNECTED);
  WiFi.mode(WIFI_STA);
  if (wifiJamWasConnected) {
    WiFi.disconnect(false);
  }
  memset(wifiJamPps, 0, sizeof(wifiJamPps));
  portENTER_CRITICAL(&wifiJamMux);
  wifiJamCurrPkts = 0;
  portEXIT_CRITICAL(&wifiJamMux);

  wifi_promiscuous_filter_t filt;
  filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
  esp_wifi_set_promiscuous_filter(&filt);
  esp_wifi_set_promiscuous_rx_cb(&wifiJamPromiscuousCb);
  esp_wifi_set_promiscuous(true);

  wifiJamCurrChan = 1;
  esp_wifi_set_channel(wifiJamCurrChan, WIFI_SECOND_CHAN_NONE);
  wifiJamChanStartMs = millis();
  wifiJamActive = true;
}

// Stop promiscuous mode and restore normal STA operation
void stopWifiJamDetect() {
  if (!wifiJamActive) return;
  esp_wifi_set_promiscuous(false);
  esp_wifi_set_promiscuous_rx_cb(nullptr);
  wifiJamActive = false;
  if (wifiJamWasConnected && settingWifiEnabled) {
    WiFi.reconnect();
  }
  wifiJamWasConnected = false;
}

// Channel hopping 1..11 and Deauth/Disassoc frames-per-second calculation for Wi-Fi jam detect
void updateWifiJamDetect(uint32_t now) {
  uint32_t elapsed = now - wifiJamChanStartMs;
  if (elapsed >= WIFI_JAM_DWELL_MS) {
    uint32_t pkts = 0;
    portENTER_CRITICAL(&wifiJamMux);
    pkts = wifiJamCurrPkts;
    wifiJamCurrPkts = 0;
    portEXIT_CRITICAL(&wifiJamMux);

    uint32_t pps = (elapsed > 0) ? ((pkts * 1000UL + elapsed / 2UL) / elapsed) : 0;
    if (pps > 9999UL) pps = 9999UL;
    if (wifiJamCurrChan >= 1 && wifiJamCurrChan <= WIFI_JAM_CHANNELS) {
      wifiJamPps[wifiJamCurrChan - 1] = (uint16_t)pps;
    }

    wifiJamCurrChan++;
    if (wifiJamCurrChan > WIFI_JAM_CHANNELS) {
      wifiJamCurrChan = 1;
    }
    esp_wifi_set_channel(wifiJamCurrChan, WIFI_SECOND_CHAN_NONE);
    wifiJamChanStartMs = now;

    if (blState != BL_STATE_OFF) {
      renderCurrentScreen();
    }
  }
}

// Draw Wi-Fi jam detect screen (Deauth/Disassoc frames/s, 0..250/s scale, channels 1..11)
void drawWifiJamDetectScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  uint16_t maxPps = 0;
  for (uint8_t ch = 0; ch < WIFI_JAM_CHANNELS; ch++) {
    if (wifiJamPps[ch] > maxPps) maxPps = wifiJamPps[ch];
  }

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  if (maxPps >= 30) {
    canvas.setTextColor(COLOR_RED, COLOR_BG);
    canvas.drawString("WI-FI JAM ALERT (0-250/s)", 120, 31);
  } else {
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("WI-FI JAM DETECT (0-250/s)", 120, 31);
  }

  const int16_t startY  = 42;
  const int16_t rowStep = 18;
  const int16_t barX    = 38;
  const int16_t barW    = 158;
  const int16_t barH    = 14;

  char chBuf[8];
  char ppsBuf[8];

  for (uint8_t ch = 0; ch < WIFI_JAM_CHANNELS; ch++) {
    int16_t ry   = (int16_t)(startY + ch * rowStep);
    int16_t midY = (int16_t)(ry + barH / 2);
    uint16_t pps = wifiJamPps[ch];
    uint16_t clamped = (pps > WIFI_JAM_MAX_PPS) ? WIFI_JAM_MAX_PPS : pps;
    bool isScanningCh = (wifiJamActive && wifiJamCurrChan == (uint8_t)(ch + 1));

    // Channel number on left
    snprintf(chBuf, sizeof(chBuf), "Ch%2u", (unsigned)(ch + 1));
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(isScanningCh ? COLOR_ACCENT : COLOR_TEXT, COLOR_BG);
    canvas.drawString(chBuf, 6, midY);

    // Deauthentication frame rate bar (0..250 pkt/s)
    canvas.fillRect(barX, ry, barW, barH, COLOR_TOPBAR);
    for (uint8_t q = 1; q <= 3; q++) {
      int16_t qx = (int16_t)(barX + (barW * q) / 4);
      canvas.drawFastVLine(qx, ry + 1, barH - 2, COLOR_HEX_FILL);
    }

    int16_t fillW = (int16_t)(((int32_t)(barW - 2) * clamped + (WIFI_JAM_MAX_PPS / 2)) / WIFI_JAM_MAX_PPS);
    uint16_t barCol = (pps < 30) ? COLOR_GREEN : ((pps < 120) ? COLOR_WARN : COLOR_RED);
    if (fillW > 0) {
      canvas.fillRect(barX + 1, ry + 1, fillW, barH - 2, barCol);
    }
    canvas.drawRect(barX, ry, barW, barH, isScanningCh ? COLOR_ACCENT : COLOR_HEX_BORDER);

    // Numeric pkt/s value on right
    if (pps > WIFI_JAM_MAX_PPS) {
      snprintf(ppsBuf, sizeof(ppsBuf), "250+");
    } else {
      snprintf(ppsBuf, sizeof(ppsBuf), "%3u", (unsigned)pps);
    }
    canvas.setTextDatum(middle_right);
    canvas.setTextColor((pps == 0) ? COLOR_SUBTEXT : barCol, COLOR_BG);
    canvas.drawString(ppsBuf, 236, midY);
  }
}

// Handle touch events on Wi-Fi jam detect screen
void handleWifiJamScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop promiscuous mode and return to main menu
  if (x <= 44 && y <= 34) {
    stopWifiJamDetect();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_WIFI_JAM_H
