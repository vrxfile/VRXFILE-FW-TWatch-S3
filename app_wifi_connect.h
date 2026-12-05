#ifndef APP_WIFI_CONNECT_H
#define APP_WIFI_CONNECT_H

// ============================================================================
// WI-FI CONNECT MODULE (SCAN, 4-PAGE KEYBOARD, CONNECT FLOW & TOUCH HANDLER)
// ============================================================================

// Scan nearby Wi-Fi networks for Wi-Fi connect screen
void scanWifiNetworks() {
  stopTouchVibrationNow();
  if (!settingWifiEnabled) {
    wifiScanCount = 0;
    wifiScrollOffset = 0;
    return;
  }
  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.disconnect(false);
  }
  delay(60);

  wifiScanCount = 0;
  wifiScrollOffset = 0;

  int16_t n = WiFi.scanNetworks(false, false);
  if (n <= 0) {
    // One clean recovery retry in case the 2.4 GHz radio was just handed back from BLE
    WiFi.scanDelete();
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect(false);
    }
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    delay(120);
    n = WiFi.scanNetworks(false, false);
  }
  if (n > 0) {
    for (int16_t i = 0; i < n && wifiScanCount < WIFI_SCAN_MAX; i++) {
      String ssidStr = WiFi.SSID(i);
      if (ssidStr.length() == 0) continue;

      // Skip duplicate SSIDs (keep access point with strongest RSSI)
      bool duplicate = false;
      for (uint8_t j = 0; j < wifiScanCount; j++) {
        if (strcmp(wifiScanList[j].ssid, ssidStr.c_str()) == 0) {
          if (WiFi.RSSI(i) > wifiScanList[j].rssi) {
            wifiScanList[j].rssi = WiFi.RSSI(i);
          }
          duplicate = true;
          break;
        }
      }
      if (duplicate) continue;

      strncpy(wifiScanList[wifiScanCount].ssid, ssidStr.c_str(), 32);
      wifiScanList[wifiScanCount].ssid[32] = '\0';
      wifiScanList[wifiScanCount].rssi = WiFi.RSSI(i);
      wifiScanList[wifiScanCount].isLocked = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
      wifiScanCount++;
    }
  }
  WiFi.scanDelete();

  // Sort network list by descending signal strength (RSSI)
  for (uint8_t i = 0; i + 1 < wifiScanCount; i++) {
    for (uint8_t j = i + 1; j < wifiScanCount; j++) {
      if (wifiScanList[j].rssi > wifiScanList[i].rssi) {
        WifiScanItem tmp = wifiScanList[i];
        wifiScanList[i] = wifiScanList[j];
        wifiScanList[j] = tmp;
      }
    }
  }
}

// Start connection to selected Wi-Fi network
void startWifiConnectAttempt() {
  if (!settingWifiEnabled) {
    wifiConnectSuccess = false;
    wifiView = WIFI_VIEW_RESULT;
    return;
  }
  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(40);

  if (wifiSelectedLocked) {
    WiFi.begin(wifiSelectedSsid, wifiPasswordBuf);
  } else {
    WiFi.begin(wifiSelectedSsid);
  }

  wifiConnectStartMs = millis();
  wifiView = WIFI_VIEW_CONNECTING;
}

// Monitor active connection attempt from Wi-Fi connect screen
void updateWifiConnectState(uint32_t now) {
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    wifiConnectSuccess = true;
    saveWifiCredentialLIFO(wifiSelectedSsid, wifiSelectedLocked ? wifiPasswordBuf : "");
    wifiView = WIFI_VIEW_RESULT;
    renderCurrentScreen();
    return;
  }
  if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL || (now - wifiConnectStartMs >= WIFI_CONNECT_TIMEOUT)) {
    WiFi.disconnect();
    wifiConnectSuccess = false;
    wifiView = WIFI_VIEW_RESULT;
    renderCurrentScreen();
    return;
  }
}

// Keyboard page badge (1..4) in top-right corner of Wi-Fi password screen
void drawTopRightKbPageIcon() {
  uint16_t borderCol = (wifiKbPage == 0) ? COLOR_ACCENT : ((wifiKbPage == 3) ? COLOR_GREEN : COLOR_WARN);
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);

  char pageBuf[6];
  snprintf(pageBuf, sizeof(pageBuf), "%u/4", (unsigned)(wifiKbPage + 1));
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(borderCol, COLOR_HEX_FILL);
  canvas.drawString(pageBuf, 220, 14);
}

// Draw miniature padlock icon for encrypted Wi-Fi network
void drawWifiLockIcon(int16_t cx, int16_t cy, uint16_t color) {
  canvas.drawArc(cx, cy - 3, 4, 3, 180, 360, color);
  canvas.drawLine(cx - 3, cy - 3, cx - 3, cy, color);
  canvas.drawLine(cx + 3, cy - 3, cx + 3, cy, color);
  canvas.fillRoundRect(cx - 5, cy, 11, 8, 2, color);
  canvas.fillCircle(cx, cy + 4, 1, COLOR_HEX_FILL);
}

// Draw Wi-Fi connect screen (SCREEN_WIFI_CONNECT)
void drawWifiConnectScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (wifiView == WIFI_VIEW_SCANNING) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("WI-FI CONNECT", 120, 96);
    canvas.setTextColor(COLOR_TEXT, COLOR_BG);
    canvas.drawString("Scanning networks...", 120, 130);
    return;
  }

  if (wifiView == WIFI_VIEW_LIST) {
    // Scroll-up button (top-right triangle below status bar)
    bool canUp = (wifiScrollOffset > 0);
    uint16_t upCol = canUp ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(200, 34, 34, 44, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 34, 34, 44, 6, upCol);
    canvas.fillTriangle(217, 46, 207, 64, 227, 64, upCol);

    // Scroll-down button (bottom-right triangle)
    bool canDown = (wifiScrollOffset + WIFI_VISIBLE_ROWS < wifiScanCount);
    uint16_t downCol = canDown ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(200, 190, 34, 44, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 190, 34, 44, 6, downCol);
    canvas.fillTriangle(217, 222, 207, 204, 227, 204, downCol);

    // Scroll indicator between triangles
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    char idxBuf[12];
    if (wifiScanCount > 0) {
      snprintf(idxBuf, sizeof(idxBuf), "%u/%u", (unsigned)(wifiScrollOffset + 1), (unsigned)wifiScanCount);
    } else {
      snprintf(idxBuf, sizeof(idxBuf), "0/0");
    }
    canvas.drawString(idxBuf, 217, 134);

    if (wifiScanCount == 0) {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("No Wi-Fi found", 100, 134);
      return;
    }

    String activeSsid = (WiFi.status() == WL_CONNECTED) ? WiFi.SSID() : "";

    for (uint8_t row = 0; row < WIFI_VISIBLE_ROWS; row++) {
      uint8_t idx = (uint8_t)(wifiScrollOffset + row);
      if (idx >= wifiScanCount) break;

      int16_t ry = (int16_t)(34 + row * 40);
      bool isCurr = (activeSsid.length() > 0 && strcmp(wifiScanList[idx].ssid, activeSsid.c_str()) == 0);
      uint16_t fillCol = isCurr ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bordCol = isCurr ? COLOR_GREEN : COLOR_ACCENT;

      canvas.fillRoundRect(6, ry, 188, 36, 5, fillCol);
      canvas.drawRoundRect(6, ry, 188, 36, 5, bordCol);

      // Padlock icon on the right for encrypted networks
      if (wifiScanList[idx].isLocked) {
        drawWifiLockIcon(180, ry + 18, COLOR_WARN);
      }

      // Network SSID (truncated to 18 chars to fit cleanly)
      char shortSsid[20];
      strncpy(shortSsid, wifiScanList[idx].ssid, 18);
      shortSsid[18] = '\0';

      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(isCurr ? COLOR_GREEN : COLOR_TEXT, fillCol);
      canvas.drawString(shortSsid, 12, ry + 18);
    }
    return;
  }

  if (wifiView == WIFI_VIEW_PASSWORD) {
    drawTopRightKbPageIcon();

    // SSID header and password entry box (calculator display style)
    canvas.fillRoundRect(6, 31, 228, 34, 5, COLOR_TOPBAR);
    canvas.drawRoundRect(6, 31, 228, 34, 5, COLOR_HEX_BORDER);

    char ssidCap[24];
    strncpy(ssidCap, wifiSelectedSsid, 22);
    ssidCap[22] = '\0';
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
    canvas.drawString(ssidCap, 11, 34);

    // Show trailing characters if password exceeds 22 chars
    size_t passLen = strlen(wifiPasswordBuf);
    const char* dispPass = (passLen > 22) ? (wifiPasswordBuf + (passLen - 22)) : wifiPasswordBuf;
    canvas.setTextDatum(bottom_left);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString((passLen > 0) ? dispPass : "Password...", 11, 63);

    // On-screen keyboard (3 character rows + bottom Shift / <- / Enter row)
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);

    if (wifiKbPage == 0 || wifiKbPage == 3) {
      const char* keys = (wifiKbPage == 0)
                           ? (wifiKbShift ? WIFI_KB_P0_HI : WIFI_KB_P0_LO)
                           : (wifiKbShift ? WIFI_KB_P3_HI : WIFI_KB_P3_LO);
      for (uint8_t i = 0; i < 12; i++) {
        int16_t bx = (int16_t)(6 + (i % 4) * 57);
        int16_t by = (int16_t)(69 + (i / 4) * 42);
        canvas.fillRoundRect(bx, by, 54, 38, 5, COLOR_HEX_FILL);
        canvas.drawRoundRect(bx, by, 54, 38, 5, COLOR_HEX_BORDER);
        char chBuf[2] = {keys[i], '\0'};
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(chBuf, bx + 27, by + 19);
      }
    } else if (wifiKbPage == 1) {
      const char* keys = wifiKbShift ? WIFI_KB_P1_HI : WIFI_KB_P1_LO;
      for (uint8_t i = 0; i < 8; i++) {
        int16_t bx = (int16_t)(6 + (i % 4) * 57);
        int16_t by = (int16_t)(69 + (i / 4) * 42);
        canvas.fillRoundRect(bx, by, 54, 38, 5, COLOR_HEX_FILL);
        canvas.drawRoundRect(bx, by, 54, 38, 5, COLOR_HEX_BORDER);
        char chBuf[2] = {keys[i], '\0'};
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(chBuf, bx + 27, by + 19);
      }
      // Row 3: b n m (3 wide keys, 73 px each)
      for (uint8_t c = 0; c < 3; c++) {
        int16_t bx = (int16_t)(6 + c * 77);
        int16_t by = 153;
        canvas.fillRoundRect(bx, by, 74, 38, 5, COLOR_HEX_FILL);
        canvas.drawRoundRect(bx, by, 74, 38, 5, COLOR_HEX_BORDER);
        char chBuf[2] = {keys[8 + c], '\0'};
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(chBuf, bx + 37, by + 19);
      }
    } else {
      // Page 3 (wifiKbPage == 2): o p [ ] / l ; ' , / . /
      const char* keys = wifiKbShift ? WIFI_KB_P2_HI : WIFI_KB_P2_LO;
      for (uint8_t i = 0; i < 8; i++) {
        int16_t bx = (int16_t)(6 + (i % 4) * 57);
        int16_t by = (int16_t)(69 + (i / 4) * 42);
        canvas.fillRoundRect(bx, by, 54, 38, 5, COLOR_HEX_FILL);
        canvas.drawRoundRect(bx, by, 54, 38, 5, COLOR_HEX_BORDER);
        char chBuf[2] = {keys[i], '\0'};
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(chBuf, bx + 27, by + 19);
      }
      // Row 3: . and / (2 wide keys, 111 px each)
      for (uint8_t c = 0; c < 2; c++) {
        int16_t bx = (int16_t)(6 + c * 117);
        int16_t by = 153;
        canvas.fillRoundRect(bx, by, 111, 38, 5, COLOR_HEX_FILL);
        canvas.drawRoundRect(bx, by, 111, 38, 5, COLOR_HEX_BORDER);
        char chBuf[2] = {keys[8 + c], '\0'};
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(chBuf, bx + 55, by + 19);
      }
    }

    // Bottom control row (y = 195): Shift | <- | Enter
    uint16_t shiftFill = wifiKbShift ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t shiftBord = wifiKbShift ? COLOR_WARN : COLOR_ACCENT;
    canvas.fillRoundRect(6, 195, 54, 38, 5, shiftFill);
    canvas.drawRoundRect(6, 195, 54, 38, 5, shiftBord);
    canvas.setTextColor(wifiKbShift ? COLOR_WARN : COLOR_TEXT, shiftFill);
    canvas.drawString(wifiKbShift ? "ABC" : "abc", 33, 214);

    canvas.fillRoundRect(63, 195, 54, 38, 5, COLOR_HEX_FILL);
    canvas.drawRoundRect(63, 195, 54, 38, 5, COLOR_RED);
    canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
    canvas.drawString("<-", 90, 214);

    canvas.fillRoundRect(120, 195, 114, 38, 5, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(120, 195, 114, 38, 5, COLOR_GREEN);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
    canvas.drawString("Enter", 177, 214);
    return;
  }

  if (wifiView == WIFI_VIEW_CONNECTING) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("Connecting to:", 120, 94);
    canvas.setTextColor(COLOR_TEXT, COLOR_BG);
    canvas.drawString(wifiSelectedSsid, 120, 124);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("Please wait...", 120, 154);
    return;
  }

  // WIFI_VIEW_RESULT: success/failure status message and OK button
  canvas.setTextDatum(middle_center);
  if (wifiConnectSuccess) {
    canvas.drawCircle(120, 74, 22, COLOR_GREEN);
    canvas.drawLine(110, 74, 117, 82, COLOR_GREEN);
    canvas.drawLine(111, 74, 117, 81, COLOR_GREEN);
    canvas.drawLine(117, 82, 131, 66, COLOR_GREEN);
    canvas.drawLine(117, 81, 130, 66, COLOR_GREEN);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_GREEN, COLOR_BG);
    canvas.drawString("Connected!", 120, 114);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_BG);
    canvas.drawString(wifiSelectedSsid, 120, 136);

    String ipStr = WiFi.localIP().toString();
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString(ipStr.c_str(), 120, 152);
  } else {
    canvas.drawCircle(120, 74, 22, COLOR_RED);
    canvas.drawLine(111, 65, 129, 83, COLOR_RED);
    canvas.drawLine(112, 65, 129, 82, COLOR_RED);
    canvas.drawLine(129, 65, 111, 83, COLOR_RED);
    canvas.drawLine(128, 65, 111, 82, COLOR_RED);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_RED, COLOR_BG);
    canvas.drawString("Connection Error", 120, 114);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("Wrong password or timeout", 120, 138);
  }

  // OK button -> return to main menu
  canvas.fillRoundRect(65, 178, 110, 42, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(65, 178, 110, 42, 8, wifiConnectSuccess ? COLOR_GREEN : COLOR_ACCENT);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 120, 200);
}

// Handle touch events on Wi-Fi connect screen
void handleWifiConnectScreenTap(int16_t x, int16_t y) {
  // Exit to main menu on top-left X tap
  if (x <= 44 && y <= 34) {
    if (wifiView == WIFI_VIEW_CONNECTING) {
      WiFi.disconnect();
    }
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (wifiView == WIFI_VIEW_LIST) {
    // Scroll-up button (top-right)
    if (x >= 196 && y >= 34 && y <= 84) {
      if (wifiScrollOffset > 0) {
        wifiScrollOffset--;
        renderCurrentScreen();
      }
      return;
    }
    // Scroll-down button (bottom-right)
    if (x >= 196 && y >= 184 && y <= 238) {
      if (wifiScrollOffset + WIFI_VISIBLE_ROWS < wifiScanCount) {
        wifiScrollOffset++;
        renderCurrentScreen();
      }
      return;
    }
    // Tap on a network row in the list
    if (x >= 6 && x <= 194 && y >= 34 && y < 234) {
      uint8_t row = (uint8_t)((y - 34) / 40);
      uint8_t idx = (uint8_t)(wifiScrollOffset + row);
      if (row < WIFI_VISIBLE_ROWS && idx < wifiScanCount) {
        strncpy(wifiSelectedSsid, wifiScanList[idx].ssid, 32);
        wifiSelectedSsid[32] = '\0';
        wifiSelectedLocked = wifiScanList[idx].isLocked;
        wifiPasswordBuf[0] = '\0';
        wifiKbPage = 0;
        wifiKbShift = false;

        if (wifiSelectedLocked) {
          wifiView = WIFI_VIEW_PASSWORD;
          renderCurrentScreen();
        } else {
          startWifiConnectAttempt();
          renderCurrentScreen();
        }
      }
      return;
    }
  }
  else if (wifiView == WIFI_VIEW_PASSWORD) {
    // Top-right button -> cycle 4 keyboard character pages
    if (x >= 196 && y <= 34) {
      wifiKbPage = (uint8_t)((wifiKbPage + 1) % 4);
      renderCurrentScreen();
      return;
    }

    // Bottom row (Shift / <- / Enter)
    if (y >= 194 && y <= 236) {
      if (x >= 6 && x <= 60) {
        wifiKbShift = !wifiKbShift;
        renderCurrentScreen();
        return;
      }
      if (x >= 62 && x <= 117) {
        size_t len = strlen(wifiPasswordBuf);
        if (len > 0) {
          wifiPasswordBuf[len - 1] = '\0';
          renderCurrentScreen();
        }
        return;
      }
      if (x >= 120 && x <= 234) {
        startWifiConnectAttempt();
        renderCurrentScreen();
        return;
      }
    }

    // 3 character key rows (y = 69..192)
    if (y >= 68 && y < 194) {
      int8_t row = (int8_t)((y - 69) / 42);
      row = constrain(row, (int8_t)0, (int8_t)2);
      char ch = 0;

      if (wifiKbPage == 0 || wifiKbPage == 3) {
        int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
        const char* keys = (wifiKbPage == 0)
                             ? (wifiKbShift ? WIFI_KB_P0_HI : WIFI_KB_P0_LO)
                             : (wifiKbShift ? WIFI_KB_P3_HI : WIFI_KB_P3_LO);
        ch = keys[row * 4 + col];
      } else if (wifiKbPage == 1) {
        const char* keys = wifiKbShift ? WIFI_KB_P1_HI : WIFI_KB_P1_LO;
        if (row < 2) {
          int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
          ch = keys[row * 4 + col];
        } else {
          int8_t col = constrain((int8_t)((x - 6) / 77), (int8_t)0, (int8_t)2);
          ch = keys[8 + col];
        }
      } else {
        const char* keys = wifiKbShift ? WIFI_KB_P2_HI : WIFI_KB_P2_LO;
        if (row < 2) {
          int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
          ch = keys[row * 4 + col];
        } else {
          int8_t col = (x < 120) ? 0 : 1;
          ch = keys[8 + col];
        }
      }

      if (ch != 0) {
        size_t len = strlen(wifiPasswordBuf);
        if (len < 63) {
          wifiPasswordBuf[len] = ch;
          wifiPasswordBuf[len + 1] = '\0';
          renderCurrentScreen();
        }
      }
      return;
    }
  }
  else if (wifiView == WIFI_VIEW_RESULT) {
    // Tap OK button -> return to main menu
    if (x >= 55 && x <= 185 && y >= 170 && y <= 230) {
      currentScreen = SCREEN_MAIN_MENU;
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_WIFI_CONNECT_H
