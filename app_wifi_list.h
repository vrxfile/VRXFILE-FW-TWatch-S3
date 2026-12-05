#ifndef APP_WIFI_LIST_H
#define APP_WIFI_LIST_H

// ============================================================================
// WI-FI LIST MODULE (SAVED NETWORKS LIST, DIALOG, CONNECT & TOUCH HANDLER)
// ============================================================================

// Start connection to saved network from Wi-Fi list screen
void startWifiListConnectAttempt() {
  if (wifiListSelectedIdx < 0 || wifiListSelectedIdx >= savedWifiCount) return;
  const SavedWifiCred& cred = savedWifiList[wifiListSelectedIdx];

  strncpy(wifiListConnectSsid, cred.ssid, 32);
  wifiListConnectSsid[32] = '\0';

  if (!settingWifiEnabled) {
    wifiListConnectSuccess = false;
    wifiListView = WIFILIST_VIEW_RESULT;
    return;
  }

  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(40);

  if (cred.pass[0] != '\0') {
    WiFi.begin(cred.ssid, cred.pass);
  } else {
    WiFi.begin(cred.ssid);
  }

  wifiListConnectStartMs = millis();
  wifiListView = WIFILIST_VIEW_CONNECTING;
}

// Monitor active connection attempt from Wi-Fi list screen
void updateWifiListConnectState(uint32_t now) {
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    wifiListConnectSuccess = true;
    wifiListView = WIFILIST_VIEW_RESULT;
    renderCurrentScreen();
    return;
  }
  if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL || (now - wifiListConnectStartMs >= WIFI_CONNECT_TIMEOUT)) {
    WiFi.disconnect();
    wifiListConnectSuccess = false;
    wifiListView = WIFILIST_VIEW_RESULT;
    renderCurrentScreen();
    return;
  }
}

// Draw Wi-Fi list screen (saved networks list and view/connect/delete dialog)
void drawWifiListScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon(); // Top-left X icon -> return to main menu

  if (wifiListView == WIFILIST_VIEW_LIST) {
    if (savedWifiCount == 0) {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("No saved networks", 120, 122);
      canvas.setFont(&fonts::Font0);
      canvas.drawString("Connect via Wi-Fi connect", 120, 146);
      return;
    }

    // List scroll triangle buttons on top-right and bottom-right
    bool canUp   = (wifiListScrollOffset > 0);
    bool canDown = ((uint16_t)wifiListScrollOffset + WIFI_VISIBLE_ROWS < savedWifiCount);

    canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

    char posBuf[12];
    snprintf(posBuf, sizeof(posBuf), "%u/%u", (unsigned)(wifiListScrollOffset + 1), (unsigned)savedWifiCount);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(posBuf, 217, 136);

    bool connected = (WiFi.status() == WL_CONNECTED);
    String currSsid = connected ? WiFi.SSID() : "";

    for (uint8_t r = 0; r < WIFI_VISIBLE_ROWS; r++) {
      uint8_t idx = (uint8_t)(wifiListScrollOffset + r);
      if (idx >= savedWifiCount) break;

      int16_t ry = (int16_t)(34 + r * 41);
      bool isCurr = connected && (strcmp(savedWifiList[idx].ssid, currSsid.c_str()) == 0);
      uint16_t fillCol = isCurr ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bordCol = isCurr ? COLOR_GREEN : COLOR_ACCENT;

      canvas.fillRoundRect(6, ry, 188, 37, 6, fillCol);
      canvas.drawRoundRect(6, ry, 188, 37, 6, bordCol);

      char shortSsid[20];
      strncpy(shortSsid, savedWifiList[idx].ssid, 18);
      shortSsid[18] = '\0';

      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(isCurr ? COLOR_GREEN : COLOR_TEXT, fillCol);
      canvas.drawString(shortSsid, 12, ry + 18);
    }
    return;
  }

  if (wifiListView == WIFILIST_VIEW_CONNECTING) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("Connecting...", 120, 102);

    char shortSsid[23];
    strncpy(shortSsid, wifiListConnectSsid, 22);
    shortSsid[22] = '\0';
    canvas.setTextColor(COLOR_TEXT, COLOR_BG);
    canvas.drawString(shortSsid, 120, 130);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("Please wait", 120, 156);
    return;
  }

  if (wifiListView == WIFILIST_VIEW_RESULT) {
    canvas.setTextDatum(middle_center);
    if (wifiListConnectSuccess) {
      canvas.drawCircle(120, 74, 22, COLOR_GREEN);
      canvas.drawLine(109, 74, 117, 83, COLOR_GREEN);
      canvas.drawLine(109, 75, 117, 84, COLOR_GREEN);
      canvas.drawLine(117, 83, 132, 65, COLOR_GREEN);
      canvas.drawLine(117, 84, 132, 66, COLOR_GREEN);

      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_GREEN, COLOR_BG);
      canvas.drawString("Connected!", 120, 114);

      char shortSsid[23];
      strncpy(shortSsid, wifiListConnectSsid, 22);
      shortSsid[22] = '\0';
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(shortSsid, 120, 136);

      String ipStr = WiFi.localIP().toString();
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString(ipStr.c_str(), 120, 156);
    } else {
      canvas.drawCircle(120, 74, 22, COLOR_RED);
      canvas.drawLine(111, 65, 129, 83, COLOR_RED);
      canvas.drawLine(112, 65, 129, 82, COLOR_RED);
      canvas.drawLine(129, 65, 111, 83, COLOR_RED);
      canvas.drawLine(128, 65, 111, 82, COLOR_RED);

      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_RED, COLOR_BG);
      canvas.drawString("Connection error", 120, 114);

      char shortSsid[23];
      strncpy(shortSsid, wifiListConnectSsid, 22);
      shortSsid[22] = '\0';
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(shortSsid, 120, 136);

      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("Network unavailable", 120, 156);
    }

    // OK button -> return to main menu
    canvas.fillRoundRect(65, 178, 110, 42, 8, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(65, 178, 110, 42, 8, wifiListConnectSuccess ? COLOR_GREEN : COLOR_ACCENT);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
    canvas.drawString("OK", 120, 200);
    return;
  }

  // Dialog showing SSID, password, and OK / Connect / Delete buttons
  if (wifiListSelectedIdx < 0 || wifiListSelectedIdx >= savedWifiCount) {
    wifiListView = WIFILIST_VIEW_LIST;
    return;
  }

  const SavedWifiCred& cred = savedWifiList[wifiListSelectedIdx];

  canvas.fillRoundRect(10, 38, 220, 124, 8, COLOR_TOPBAR);
  canvas.drawRoundRect(10, 38, 220, 124, 8, COLOR_ACCENT);

  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("NETWORK:", 18, 46);

  char ssidLine[23];
  strncpy(ssidLine, cred.ssid, 22);
  ssidLine[22] = '\0';
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(ssidLine, 18, 60);

  canvas.drawFastHLine(18, 86, 204, COLOR_HEX_BORDER);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("PASSWORD:", 18, 94);

  if (cred.pass[0] == '\0') {
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("(Open network)", 18, 108);
  } else {
    char passL1[23];
    strncpy(passL1, cred.pass, 22);
    passL1[22] = '\0';
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(passL1, 18, 108);

    if (strlen(cred.pass) > 22) {
      char passL2[23];
      strncpy(passL2, cred.pass + 22, 22);
      passL2[22] = '\0';
      canvas.drawString(passL2, 18, 130);
    }
  }

  // Three buttons: OK (left), Connect (center), and Delete (right)
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);

  canvas.fillRoundRect(8, 176, 66, 46, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(8, 176, 66, 46, 8, COLOR_GREEN);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 41, 199);

  canvas.fillRoundRect(80, 176, 80, 46, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(80, 176, 80, 46, 8, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
  canvas.drawString("Connect", 120, 199);

  canvas.fillRoundRect(166, 176, 66, 46, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(166, 176, 66, 46, 8, COLOR_RED);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString("Delete", 199, 199);
}

// Handle touch events on Wi-Fi list screen
void handleWifiListScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    wifiListView = WIFILIST_VIEW_LIST;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (wifiListView == WIFILIST_VIEW_LIST) {
    // Scroll up/down via right-side triangles
    if (x >= 196 && y >= 32 && y <= 94) {
      if (wifiListScrollOffset > 0) {
        wifiListScrollOffset--;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 196 && y >= 178 && y <= 239) {
      if ((uint16_t)wifiListScrollOffset + WIFI_VISIBLE_ROWS < savedWifiCount) {
        wifiListScrollOffset++;
        renderCurrentScreen();
      }
      return;
    }

    // Tap saved SSID -> dialog with SSID, password, and OK / Connect / Delete buttons
    if (x >= 4 && x <= 195 && y >= 34 && y < 34 + WIFI_VISIBLE_ROWS * 41) {
      uint8_t row = (uint8_t)((y - 34) / 41);
      uint8_t idx = (uint8_t)(wifiListScrollOffset + row);
      if (idx < savedWifiCount) {
        wifiListSelectedIdx = (int8_t)idx;
        wifiListView = WIFILIST_VIEW_DIALOG;
        renderCurrentScreen();
      }
      return;
    }
  }
  else if (wifiListView == WIFILIST_VIEW_DIALOG) {
    // OK button (left) -> return to saved networks list
    if (x >= 6 && x <= 76 && y >= 172 && y <= 228) {
      wifiListView = WIFILIST_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // Connect button (center) -> connect to selected network using saved password
    if (x >= 78 && x <= 162 && y >= 172 && y <= 228) {
      startWifiListConnectAttempt();
      renderCurrentScreen();
      return;
    }
    // Delete button (right) -> remove network from list and Flash, then return to list
    if (x >= 164 && x <= 234 && y >= 172 && y <= 228) {
      if (wifiListSelectedIdx >= 0 && wifiListSelectedIdx < savedWifiCount) {
        deleteSavedWifiCredential((uint8_t)wifiListSelectedIdx);
      }
      wifiListSelectedIdx = -1;
      wifiListView = WIFILIST_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
  }
  else if (wifiListView == WIFILIST_VIEW_RESULT) {
    // OK button after connection result -> return to main menu
    if (x >= 55 && x <= 185 && y >= 170 && y <= 230) {
      wifiListView = WIFILIST_VIEW_LIST;
      wifiListSelectedIdx = -1;
      currentScreen = SCREEN_MAIN_MENU;
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_WIFI_LIST_H
