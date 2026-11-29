#ifndef APP_WIFI_AP_H
#define APP_WIFI_AP_H

// ============================================================================
// WI-FI ACCESS POINT MODULE (SCREEN_WIFI_AP)
// Standalone ESP32 SoftAP controller with Flash persistence (SSID, password,
// Wi-Fi channel 1..13), Wi-Fi connect-style 4-page on-screen keyboard,
// station activity tracking, and Light Sleep guard while clients are connected.
// ============================================================================

#define WIFI_AP_DEFAULT_SSID       "TWatch-S3-AP"
#define WIFI_AP_DEFAULT_PASS       "12345678"
#define WIFI_AP_DEFAULT_CHANNEL    6
#define WIFI_AP_MIN_CHANNEL        1
#define WIFI_AP_MAX_CHANNEL        13
#define WIFI_AP_MAX_CLIENTS        4
#define WIFI_AP_MIN_PASS_LEN       8
#define WIFI_AP_MAX_SSID_LEN       32
#define WIFI_AP_MAX_PASS_LEN       63
#define WIFI_AP_POLL_INTERVAL_MS   500UL

enum WifiApView : uint8_t {
  WIFI_AP_VIEW_MAIN    = 0,
  WIFI_AP_VIEW_KB_NAME = 1,
  WIFI_AP_VIEW_KB_PASS = 2
};

// Persistent Wi-Fi AP parameters (stored in NVS "watch_cfg")
char     wifiApSsid[WIFI_AP_MAX_SSID_LEN + 1] = WIFI_AP_DEFAULT_SSID;
char     wifiApPass[WIFI_AP_MAX_PASS_LEN + 1] = WIFI_AP_DEFAULT_PASS;
uint8_t  wifiApChannel                        = WIFI_AP_DEFAULT_CHANNEL;

// Runtime Wi-Fi AP state
WifiApView wifiApView              = WIFI_AP_VIEW_MAIN;
bool       wifiApActive            = false;
uint8_t    wifiApClientCount       = 0;
uint32_t   wifiApLastPollMs        = 0;
uint32_t   wifiApLastActivityMs    = 0;
char       wifiApIpStr[20]         = "192.168.4.1";
char       wifiApStatusMsg[36]     = "Ready";

// On-screen keyboard edit buffer (identical 4-page layout to Wi-Fi connect)
char       wifiApKbBuf[WIFI_AP_MAX_PASS_LEN + 1] = "";
uint8_t    wifiApKbPage            = 0;
bool       wifiApKbShift           = false;
char       wifiApKbHint[32]        = "";

// Load Wi-Fi AP SSID, password, and channel from NVS Flash
void loadWifiApSettingsFromPrefs() {
  String s = settingsPrefs.getString("ap_ssid", WIFI_AP_DEFAULT_SSID);
  if (s.length() == 0 || s.length() > WIFI_AP_MAX_SSID_LEN) {
    strncpy(wifiApSsid, WIFI_AP_DEFAULT_SSID, WIFI_AP_MAX_SSID_LEN);
  } else {
    strncpy(wifiApSsid, s.c_str(), WIFI_AP_MAX_SSID_LEN);
  }
  wifiApSsid[WIFI_AP_MAX_SSID_LEN] = '\0';

  String p = settingsPrefs.getString("ap_pass", WIFI_AP_DEFAULT_PASS);
  if (p.length() > WIFI_AP_MAX_PASS_LEN || (p.length() > 0 && p.length() < WIFI_AP_MIN_PASS_LEN)) {
    strncpy(wifiApPass, WIFI_AP_DEFAULT_PASS, WIFI_AP_MAX_PASS_LEN);
  } else {
    strncpy(wifiApPass, p.c_str(), WIFI_AP_MAX_PASS_LEN);
  }
  wifiApPass[WIFI_AP_MAX_PASS_LEN] = '\0';

  uint8_t ch = settingsPrefs.getUChar("ap_ch", WIFI_AP_DEFAULT_CHANNEL);
  if (ch < WIFI_AP_MIN_CHANNEL || ch > WIFI_AP_MAX_CHANNEL) {
    ch = WIFI_AP_DEFAULT_CHANNEL;
  }
  wifiApChannel = ch;
}

// Persist Wi-Fi AP SSID, password, and channel to NVS Flash
void saveWifiApSettingsToFlash() {
  if (wifiApChannel < WIFI_AP_MIN_CHANNEL || wifiApChannel > WIFI_AP_MAX_CHANNEL) {
    wifiApChannel = WIFI_AP_DEFAULT_CHANNEL;
  }
  if (wifiApSsid[0] == '\0') {
    strncpy(wifiApSsid, WIFI_AP_DEFAULT_SSID, WIFI_AP_MAX_SSID_LEN);
    wifiApSsid[WIFI_AP_MAX_SSID_LEN] = '\0';
  }
  if (!settingsPrefs.begin("watch_cfg", false)) return;
  settingsPrefs.putString("ap_ssid", wifiApSsid);
  settingsPrefs.putString("ap_pass", wifiApPass);
  settingsPrefs.putUChar("ap_ch", wifiApChannel);
  settingsPrefs.end();
}

// Query live ESP32 SoftAP station count and refresh activity timestamp when clients are connected
uint8_t pollWifiApClientsNow() {
  if (!wifiApActive) {
    wifiApClientCount = 0;
    return 0;
  }
  uint8_t cnt = (uint8_t)WiFi.softAPgetStationNum();
  wifi_sta_list_t staList;
  memset(&staList, 0, sizeof(staList));
  if (esp_wifi_ap_get_sta_list(&staList) == ESP_OK) {
    if ((uint8_t)staList.num > cnt) {
      cnt = (uint8_t)staList.num;
    }
  }
  wifiApClientCount = cnt;
  if (cnt > 0) {
    uint32_t now = millis();
    wifiApLastActivityMs = now;
    lastTouchMs = now; // Prevent inactivity Light Sleep while any station is connected
  }
  return cnt;
}

// Returns true if Light Sleep is permitted (allowed ONLY when AP is stopped or 0 clients connected)
bool wifiApCanEnterLightSleep() {
  if (!wifiApActive) return true;
  return (pollWifiApClientsNow() == 0);
}

// Stop ESP32 SoftAP cleanly and release Wi-Fi AP interface
void stopWifiAp() {
  if (wifiApActive) {
    WiFi.softAPdisconnect(true);
    wifiApActive = false;
    wifiApClientCount = 0;
    snprintf(wifiApStatusMsg, sizeof(wifiApStatusMsg), "Stopped");
    if (settingWifiEnabled) {
      WiFi.mode(WIFI_STA);
    } else {
      WiFi.mode(WIFI_OFF);
    }
  } else {
    wifiApClientCount = 0;
  }
}

// Start (or restart) ESP32 SoftAP with saved SSID, password, and Wi-Fi channel
bool startWifiAp() {
  stopTouchVibrationNow();
  if (!settingWifiEnabled) {
    wifiApActive = false;
    wifiApClientCount = 0;
    snprintf(wifiApStatusMsg, sizeof(wifiApStatusMsg), "Wi-Fi disabled in Settings");
    return false;
  }

  releaseBleRadioForWifi();
  WiFi.disconnect(true, false);
  delay(20);
  WiFi.mode(WIFI_AP);
  delay(25);

  const char* passArg = (wifiApPass[0] != '\0') ? wifiApPass : NULL;
  bool ok = WiFi.softAP(wifiApSsid, passArg, (int)wifiApChannel, 0, WIFI_AP_MAX_CLIENTS);
  if (ok) {
    wifiApActive = true;
    wifiApClientCount = 0;
    wifiApLastPollMs = millis();
    wifiApLastActivityMs = wifiApLastPollMs;
    String ip = WiFi.softAPIP().toString();
    strncpy(wifiApIpStr, ip.c_str(), sizeof(wifiApIpStr) - 1);
    wifiApIpStr[sizeof(wifiApIpStr) - 1] = '\0';
    snprintf(wifiApStatusMsg, sizeof(wifiApStatusMsg), "Active (%s)",
             (wifiApPass[0] != '\0') ? "WPA2" : "Open");
  } else {
    wifiApActive = false;
    wifiApClientCount = 0;
    snprintf(wifiApStatusMsg, sizeof(wifiApStatusMsg), "SoftAP start failed");
  }
  return ok;
}

// Periodic AP client monitor called from loop()
void updateWifiAp() {
  if (!wifiApActive) return;
  uint32_t now = millis();
  if ((uint32_t)(now - wifiApLastPollMs) < WIFI_AP_POLL_INTERVAL_MS) return;
  wifiApLastPollMs = now;

  uint8_t prevCount = wifiApClientCount;
  uint8_t newCount  = pollWifiApClientsNow();
  if (newCount != prevCount && currentScreen == SCREEN_WIFI_AP && blState != BL_STATE_OFF) {
    renderCurrentScreen();
  }
}

// Top-right keyboard page badge (1/4 .. 4/4) matching Wi-Fi connect style
void drawWifiApKbPageBadge() {
  uint16_t borderCol = (wifiApKbPage == 0) ? COLOR_ACCENT : ((wifiApKbPage == 3) ? COLOR_GREEN : COLOR_WARN);
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);

  char pageBuf[6];
  snprintf(pageBuf, sizeof(pageBuf), "%u/4", (unsigned)(wifiApKbPage + 1));
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(borderCol, COLOR_HEX_FILL);
  canvas.drawString(pageBuf, 220, 14);
}

// Draw 4-page on-screen keyboard for AP name / password (identical layout to Wi-Fi connect)
void drawWifiApKeyboardView() {
  drawWifiApKbPageBadge();

  // Header + text entry box (y = 31..65)
  canvas.fillRoundRect(6, 31, 228, 34, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 34, 5, COLOR_HEX_BORDER);

  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  if (wifiApKbHint[0] != '\0') {
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString(wifiApKbHint, 11, 34);
  } else {
    canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
    canvas.drawString((wifiApView == WIFI_AP_VIEW_KB_NAME) ? "AP Name (SSID)" : "AP Password (0 or 8+)", 11, 34);
  }

  size_t bufLen = strlen(wifiApKbBuf);
  const char* dispTxt = (bufLen > 22) ? (wifiApKbBuf + (bufLen - 22)) : wifiApKbBuf;
  canvas.setTextDatum(bottom_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  if (bufLen > 0) {
    canvas.drawString(dispTxt, 11, 63);
  } else {
    canvas.drawString((wifiApView == WIFI_AP_VIEW_KB_NAME) ? "Enter SSID..." : "Open (empty) / Pass...", 11, 63);
  }

  // On-screen keyboard (3 character rows + bottom Shift / <- / Enter row)
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);

  if (wifiApKbPage == 0 || wifiApKbPage == 3) {
    const char* keys = (wifiApKbPage == 0)
                         ? (wifiApKbShift ? WIFI_KB_P0_HI : WIFI_KB_P0_LO)
                         : (wifiApKbShift ? WIFI_KB_P3_HI : WIFI_KB_P3_LO);
    for (uint8_t i = 0; i < 12; i++) {
      int16_t bx = (int16_t)(6 + (i % 4) * 57);
      int16_t by = (int16_t)(69 + (i / 4) * 42);
      canvas.fillRoundRect(bx, by, 54, 38, 5, COLOR_HEX_FILL);
      canvas.drawRoundRect(bx, by, 54, 38, 5, COLOR_HEX_BORDER);
      char chBuf[2] = {keys[i], '\0'};
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(chBuf, bx + 27, by + 19);
    }
  } else if (wifiApKbPage == 1) {
    const char* keys = wifiApKbShift ? WIFI_KB_P1_HI : WIFI_KB_P1_LO;
    for (uint8_t i = 0; i < 8; i++) {
      int16_t bx = (int16_t)(6 + (i % 4) * 57);
      int16_t by = (int16_t)(69 + (i / 4) * 42);
      canvas.fillRoundRect(bx, by, 54, 38, 5, COLOR_HEX_FILL);
      canvas.drawRoundRect(bx, by, 54, 38, 5, COLOR_HEX_BORDER);
      char chBuf[2] = {keys[i], '\0'};
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(chBuf, bx + 27, by + 19);
    }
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
    const char* keys = wifiApKbShift ? WIFI_KB_P2_HI : WIFI_KB_P2_LO;
    for (uint8_t i = 0; i < 8; i++) {
      int16_t bx = (int16_t)(6 + (i % 4) * 57);
      int16_t by = (int16_t)(69 + (i / 4) * 42);
      canvas.fillRoundRect(bx, by, 54, 38, 5, COLOR_HEX_FILL);
      canvas.drawRoundRect(bx, by, 54, 38, 5, COLOR_HEX_BORDER);
      char chBuf[2] = {keys[i], '\0'};
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(chBuf, bx + 27, by + 19);
    }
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
  uint16_t shiftFill = wifiApKbShift ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
  uint16_t shiftBord = wifiApKbShift ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(6, 195, 54, 38, 5, shiftFill);
  canvas.drawRoundRect(6, 195, 54, 38, 5, shiftBord);
  canvas.setTextColor(wifiApKbShift ? COLOR_WARN : COLOR_TEXT, shiftFill);
  canvas.drawString(wifiApKbShift ? "ABC" : "abc", 33, 214);

  canvas.fillRoundRect(63, 195, 54, 38, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(63, 195, 54, 38, 5, COLOR_RED);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString("<-", 90, 214);

  canvas.fillRoundRect(120, 195, 114, 38, 5, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(120, 195, 114, 38, 5, COLOR_GREEN);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
  canvas.drawString("Enter", 177, 214);
}

// Draw Wi-Fi AP main screen (SCREEN_WIFI_AP)
void drawWifiApScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (wifiApView == WIFI_AP_VIEW_KB_NAME || wifiApView == WIFI_AP_VIEW_KB_PASS) {
    drawWifiApKeyboardView();
    return;
  }

  // Top-right connected client badge (STA:N)
  char staBadge[10];
  snprintf(staBadge, sizeof(staBadge), "S:%u", (unsigned)wifiApClientCount);
  uint16_t badgeCol = wifiApActive ? ((wifiApClientCount > 0) ? COLOR_GREEN : COLOR_ACCENT) : COLOR_SUBTEXT;
  drawTopRightModeBadge(staBadge, badgeCol);

  // Status & credentials summary card (y = 32..94)
  uint16_t cardBorder = wifiApActive ? COLOR_GREEN : COLOR_HEX_BORDER;
  canvas.fillRoundRect(8, 32, 224, 62, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 32, 224, 62, 7, cardBorder);

  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(wifiApActive ? COLOR_GREEN : COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(wifiApActive ? "AP: RUNNING" : "AP: STOPPED", 14, 36);

  canvas.setTextDatum(top_right);
  canvas.setFont(&fonts::Font0);
  if (wifiApActive && wifiApClientCount > 0) {
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("SLEEP:HOLD", 226, 40);
  } else {
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("SLEEP:OK", 226, 40);
  }

  char nameLine[28];
  snprintf(nameLine, sizeof(nameLine), "SSID: %.18s", wifiApSsid);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(nameLine, 14, 58);

  char passLine[28];
  if (wifiApPass[0] == '\0') {
    snprintf(passLine, sizeof(passLine), "PASS: <Open>");
  } else {
    snprintf(passLine, sizeof(passLine), "PASS: %.16s", wifiApPass);
  }
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(passLine, 14, 71);

  char infoLine[34];
  if (wifiApActive) {
    snprintf(infoLine, sizeof(infoLine), "IP:%s  STA:%u", wifiApIpStr, (unsigned)wifiApClientCount);
  } else {
    snprintf(infoLine, sizeof(infoLine), "%s", wifiApStatusMsg);
  }
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(infoLine, 14, 83);

  // Channel selector row (y = 100..132): [-]  Channel: CH 06  [+]
  canvas.fillRoundRect(8, 100, 44, 32, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 100, 44, 32, 6, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("-", 30, 116);

  canvas.fillRoundRect(56, 100, 128, 32, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(56, 100, 128, 32, 6, COLOR_HEX_BORDER);
  char chBuf[18];
  snprintf(chBuf, sizeof(chBuf), "CH %02u (2.4G)", (unsigned)wifiApChannel);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(chBuf, 120, 116);

  canvas.fillRoundRect(188, 100, 44, 32, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(188, 100, 44, 32, 6, COLOR_ACCENT);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("+", 210, 116);

  // Set name / Set password buttons (y = 138..178)
  canvas.fillRoundRect(8, 138, 108, 40, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 138, 108, 40, 7, COLOR_ACCENT);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("Set name", 62, 158);

  canvas.fillRoundRect(124, 138, 108, 40, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(124, 138, 108, 40, 7, COLOR_WARN);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("Set pass", 178, 158);

  // Start / Stop buttons (y = 186..232)
  uint16_t startBg = wifiApActive ? COLOR_HEX_FILL : COLOR_HEX_ACTIVE;
  uint16_t startBd = wifiApActive ? COLOR_HEX_BORDER : COLOR_GREEN;
  canvas.fillRoundRect(8, 186, 108, 46, 8, startBg);
  canvas.drawRoundRect(8, 186, 108, 46, 8, startBd);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(wifiApActive ? COLOR_SUBTEXT : COLOR_GREEN, startBg);
  canvas.drawString("Start", 62, 209);

  uint16_t stopBg = wifiApActive ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
  uint16_t stopBd = wifiApActive ? COLOR_RED : COLOR_HEX_BORDER;
  canvas.fillRoundRect(124, 186, 108, 46, 8, stopBg);
  canvas.drawRoundRect(124, 186, 108, 46, 8, stopBd);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(wifiApActive ? COLOR_RED : COLOR_SUBTEXT, stopBg);
  canvas.drawString("Stop", 178, 209);
}

// Handle touch tap on SCREEN_WIFI_AP
void handleWifiApScreenTap(int16_t x, int16_t y) {
  // Top-left X button -> stop AP and return to main menu (requirement 2.6)
  if (x <= 44 && y <= 34) {
    stopWifiAp();
    wifiApView = WIFI_AP_VIEW_MAIN;
    wifiApKbHint[0] = '\0';
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Keyboard editing view (SSID or Password)
  if (wifiApView == WIFI_AP_VIEW_KB_NAME || wifiApView == WIFI_AP_VIEW_KB_PASS) {
    // Top-right button -> cycle 4 keyboard pages
    if (x >= 196 && y <= 34) {
      wifiApKbPage = (uint8_t)((wifiApKbPage + 1) % 4);
      renderCurrentScreen();
      return;
    }

    // Bottom row (Shift / <- / Enter)
    if (y >= 194 && y <= 236) {
      if (x >= 6 && x <= 60) {
        wifiApKbShift = !wifiApKbShift;
        renderCurrentScreen();
        return;
      }
      if (x >= 62 && x <= 117) {
        size_t len = strlen(wifiApKbBuf);
        if (len > 0) {
          wifiApKbBuf[len - 1] = '\0';
          wifiApKbHint[0] = '\0';
          renderCurrentScreen();
        }
        return;
      }
      if (x >= 120 && x <= 234) {
        size_t len = strlen(wifiApKbBuf);
        if (wifiApView == WIFI_AP_VIEW_KB_NAME) {
          if (len == 0) {
            snprintf(wifiApKbHint, sizeof(wifiApKbHint), "SSID cannot be empty");
            renderCurrentScreen();
            return;
          }
          strncpy(wifiApSsid, wifiApKbBuf, WIFI_AP_MAX_SSID_LEN);
          wifiApSsid[WIFI_AP_MAX_SSID_LEN] = '\0';
        } else {
          if (len > 0 && len < WIFI_AP_MIN_PASS_LEN) {
            snprintf(wifiApKbHint, sizeof(wifiApKbHint), "Min 8 chars or empty");
            renderCurrentScreen();
            return;
          }
          strncpy(wifiApPass, wifiApKbBuf, WIFI_AP_MAX_PASS_LEN);
          wifiApPass[WIFI_AP_MAX_PASS_LEN] = '\0';
        }
        saveWifiApSettingsToFlash();
        wifiApKbHint[0] = '\0';
        wifiApView = WIFI_AP_VIEW_MAIN;
        if (wifiApActive) {
          startWifiAp(); // Apply new SSID/password live to SoftAP
        }
        renderCurrentScreen();
        return;
      }
    }

    // 3 character rows (y = 69..192)
    if (y >= 68 && y < 194) {
      int8_t row = constrain((int8_t)((y - 69) / 42), (int8_t)0, (int8_t)2);
      char ch = 0;
      if (wifiApKbPage == 0 || wifiApKbPage == 3) {
        int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
        const char* keys = (wifiApKbPage == 0)
                             ? (wifiApKbShift ? WIFI_KB_P0_HI : WIFI_KB_P0_LO)
                             : (wifiApKbShift ? WIFI_KB_P3_HI : WIFI_KB_P3_LO);
        ch = keys[row * 4 + col];
      } else if (wifiApKbPage == 1) {
        const char* keys = wifiApKbShift ? WIFI_KB_P1_HI : WIFI_KB_P1_LO;
        if (row < 2) {
          int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
          ch = keys[row * 4 + col];
        } else {
          int8_t col = constrain((int8_t)((x - 6) / 77), (int8_t)0, (int8_t)2);
          ch = keys[8 + col];
        }
      } else {
        const char* keys = wifiApKbShift ? WIFI_KB_P2_HI : WIFI_KB_P2_LO;
        if (row < 2) {
          int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
          ch = keys[row * 4 + col];
        } else {
          int8_t col = (x < 120) ? 0 : 1;
          ch = keys[8 + col];
        }
      }

      if (ch != 0) {
        size_t maxLen = (wifiApView == WIFI_AP_VIEW_KB_NAME) ? WIFI_AP_MAX_SSID_LEN : WIFI_AP_MAX_PASS_LEN;
        size_t len = strlen(wifiApKbBuf);
        if (len < maxLen) {
          wifiApKbBuf[len] = ch;
          wifiApKbBuf[len + 1] = '\0';
          wifiApKbHint[0] = '\0';
          renderCurrentScreen();
        }
      }
      return;
    }
    return;
  }

  // Main Wi-Fi AP screen controls
  // Channel - / + buttons (y = 98..134)
  if (y >= 98 && y <= 134) {
    bool changed = false;
    if (x >= 4 && x <= 54) {
      wifiApChannel = (wifiApChannel <= WIFI_AP_MIN_CHANNEL) ? WIFI_AP_MAX_CHANNEL : (uint8_t)(wifiApChannel - 1);
      changed = true;
    } else if (x >= 184 && x <= 236) {
      wifiApChannel = (wifiApChannel >= WIFI_AP_MAX_CHANNEL) ? WIFI_AP_MIN_CHANNEL : (uint8_t)(wifiApChannel + 1);
      changed = true;
    }
    if (changed) {
      saveWifiApSettingsToFlash();
      if (wifiApActive) {
        startWifiAp();
      }
      renderCurrentScreen();
      return;
    }
  }

  // Set name / Set password buttons (y = 136..180)
  if (y >= 136 && y <= 180) {
    if (x >= 6 && x <= 118) {
      strncpy(wifiApKbBuf, wifiApSsid, WIFI_AP_MAX_SSID_LEN);
      wifiApKbBuf[WIFI_AP_MAX_SSID_LEN] = '\0';
      wifiApKbPage = 0;
      wifiApKbShift = false;
      wifiApKbHint[0] = '\0';
      wifiApView = WIFI_AP_VIEW_KB_NAME;
      renderCurrentScreen();
      return;
    }
    if (x >= 122 && x <= 234) {
      strncpy(wifiApKbBuf, wifiApPass, WIFI_AP_MAX_PASS_LEN);
      wifiApKbBuf[WIFI_AP_MAX_PASS_LEN] = '\0';
      wifiApKbPage = 0;
      wifiApKbShift = false;
      wifiApKbHint[0] = '\0';
      wifiApView = WIFI_AP_VIEW_KB_PASS;
      renderCurrentScreen();
      return;
    }
  }

  // Start / Stop buttons (y = 184..236)
  if (y >= 184 && y <= 236) {
    if (x >= 6 && x <= 118) {
      startWifiAp();
      renderCurrentScreen();
      return;
    }
    if (x >= 122 && x <= 234) {
      stopWifiAp();
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_WIFI_AP_H
