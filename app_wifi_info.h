#ifndef APP_WIFI_INFO_H
#define APP_WIFI_INFO_H

// ============================================================================
// WI-FI INFO MODULE (14 AP PARAMETERS, INTERNET PROBE, RENDER & TOUCH HANDLER)
// ============================================================================

// Human-readable 802.11 authentication mode name
const char* getWifiAuthModeStr(wifi_auth_mode_t mode) {
  switch (mode) {
    case WIFI_AUTH_OPEN:            return "OPEN";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA-PSK";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2-PSK";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2-PSK";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-EAP";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3-SAE";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3";
    case WIFI_AUTH_WAPI_PSK:        return "WAPI-PSK";
    default:                        return "UNKNOWN";
  }
}

// Human-readable cipher name (unicast/group cipher)
const char* getWifiCipherStr(wifi_cipher_type_t cipher) {
  switch (cipher) {
    case WIFI_CIPHER_TYPE_NONE:        return "NONE";
    case WIFI_CIPHER_TYPE_WEP40:       return "WEP40";
    case WIFI_CIPHER_TYPE_WEP104:      return "WEP104";
    case WIFI_CIPHER_TYPE_TKIP:        return "TKIP";
    case WIFI_CIPHER_TYPE_CCMP:        return "AES-CCMP";
    case WIFI_CIPHER_TYPE_TKIP_CCMP:   return "TKIP+CCMP";
    case WIFI_CIPHER_TYPE_AES_CMAC128: return "AES-CMAC128";
    case WIFI_CIPHER_TYPE_SMS4:        return "SMS4";
    default:                           return "UNKNOWN";
  }
}

// Quick internet reachability check via short TCP connect to public DNS (1.1.1.1 / 8.8.8.8)
bool probeInternetReachable() {
  WiFiClient probeClient;
  if (probeClient.connect(IPAddress(1, 1, 1, 1), 53, 800)) {
    probeClient.stop();
    return true;
  }
  if (probeClient.connect(IPAddress(8, 8, 8, 8), 53, 800)) {
    probeClient.stop();
    return true;
  }
  return false;
}

// Populate all 14 parameters of the currently connected Wi-Fi access point
void refreshWifiInfoData() {
  wifiInfoConnected = (WiFi.status() == WL_CONNECTED);
  if (!wifiInfoConnected) {
    wifiInfoInternetOk = false;
    return;
  }

  wifi_ap_record_t apInfo;
  memset(&apInfo, 0, sizeof(apInfo));
  bool hasApInfo = (esp_wifi_sta_get_ap_info(&apInfo) == ESP_OK);

  String ssidStr = WiFi.SSID();
  if (ssidStr.length() == 0 && hasApInfo) {
    ssidStr = String((const char*)apInfo.ssid);
  }

  // 1. SSID
  strncpy(wifiInfoRows[0].label, "SSID", sizeof(wifiInfoRows[0].label) - 1);
  wifiInfoRows[0].label[sizeof(wifiInfoRows[0].label) - 1] = '\0';
  strncpy(wifiInfoRows[0].value, ssidStr.length() > 0 ? ssidStr.c_str() : "<hidden>", sizeof(wifiInfoRows[0].value) - 1);
  wifiInfoRows[0].value[sizeof(wifiInfoRows[0].value) - 1] = '\0';

  // 2. Saved password
  strncpy(wifiInfoRows[1].label, "SAVED PASSWORD", sizeof(wifiInfoRows[1].label) - 1);
  wifiInfoRows[1].label[sizeof(wifiInfoRows[1].label) - 1] = '\0';
  bool foundSaved = false;
  for (uint8_t i = 0; i < savedWifiCount; i++) {
    if (strcmp(savedWifiList[i].ssid, ssidStr.c_str()) == 0) {
      foundSaved = true;
      if (savedWifiList[i].pass[0] == '\0') {
        strncpy(wifiInfoRows[1].value, "<open network>", sizeof(wifiInfoRows[1].value) - 1);
      } else {
        strncpy(wifiInfoRows[1].value, savedWifiList[i].pass, sizeof(wifiInfoRows[1].value) - 1);
      }
      wifiInfoRows[1].value[sizeof(wifiInfoRows[1].value) - 1] = '\0';
      break;
    }
  }
  if (!foundSaved) {
    String pskStr = WiFi.psk();
    if (pskStr.length() > 0) {
      strncpy(wifiInfoRows[1].value, pskStr.c_str(), sizeof(wifiInfoRows[1].value) - 1);
    } else if (hasApInfo && apInfo.authmode == WIFI_AUTH_OPEN) {
      strncpy(wifiInfoRows[1].value, "<open network>", sizeof(wifiInfoRows[1].value) - 1);
    } else {
      strncpy(wifiInfoRows[1].value, "<not saved>", sizeof(wifiInfoRows[1].value) - 1);
    }
    wifiInfoRows[1].value[sizeof(wifiInfoRows[1].value) - 1] = '\0';
  }

  // 3. Internet reachable
  wifiInfoInternetOk = probeInternetReachable();
  strncpy(wifiInfoRows[2].label, "INTERNET", sizeof(wifiInfoRows[2].label) - 1);
  wifiInfoRows[2].label[sizeof(wifiInfoRows[2].label) - 1] = '\0';
  strncpy(wifiInfoRows[2].value, wifiInfoInternetOk ? "Reachable (Online)" : "Unreachable (Offline)", sizeof(wifiInfoRows[2].value) - 1);
  wifiInfoRows[2].value[sizeof(wifiInfoRows[2].value) - 1] = '\0';

  // 4. Supported PHY modes
  strncpy(wifiInfoRows[3].label, "PHY MODES", sizeof(wifiInfoRows[3].label) - 1);
  wifiInfoRows[3].label[sizeof(wifiInfoRows[3].label) - 1] = '\0';
  if (hasApInfo) {
    char phyBuf[32] = "802.11 ";
    bool firstMode = true;
    if (apInfo.phy_11b) { strcat(phyBuf, firstMode ? "b" : "/b"); firstMode = false; }
    if (apInfo.phy_11g) { strcat(phyBuf, firstMode ? "g" : "/g"); firstMode = false; }
    if (apInfo.phy_11n) { strcat(phyBuf, firstMode ? "n" : "/n"); firstMode = false; }
    if (apInfo.phy_lr)  { strcat(phyBuf, firstMode ? "LR" : "/LR"); firstMode = false; }
    if (firstMode) { strcpy(phyBuf, "Unknown"); }
    strncpy(wifiInfoRows[3].value, phyBuf, sizeof(wifiInfoRows[3].value) - 1);
  } else {
    strncpy(wifiInfoRows[3].value, "Unknown", sizeof(wifiInfoRows[3].value) - 1);
  }
  wifiInfoRows[3].value[sizeof(wifiInfoRows[3].value) - 1] = '\0';

  // 5. Signal strength (RSSI)
  int32_t rssi = hasApInfo ? (int32_t)apInfo.rssi : WiFi.RSSI();
  int32_t qual = 2 * (rssi + 100);
  if (qual < 0) qual = 0;
  if (qual > 100) qual = 100;
  strncpy(wifiInfoRows[4].label, "SIGNAL STRENGTH", sizeof(wifiInfoRows[4].label) - 1);
  wifiInfoRows[4].label[sizeof(wifiInfoRows[4].label) - 1] = '\0';
  snprintf(wifiInfoRows[4].value, sizeof(wifiInfoRows[4].value), "%ld dBm (%ld%%)", (long)rssi, (long)qual);

  // 6. Gateway IP
  strncpy(wifiInfoRows[5].label, "GATEWAY IP", sizeof(wifiInfoRows[5].label) - 1);
  wifiInfoRows[5].label[sizeof(wifiInfoRows[5].label) - 1] = '\0';
  String gwStr = WiFi.gatewayIP().toString();
  strncpy(wifiInfoRows[5].value, gwStr.c_str(), sizeof(wifiInfoRows[5].value) - 1);
  wifiInfoRows[5].value[sizeof(wifiInfoRows[5].value) - 1] = '\0';

  // 7. Local IP
  strncpy(wifiInfoRows[6].label, "LOCAL IP", sizeof(wifiInfoRows[6].label) - 1);
  wifiInfoRows[6].label[sizeof(wifiInfoRows[6].label) - 1] = '\0';
  String ipStr = WiFi.localIP().toString();
  strncpy(wifiInfoRows[6].value, ipStr.c_str(), sizeof(wifiInfoRows[6].value) - 1);
  wifiInfoRows[6].value[sizeof(wifiInfoRows[6].value) - 1] = '\0';

  // 8. Channel & channel width
  strncpy(wifiInfoRows[7].label, "CHANNEL / WIDTH", sizeof(wifiInfoRows[7].label) - 1);
  wifiInfoRows[7].label[sizeof(wifiInfoRows[7].label) - 1] = '\0';
  if (hasApInfo) {
    const char* bwStr = "20 MHz";
    if (apInfo.second == WIFI_SECOND_CHAN_ABOVE) bwStr = "40 MHz (+)";
    else if (apInfo.second == WIFI_SECOND_CHAN_BELOW) bwStr = "40 MHz (-)";
    snprintf(wifiInfoRows[7].value, sizeof(wifiInfoRows[7].value), "Ch %u (%s)", (unsigned)apInfo.primary, bwStr);
  } else {
    snprintf(wifiInfoRows[7].value, sizeof(wifiInfoRows[7].value), "Ch %ld (20 MHz)", (long)WiFi.channel());
  }

  // 9. BSSID
  uint8_t bssid[6] = {0};
  if (hasApInfo) {
    memcpy(bssid, apInfo.bssid, 6);
  } else {
    uint8_t* ptr = WiFi.BSSID();
    if (ptr != nullptr) memcpy(bssid, ptr, 6);
  }
  strncpy(wifiInfoRows[8].label, "BSSID", sizeof(wifiInfoRows[8].label) - 1);
  wifiInfoRows[8].label[sizeof(wifiInfoRows[8].label) - 1] = '\0';
  snprintf(wifiInfoRows[8].value, sizeof(wifiInfoRows[8].value), "%02X:%02X:%02X:%02X:%02X:%02X",
           bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);

  // 10. Manufacturer (OUI lookup from BSSID)
  strncpy(wifiInfoRows[9].label, "MANUFACTURER (OUI)", sizeof(wifiInfoRows[9].label) - 1);
  wifiInfoRows[9].label[sizeof(wifiInfoRows[9].label) - 1] = '\0';
  strncpy(wifiInfoRows[9].value, lookupOuiVendor(bssid), sizeof(wifiInfoRows[9].value) - 1);
  wifiInfoRows[9].value[sizeof(wifiInfoRows[9].value) - 1] = '\0';

  // 11. Auth mode
  strncpy(wifiInfoRows[10].label, "AUTH MODE", sizeof(wifiInfoRows[10].label) - 1);
  wifiInfoRows[10].label[sizeof(wifiInfoRows[10].label) - 1] = '\0';
  strncpy(wifiInfoRows[10].value, hasApInfo ? getWifiAuthModeStr(apInfo.authmode) : "UNKNOWN", sizeof(wifiInfoRows[10].value) - 1);
  wifiInfoRows[10].value[sizeof(wifiInfoRows[10].value) - 1] = '\0';

  // 12. WPS state
  strncpy(wifiInfoRows[11].label, "WPS STATE", sizeof(wifiInfoRows[11].label) - 1);
  wifiInfoRows[11].label[sizeof(wifiInfoRows[11].label) - 1] = '\0';
  strncpy(wifiInfoRows[11].value, (hasApInfo && apInfo.wps) ? "Supported / Enabled" : "Disabled / None", sizeof(wifiInfoRows[11].value) - 1);
  wifiInfoRows[11].value[sizeof(wifiInfoRows[11].value) - 1] = '\0';

  // 13. Unicast cipher
  strncpy(wifiInfoRows[12].label, "UNICAST CIPHER", sizeof(wifiInfoRows[12].label) - 1);
  wifiInfoRows[12].label[sizeof(wifiInfoRows[12].label) - 1] = '\0';
  strncpy(wifiInfoRows[12].value, hasApInfo ? getWifiCipherStr(apInfo.pairwise_cipher) : "UNKNOWN", sizeof(wifiInfoRows[12].value) - 1);
  wifiInfoRows[12].value[sizeof(wifiInfoRows[12].value) - 1] = '\0';

  // 14. Group cipher
  strncpy(wifiInfoRows[13].label, "GROUP CIPHER", sizeof(wifiInfoRows[13].label) - 1);
  wifiInfoRows[13].label[sizeof(wifiInfoRows[13].label) - 1] = '\0';
  strncpy(wifiInfoRows[13].value, hasApInfo ? getWifiCipherStr(apInfo.group_cipher) : "UNKNOWN", sizeof(wifiInfoRows[13].value) - 1);
  wifiInfoRows[13].value[sizeof(wifiInfoRows[13].value) - 1] = '\0';
}

// Draw Wi-Fi info screen (14 parameters of current access point with vertical scroll)
void drawWifiInfoScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (!wifiInfoConnected) {
    canvas.fillRoundRect(14, 62, 212, 116, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(14, 62, 212, 116, 8, COLOR_HEX_BORDER);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("Wi-Fi not connected", 120, 102);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("Connect via Wi-Fi connect", 120, 132);
    canvas.drawString("or Wi-Fi list first", 120, 148);
    return;
  }

  // Scroll buttons with triangles on top-right and bottom-right
  uint8_t maxOffset = (WIFI_INFO_ROW_COUNT > WIFI_INFO_VISIBLE_ROWS)
                        ? (uint8_t)(WIFI_INFO_ROW_COUNT - WIFI_INFO_VISIBLE_ROWS)
                        : 0;
  if (wifiInfoScrollOffset > maxOffset) wifiInfoScrollOffset = maxOffset;

  bool canUp   = (wifiInfoScrollOffset > 0);
  bool canDown = (wifiInfoScrollOffset < maxOffset);

  canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

  char posBuf[12];
  snprintf(posBuf, sizeof(posBuf), "%u/%u", (unsigned)(wifiInfoScrollOffset + 1), (unsigned)WIFI_INFO_ROW_COUNT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(posBuf, 217, 136);

  for (uint8_t r = 0; r < WIFI_INFO_VISIBLE_ROWS; r++) {
    uint8_t idx = (uint8_t)(wifiInfoScrollOffset + r);
    if (idx >= WIFI_INFO_ROW_COUNT) break;

    int16_t ry = (int16_t)(34 + r * 41);
    canvas.fillRoundRect(6, ry, 188, 37, 6, COLOR_TOPBAR);
    canvas.drawRoundRect(6, ry, 188, 37, 6, COLOR_HEX_BORDER);

    // Parameter label on top
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString(wifiInfoRows[idx].label, 12, ry + 4);

    // Parameter value below
    uint16_t valCol = COLOR_TEXT;
    if (idx == 0) valCol = COLOR_ACCENT;
    else if (idx == 2) valCol = wifiInfoInternetOk ? COLOR_GREEN : COLOR_RED;
    else if (idx == 4) valCol = COLOR_GREEN;
    else if (idx == 10 || idx == 12 || idx == 13) valCol = COLOR_WARN;

    char shortVal[30];
    size_t vlen = strlen(wifiInfoRows[idx].value);
    if (vlen <= 20) {
      strncpy(shortVal, wifiInfoRows[idx].value, 20);
      shortVal[20] = '\0';
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(valCol, COLOR_TOPBAR);
      canvas.drawString(shortVal, 12, ry + 16);
    } else {
      strncpy(shortVal, wifiInfoRows[idx].value, 29);
      shortVal[29] = '\0';
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(valCol, COLOR_TOPBAR);
      canvas.drawString(shortVal, 12, ry + 20);
    }
  }
}

// Handle touch events on Wi-Fi info screen
void handleWifiInfoScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (!wifiInfoConnected) return;

  uint8_t maxOffset = (WIFI_INFO_ROW_COUNT > WIFI_INFO_VISIBLE_ROWS)
                        ? (uint8_t)(WIFI_INFO_ROW_COUNT - WIFI_INFO_VISIBLE_ROWS)
                        : 0;
  // Scroll UP button on top-right
  if (x >= 196 && x <= 239 && y >= 32 && y <= 100) {
    if (wifiInfoScrollOffset > 0) {
      wifiInfoScrollOffset--;
      renderCurrentScreen();
    }
    return;
  }
  // Scroll DOWN button on bottom-right
  if (x >= 196 && x <= 239 && y >= 174 && y <= 239) {
    if (wifiInfoScrollOffset < maxOffset) {
      wifiInfoScrollOffset++;
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_WIFI_INFO_H
