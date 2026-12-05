#ifndef APP_SYSTEM_INFO_H
#define APP_SYSTEM_INFO_H

// ============================================================================
// SYSTEM INFO MODULE (DEVICE, FIRMWARE, ESP32, SENSORS, AXP2101, GPS UBX)
// ============================================================================

// Populate a single System info list row
static void setSysInfoRow(uint8_t idx, const char* label, const char* value, uint16_t color) {
  if (idx >= SYS_INFO_ROW_COUNT) return;
  strncpy(sysInfoRows[idx].label, label, sizeof(sysInfoRows[idx].label) - 1);
  sysInfoRows[idx].label[sizeof(sysInfoRows[idx].label) - 1] = '\0';
  strncpy(sysInfoRows[idx].value, value, sizeof(sysInfoRows[idx].value) - 1);
  sysInfoRows[idx].value[sizeof(sysInfoRows[idx].value) - 1] = '\0';
  sysInfoRows[idx].color = color;
}

// Format u-blox UBX-MON-RF antenna status / power / jamming state codes
static const char* formatUbxAntStatus(uint8_t code) {
  switch (code) {
    case 0: return "INIT";
    case 1: return "UNK";
    case 2: return "OK";
    case 3: return "SHORT";
    case 4: return "OPEN";
    default: return "?";
  }
}

static const char* formatUbxAntPower(uint8_t code) {
  switch (code) {
    case 0: return "OFF";
    case 1: return "ON";
    case 2: return "UNK";
    default: return "?";
  }
}

static const char* formatUbxJammingState(uint8_t code) {
  switch (code & 0x03) {
    case 1: return "OK";
    case 2: return "WARN";
    case 3: return "CRIT";
    default: return "UNK";
  }
}

// Gather live system telemetry for System info screen
void updateSystemInfoRows() {
  static const char* const DOW_NAMES[7] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
  char buf[36];

  // 0..2: Device, firmware name, and version (3 dot-separated numbers)
  setSysInfoRow(0, "Device", DEVICE_NAME, COLOR_ACCENT);
  setSysInfoRow(1, "Firmware", FW_NAME, COLOR_TEXT);
  snprintf(buf, sizeof(buf), "%d.%d.%d", FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH);
  setSysInfoRow(2, "Version", buf, COLOR_GREEN);

  // 3..5: Time, date, and time zone
  snprintf(buf, sizeof(buf), "%02u:%02u:%02u", rtcTime.hour, rtcTime.minute, rtcTime.second);
  setSysInfoRow(3, "Time", buf, COLOR_TEXT);

  const char* dow = (rtcTime.dayOfWeek < 7) ? DOW_NAMES[rtcTime.dayOfWeek] : "---";
  snprintf(buf, sizeof(buf), "%02u.%02u.%04u (%s)", rtcTime.day, rtcTime.month, rtcTime.year, dow);
  setSysInfoRow(4, "Date", buf, COLOR_TEXT);

  snprintf(buf, sizeof(buf), "UTC%+d", (int)utcOffset);
  setSysInfoRow(5, "Time zone", buf, COLOR_ACCENT);

  // 6..7: Wi-Fi status
  bool wifiOk = (WiFi.status() == WL_CONNECTED);
  if (wifiOk) {
    String ssid = WiFi.SSID();
    snprintf(buf, sizeof(buf), "ON: %.24s", ssid.c_str());
    setSysInfoRow(6, "Wi-Fi status", buf, COLOR_GREEN);

    IPAddress ip = WiFi.localIP();
    snprintf(buf, sizeof(buf), "%u.%u.%u.%u (%lddBm)",
             ip[0], ip[1], ip[2], ip[3], (long)WiFi.RSSI());
    setSysInfoRow(7, "Wi-Fi IP / RSSI", buf, COLOR_ACCENT);
  } else {
    wifi_mode_t wMode = WiFi.getMode();
    setSysInfoRow(6, "Wi-Fi status", (wMode == WIFI_MODE_NULL) ? "OFF" : "Disconnected", COLOR_WARN);
    setSysInfoRow(7, "Wi-Fi IP / RSSI", "No connection", COLOR_SUBTEXT);
  }

  // 8: ESP32 serial number (from eFuse MAC / Chip ID)
  uint64_t efuseMac = ESP.getEfuseMac();
  snprintf(buf, sizeof(buf), "%04" PRIX32 "%08" PRIX32,
           (uint32_t)((efuseMac >> 32) & 0xFFFFUL),
           (uint32_t)(efuseMac & 0xFFFFFFFFUL));
  setSysInfoRow(8, "ESP32 Serial", buf, COLOR_ACCENT);

  // 9..12: ESP32 CPU frequency and memory (Heap, PSRAM, Flash)
  snprintf(buf, sizeof(buf), "%s %uC @ %luMHz",
           ESP.getChipModel(), (unsigned)ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  setSysInfoRow(9, "CPU & Freq", buf, COLOR_TEXT);

  snprintf(buf, sizeof(buf), "%lu / %lu KB free",
           (unsigned long)(ESP.getFreeHeap() / 1024UL),
           (unsigned long)(ESP.getHeapSize() / 1024UL));
  setSysInfoRow(10, "Heap RAM", buf, COLOR_GREEN);

  uint32_t psramTotalKb = (uint32_t)(ESP.getPsramSize() / 1024UL);
  if (psramTotalKb > 0) {
    snprintf(buf, sizeof(buf), "%lu / %lu KB free",
             (unsigned long)(ESP.getFreePsram() / 1024UL),
             (unsigned long)psramTotalKb);
  } else {
    snprintf(buf, sizeof(buf), "Not detected");
  }
  setSysInfoRow(11, "PSRAM", buf, (psramTotalKb > 0) ? COLOR_GREEN : COLOR_SUBTEXT);

  snprintf(buf, sizeof(buf), "%lu MB @ %lu MHz",
           (unsigned long)(ESP.getFlashChipSize() / (1024UL * 1024UL)),
           (unsigned long)(ESP.getFlashChipSpeed() / 1000000UL));
  setSysInfoRow(12, "Flash memory", buf, COLOR_TEXT);

  // 13..14: ESP32 and BMA423 temperatures
  snprintf(buf, sizeof(buf), "%.1f C", currentTempC);
  setSysInfoRow(13, "ESP32 Temp", buf, COLOR_RED);

  if (bmaTempValid) {
    snprintf(buf, sizeof(buf), "%.1f C", currentBmaTempC);
    setSysInfoRow(14, "BMA423 Temp", buf, 0xFD60);
  } else {
    setSysInfoRow(14, "BMA423 Temp", "N/A", COLOR_SUBTEXT);
  }

  // 15..19: Battery state and AXP2101 power rails
  Axp2101PowerInfo pmu;
  readAxp2101PowerInfo(pmu);
  batteryPercent = pmu.batPercent;

  const char* batStateStr = "Standby";
  uint16_t batCol = COLOR_GREEN;
  if (!pmu.batPresent) {
    batStateStr = "No battery";
    batCol = COLOR_RED;
  } else if (pmu.chgDirection == 1) {
    if (pmu.chgState == 2)      batStateStr = "Charging (CC)";
    else if (pmu.chgState == 3) batStateStr = "Charging (CV)";
    else if (pmu.chgState == 1) batStateStr = "Pre-charge";
    else                        batStateStr = "Charging";
    batCol = COLOR_ACCENT;
  } else if (pmu.chgState == 4) {
    batStateStr = "Full";
    batCol = COLOR_GREEN;
  } else if (pmu.chgDirection == 2) {
    batStateStr = "Discharging";
    batCol = (pmu.batPercent > 20) ? COLOR_GREEN : COLOR_RED;
  }
  snprintf(buf, sizeof(buf), "%u%% %s", (unsigned)pmu.batPercent, batStateStr);
  setSysInfoRow(15, "Battery", buf, batCol);

  snprintf(buf, sizeof(buf), "%.2f V (%u mV)", (float)pmu.batVoltageMv / 1000.0f, (unsigned)pmu.batVoltageMv);
  setSysInfoRow(16, "AXP2101 VBAT", buf, (pmu.batVoltageMv >= 3500) ? COLOR_GREEN : COLOR_WARN);

  if (pmu.vbusGood) {
    snprintf(buf, sizeof(buf), "USB %.2f V (Good)", (float)pmu.vbusVoltageMv / 1000.0f);
    setSysInfoRow(17, "AXP2101 VBUS", buf, COLOR_ACCENT);
  } else {
    setSysInfoRow(17, "AXP2101 VBUS", "Disconnected", COLOR_SUBTEXT);
  }

  snprintf(buf, sizeof(buf), "%.2f V (%u mV)", (float)pmu.vsysVoltageMv / 1000.0f, (unsigned)pmu.vsysVoltageMv);
  setSysInfoRow(18, "AXP2101 VSYS", buf, COLOR_TEXT);

  uint8_t railsOn = 0;
  for (uint8_t b = 0; b < 5; b++) if (pmu.dcdcMask & (1U << b)) railsOn++;
  for (uint8_t b = 0; b < 8; b++) if (pmu.ldoMask0 & (1U << b)) railsOn++;
  if (pmu.ldoMask1 & 0x01) railsOn++;
  snprintf(buf, sizeof(buf), "%.1f C  Rails:%u ON", pmu.dieTempC, (unsigned)railsOn);
  setSysInfoRow(19, "AXP2101 PMU", buf, COLOR_WARN);

  // 20..22: AXP2101 input & charge limit control registers (0x15, 0x16, 0x62)
  uint16_t vindpmMv = decodeAxp2101VindpmMv(pmu.reg15Vindpm);
  snprintf(buf, sizeof(buf), "%.2f V (0x%02X)", (float)vindpmMv / 1000.0f, (unsigned)pmu.reg15Vindpm);
  setSysInfoRow(20, "AXP 0x15 VinLim", buf, COLOR_ACCENT);

  int16_t iinLimMa = decodeAxp2101IinLimMa(pmu.reg16IinLim);
  if (iinLimMa >= 0) {
    snprintf(buf, sizeof(buf), "%d mA (0x%02X)", (int)iinLimMa, (unsigned)pmu.reg16IinLim);
  } else {
    snprintf(buf, sizeof(buf), "Rsv (0x%02X)", (unsigned)pmu.reg16IinLim);
  }
  setSysInfoRow(21, "AXP 0x16 IinLim", buf, COLOR_ACCENT);

  // 22: AXP2101 charge current limit (reg 0x62)
  int16_t ichgLimMa = decodeAxp2101ChgCurrentMa(pmu.reg62IccChg);
  if (ichgLimMa >= 0) {
    snprintf(buf, sizeof(buf), "%d mA (0x%02X)", (int)ichgLimMa, (unsigned)pmu.reg62IccChg);
  } else {
    snprintf(buf, sizeof(buf), "Rsv (0x%02X)", (unsigned)pmu.reg62IccChg);
  }
  setSysInfoRow(22, "AXP 0x62 IchgLim", buf, COLOR_GREEN);

  // 23..28: GPS module UBX-MON-VER & UBX-MON-RF telemetry (only when GPS is enabled)
  if (settingPowerGps) {
    sysInfoActiveRows = SYS_INFO_ROW_COUNT;

    if (gpsMonVer.valid) {
      setSysInfoRow(23, "GPS MON-VER SW", gpsMonVer.swVersion[0] ? gpsMonVer.swVersion : "---", COLOR_ACCENT);
      if (gpsMonVer.protVer[0]) {
        snprintf(buf, sizeof(buf), "%s PROT %s", gpsMonVer.hwVersion, gpsMonVer.protVer);
      } else {
        snprintf(buf, sizeof(buf), "%s", gpsMonVer.hwVersion[0] ? gpsMonVer.hwVersion : "---");
      }
      setSysInfoRow(24, "GPS MON-VER HW", buf, COLOR_TEXT);

      if (gpsMonVer.modName[0] && gpsMonVer.extSummary[0]) {
        snprintf(buf, sizeof(buf), "%s %s", gpsMonVer.modName, gpsMonVer.extSummary);
      } else if (gpsMonVer.modName[0]) {
        snprintf(buf, sizeof(buf), "%s", gpsMonVer.modName);
      } else {
        snprintf(buf, sizeof(buf), "%s", gpsMonVer.extSummary[0] ? gpsMonVer.extSummary : "---");
      }
      setSysInfoRow(25, "GPS MON-VER Ext", buf, COLOR_GREEN);
    } else {
      setSysInfoRow(23, "GPS MON-VER SW", "Waiting UBX-MON-VER...", COLOR_SUBTEXT);
      setSysInfoRow(24, "GPS MON-VER HW", "N/A", COLOR_SUBTEXT);
      setSysInfoRow(25, "GPS MON-VER Ext", "N/A", COLOR_SUBTEXT);
    }

    if (gpsMonRf.valid) {
      uint16_t rfCol = COLOR_GREEN;
      if (gpsMonRf.jammingState == 3 || gpsMonRf.antStatus == 3) {
        rfCol = COLOR_RED;
      } else if (gpsMonRf.jammingState == 2 || gpsMonRf.antStatus == 4 || gpsMonRf.antPower == 0) {
        rfCol = COLOR_WARN;
      }
      snprintf(buf, sizeof(buf), "Ant:%s Pwr:%s Jam:%s",
               formatUbxAntStatus(gpsMonRf.antStatus),
               formatUbxAntPower(gpsMonRf.antPower),
               formatUbxJammingState(gpsMonRf.jammingState));
      setSysInfoRow(26, "GPS MON-RF Ant", buf, rfCol);

      uint8_t agcPct = (uint8_t)(((uint32_t)gpsMonRf.agcCnt * 100UL + 4095UL) / 8191UL);
      snprintf(buf, sizeof(buf), "AGC:%u(%u%%) N:%u",
               (unsigned)gpsMonRf.agcCnt, (unsigned)agcPct, (unsigned)gpsMonRf.noisePerMS);
      setSysInfoRow(27, "GPS MON-RF AGC", buf, COLOR_ACCENT);

      uint8_t cwPct = (uint8_t)(((uint32_t)gpsMonRf.jamInd * 100UL + 127UL) / 255UL);
      snprintf(buf, sizeof(buf), "CW:%u%% I:%d/%u Q:%d/%u",
               (unsigned)cwPct, (int)gpsMonRf.ofsI, (unsigned)gpsMonRf.magI,
               (int)gpsMonRf.ofsQ, (unsigned)gpsMonRf.magQ);
      setSysInfoRow(28, "GPS MON-RF I/Q", buf, (gpsMonRf.jamInd >= 128) ? COLOR_WARN : COLOR_TEXT);
    } else {
      setSysInfoRow(26, "GPS MON-RF Ant", "Waiting UBX-MON-RF...", COLOR_SUBTEXT);
      setSysInfoRow(27, "GPS MON-RF AGC", "N/A", COLOR_SUBTEXT);
      setSysInfoRow(28, "GPS MON-RF I/Q", "N/A", COLOR_SUBTEXT);
    }
  } else {
    sysInfoActiveRows = SYS_INFO_BASE_ROWS;
  }
}

// Draw System info screen
void drawSystemInfoScreen() {
  updateSystemInfoRows();

  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  uint8_t maxOffset = (sysInfoActiveRows > SYS_INFO_VISIBLE_ROWS)
                        ? (uint8_t)(sysInfoActiveRows - SYS_INFO_VISIBLE_ROWS)
                        : 0;
  if (sysInfoScrollOffset > maxOffset) sysInfoScrollOffset = maxOffset;

  bool canUp   = (sysInfoScrollOffset > 0);
  bool canDown = (sysInfoScrollOffset < maxOffset);

  // Scroll triangle buttons on top-right and bottom-right
  canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

  char posBuf[12];
  snprintf(posBuf, sizeof(posBuf), "%u/%u", (unsigned)(sysInfoScrollOffset + 1), (unsigned)sysInfoActiveRows);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(posBuf, 217, 136);

  for (uint8_t r = 0; r < SYS_INFO_VISIBLE_ROWS; r++) {
    uint8_t idx = (uint8_t)(sysInfoScrollOffset + r);
    if (idx >= sysInfoActiveRows) break;

    int16_t ry = (int16_t)(34 + r * 41);
    canvas.fillRoundRect(6, ry, 188, 37, 6, COLOR_TOPBAR);
    canvas.drawRoundRect(6, ry, 188, 37, 6, COLOR_HEX_BORDER);

    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString(sysInfoRows[idx].label, 12, ry + 4);

    char shortVal[30];
    size_t vlen = strlen(sysInfoRows[idx].value);
    if (vlen <= 20) {
      strncpy(shortVal, sysInfoRows[idx].value, 20);
      shortVal[20] = '\0';
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(sysInfoRows[idx].color, COLOR_TOPBAR);
      canvas.drawString(shortVal, 12, ry + 16);
    } else {
      strncpy(shortVal, sysInfoRows[idx].value, 29);
      shortVal[29] = '\0';
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(sysInfoRows[idx].color, COLOR_TOPBAR);
      canvas.drawString(shortVal, 12, ry + 20);
    }
  }
}

void handleSystemInfoScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  uint8_t maxOffset = (sysInfoActiveRows > SYS_INFO_VISIBLE_ROWS)
                        ? (uint8_t)(sysInfoActiveRows - SYS_INFO_VISIBLE_ROWS)
                        : 0;
  // Scroll UP button on top-right
  if (x >= 196 && x <= 239 && y >= 32 && y <= 100) {
    if (sysInfoScrollOffset > 0) {
      sysInfoScrollOffset--;
      renderCurrentScreen();
    }
    return;
  }
  // Scroll DOWN button on bottom-right
  if (x >= 196 && x <= 239 && y >= 174 && y <= 239) {
    if (sysInfoScrollOffset < maxOffset) {
      sysInfoScrollOffset++;
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_SYSTEM_INFO_H
