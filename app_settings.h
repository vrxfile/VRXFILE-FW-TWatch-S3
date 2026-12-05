#pragma once
// ============================================================================
// Settings Module (app_settings.h)
// Extracted from VRXFILE-FW-TWatch-S3.ino:
//   - Display brightness PWM helpers & timeout lookup
//   - LoRa frequency (433/868/915/920 MHz, default 868 MHz) & CPU frequency
//     (80/160/240 MHz, default 80 MHz) sanitizers and ESP32 clock switcher
//   - NVS Flash persistence: loadWatchSettings(), saveWatchSettings()
//   - Settings UI renderer: drawSettingsScreen()
//   - Settings touch handler: handleSettingsScreenTap()
// ============================================================================

// Brightness helpers (5..100% -> 13..255 PWM, preventing zero active brightness)
uint8_t getBrightnessPwmFromPercent(uint8_t pct) {
  if (pct < BRIGHTNESS_MIN_PCT) pct = BRIGHTNESS_MIN_PCT;
  if (pct > 100) pct = 100;
  uint8_t pwm = (uint8_t)(((uint16_t)pct * 255U + 50U) / 100U);
  if (pwm < BRIGHTNESS_MIN_PWM) pwm = BRIGHTNESS_MIN_PWM;
  return pwm;
}

uint8_t getFullBrightnessPwm() {
  return getBrightnessPwmFromPercent(settingDisplayBrightness);
}

uint8_t getHalfBrightnessPwm() {
  uint8_t halfPwm = (uint8_t)(getFullBrightnessPwm() / 2U);
  if (halfPwm < BRIGHTNESS_MIN_PWM) halfPwm = BRIGHTNESS_MIN_PWM;
  return halfPwm;
}

uint8_t findDisplayTimeOptionIdx(uint16_t sec) {
  for (uint8_t i = 0; i < DISPLAY_TIME_OPT_COUNT; i++) {
    if (DISPLAY_TIME_OPTIONS[i] == sec) return i;
  }
  return 5; // Default 60 seconds
}

// Validate LoRa regional band frequency (433 / 868 / 915 / 920 MHz, default 868 MHz)
uint16_t sanitizeLoraFreqMhz(uint16_t mhz) {
  for (uint8_t i = 0; i < LORA_FREQ_OPT_COUNT; i++) {
    if (LORA_FREQ_OPTIONS[i] == mhz) return mhz;
  }
  return LORA_FREQ_DEFAULT_MHZ;
}

// Validate ESP32-S3 CPU clock frequency (80 / 160 / 240 MHz, default 80 MHz)
uint16_t sanitizeCpuFreqMhz(uint16_t mhz) {
  for (uint8_t i = 0; i < CPU_FREQ_OPT_COUNT; i++) {
    if (CPU_FREQ_OPTIONS[i] == mhz) return mhz;
  }
  return CPU_FREQ_DEFAULT_MHZ;
}

// Apply configured ESP32-S3 CPU frequency (80 / 160 / 240 MHz)
void applyCpuFrequencySetting() {
  settingCpuFreqMhz = sanitizeCpuFreqMhz(settingCpuFreqMhz);
  setCpuFrequencyMhz(settingCpuFreqMhz);
}

void loadWatchSettings() {
  settingWifiEnabled       = true;
  settingWifiAutoConnect   = true;
  settingDisplayBrightness = 94;
  settingDisplayLightSec   = 60;
  settingTouchVibration    = true;
  settingTouchSensitivity  = TOUCH_SENS_DEFAULT_VAL;
  settingWakeTapCount      = 2;
  settingChargeCurrentMa   = 200;
  settingPowerGps          = true;
  settingPowerLora         = true;
  settingWakeOnTouch       = true;
  settingWakeOnBma423      = true;
  settingWakeOnButton      = true;
  settingUiLang            = UI_LANG_EN;
  settingUiStyle           = UI_STYLE_COLOR;
  settingLoraFreqMhz       = LORA_FREQ_DEFAULT_MHZ;
  settingCpuFreqMhz        = CPU_FREQ_DEFAULT_MHZ;

  if (!settingsPrefs.begin("watch_cfg", true)) {
    buildUiStyleLut(settingUiStyle);
    return;
  }
  settingWifiEnabled     = settingsPrefs.getBool("wifi_en", true);
  settingWifiAutoConnect = settingsPrefs.getBool("wifi_auto", true);
  uint8_t bri = settingsPrefs.getUChar("disp_bri", 94);
  if (bri < BRIGHTNESS_MIN_PCT) bri = BRIGHTNESS_MIN_PCT;
  if (bri > 100) bri = 100;
  settingDisplayBrightness = bri;

  uint16_t sec = settingsPrefs.getUShort("disp_sec", 60);
  settingDisplayLightSec = DISPLAY_TIME_OPTIONS[findDisplayTimeOptionIdx(sec)];
  settingTouchVibration  = settingsPrefs.getBool("touch_vib", true);

  uint8_t tSens = settingsPrefs.getUChar("touch_sens", TOUCH_SENS_DEFAULT_VAL);
  if (tSens < TOUCH_SENS_MIN_VAL || tSens > TOUCH_SENS_MAX_VAL) tSens = TOUCH_SENS_DEFAULT_VAL;
  settingTouchSensitivity = tSens;

  uint8_t wTaps = settingsPrefs.getUChar("wake_taps", 2);
  settingWakeTapCount = (wTaps == 3) ? 3 : 2;

  uint16_t chgMa = settingsPrefs.getUShort("chg_ma", 200);
  if (chgMa != 100 && chgMa != 200 && chgMa != 300 && chgMa != 400) chgMa = 200;
  settingChargeCurrentMa = chgMa;
  settingPowerGps        = settingsPrefs.getBool("pwr_gps", true);
  settingPowerLora       = settingsPrefs.getBool("pwr_lora", true);
  settingWakeOnTouch     = settingsPrefs.getBool("wake_tch", true);
  settingWakeOnBma423    = settingsPrefs.getBool("wake_bma", true);
  settingWakeOnButton    = settingsPrefs.getBool("wake_btn", true);
  if (!settingWakeOnTouch && !settingWakeOnBma423 && !settingWakeOnButton) {
    settingWakeOnButton = true;
  }
  uint8_t savedLang = settingsPrefs.getUChar("ui_lang", UI_LANG_EN);
  settingUiLang = (savedLang < UI_LANG_COUNT) ? savedLang : UI_LANG_EN;
  uint8_t savedStyle = settingsPrefs.getUChar("ui_style", UI_STYLE_COLOR);
  settingUiStyle = (savedStyle < UI_STYLE_COUNT) ? savedStyle : UI_STYLE_COLOR;
  buildUiStyleLut(settingUiStyle);

  uint16_t savedLoraMhz = settingsPrefs.getUShort("lora_freq", LORA_FREQ_DEFAULT_MHZ);
  settingLoraFreqMhz = sanitizeLoraFreqMhz(savedLoraMhz);

  uint16_t savedCpuMhz = settingsPrefs.getUShort("cpu_freq", CPU_FREQ_DEFAULT_MHZ);
  settingCpuFreqMhz = sanitizeCpuFreqMhz(savedCpuMhz);

  stepCount          = settingsPrefs.getULong("step_cnt", 0);
  stepCountBase      = stepCount;
  lastSavedStepCount = stepCount;

  weatherAutoLocate      = settingsPrefs.getBool("w_auto", true);
  uint8_t cIdx           = settingsPrefs.getUChar("w_city", 0);
  weatherCityIdx         = (cIdx < WORLD_CAPITALS_COUNT) ? cIdx : 0;

  // Load settings for 2 alarms and timer ringtone
  alarms[0].hour     = settingsPrefs.getUChar("al0_h", 7) % 24;
  alarms[0].minute   = settingsPrefs.getUChar("al0_m", 0) % 60;
  alarms[0].enabled  = settingsPrefs.getBool("al0_on", false);
  alarms[0].ringtone = (settingsPrefs.getUChar("al0_t", 0) == 1) ? RINGTONE_BELL : RINGTONE_BEEP;
  uint8_t sn0        = settingsPrefs.getUChar("al0_sn", 5);
  alarms[0].snoozeMin = (sn0 >= 5 && sn0 <= 30) ? sn0 : 5;

  alarms[1].hour     = settingsPrefs.getUChar("al1_h", 8) % 24;
  alarms[1].minute   = settingsPrefs.getUChar("al1_m", 30) % 60;
  alarms[1].enabled  = settingsPrefs.getBool("al1_on", false);
  alarms[1].ringtone = (settingsPrefs.getUChar("al1_t", 1) == 1) ? RINGTONE_BELL : RINGTONE_BEEP;
  uint8_t sn1        = settingsPrefs.getUChar("al1_sn", 10);
  alarms[1].snoozeMin = (sn1 >= 5 && sn1 <= 30) ? sn1 : 10;

  timerRingtone      = (settingsPrefs.getUChar("tmr_t", 0) == 1) ? RINGTONE_BELL : RINGTONE_BEEP;
  loadWifiApSettingsFromPrefs();
  loadNasaEpicSettingsFromPrefs();
  settingsPrefs.end();
}

void saveWatchSettings() {
  if (settingDisplayBrightness < BRIGHTNESS_MIN_PCT) settingDisplayBrightness = BRIGHTNESS_MIN_PCT;
  if (settingDisplayBrightness > 100) settingDisplayBrightness = 100;
  if (settingTouchSensitivity < TOUCH_SENS_MIN_VAL) settingTouchSensitivity = TOUCH_SENS_MIN_VAL;
  if (settingTouchSensitivity > TOUCH_SENS_MAX_VAL) settingTouchSensitivity = TOUCH_SENS_MAX_VAL;
  if (settingWakeTapCount != 2 && settingWakeTapCount != 3) settingWakeTapCount = 2;
  if (settingChargeCurrentMa != 100 && settingChargeCurrentMa != 200 &&
      settingChargeCurrentMa != 300 && settingChargeCurrentMa != 400) {
    settingChargeCurrentMa = 200;
  }
  if (!settingWakeOnTouch && !settingWakeOnBma423 && !settingWakeOnButton) {
    settingWakeOnButton = true;
  }
  if (settingUiLang >= UI_LANG_COUNT) settingUiLang = UI_LANG_EN;
  if (settingUiStyle >= UI_STYLE_COUNT) settingUiStyle = UI_STYLE_COLOR;
  settingLoraFreqMhz = sanitizeLoraFreqMhz(settingLoraFreqMhz);
  settingCpuFreqMhz  = sanitizeCpuFreqMhz(settingCpuFreqMhz);

  if (!settingsPrefs.begin("watch_cfg", false)) return;
  settingsPrefs.putBool("wifi_en", settingWifiEnabled);
  settingsPrefs.putBool("wifi_auto", settingWifiAutoConnect);
  settingsPrefs.putUChar("disp_bri", settingDisplayBrightness);
  settingsPrefs.putUShort("disp_sec", settingDisplayLightSec);
  settingsPrefs.putBool("touch_vib", settingTouchVibration);
  settingsPrefs.putUChar("touch_sens", settingTouchSensitivity);
  settingsPrefs.putUChar("wake_taps", settingWakeTapCount);
  settingsPrefs.putUShort("chg_ma", settingChargeCurrentMa);
  settingsPrefs.putBool("pwr_gps", settingPowerGps);
  settingsPrefs.putBool("pwr_lora", settingPowerLora);
  settingsPrefs.putBool("wake_tch", settingWakeOnTouch);
  settingsPrefs.putBool("wake_bma", settingWakeOnBma423);
  settingsPrefs.putBool("wake_btn", settingWakeOnButton);
  settingsPrefs.putUChar("ui_lang", settingUiLang);
  settingsPrefs.putUChar("ui_style", settingUiStyle);
  settingsPrefs.putUShort("lora_freq", settingLoraFreqMhz);
  settingsPrefs.putUShort("cpu_freq", settingCpuFreqMhz);
  settingsPrefs.putBool("w_auto", weatherAutoLocate);
  settingsPrefs.putUChar("w_city", weatherCityIdx);

  settingsPrefs.putUChar("al0_h", alarms[0].hour);
  settingsPrefs.putUChar("al0_m", alarms[0].minute);
  settingsPrefs.putBool("al0_on", alarms[0].enabled);
  settingsPrefs.putUChar("al0_t", (uint8_t)alarms[0].ringtone);
  settingsPrefs.putUChar("al0_sn", alarms[0].snoozeMin);

  settingsPrefs.putUChar("al1_h", alarms[1].hour);
  settingsPrefs.putUChar("al1_m", alarms[1].minute);
  settingsPrefs.putBool("al1_on", alarms[1].enabled);
  settingsPrefs.putUChar("al1_t", (uint8_t)alarms[1].ringtone);
  settingsPrefs.putUChar("al1_sn", alarms[1].snoozeMin);

  settingsPrefs.putUChar("tmr_t", (uint8_t)timerRingtone);
  settingsPrefs.putString("ap_ssid", wifiApSsid);
  settingsPrefs.putString("ap_pass", wifiApPass);
  settingsPrefs.putUChar("ap_ch", wifiApChannel);
  settingsPrefs.putBool("epic_auto", nasaEpicAutoLocate);
  settingsPrefs.putUChar("epic_city", nasaEpicCityIdx);
  settingsPrefs.putUChar("epic_lyr", (uint8_t)nasaEpicLayer);
  settingsPrefs.end();
}

// Draw Settings screen (12-item options list and editing sub-screens, 11 languages)
void drawSettingsScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  uint8_t curLang = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  bool isEn = (curLang == UI_LANG_EN);
  bool is16px = uiLangUses16pxGlyphs(curLang);

  if (settingsView == SETTINGS_VIEW_LIST) {
    const char* onLbl  = uiStr(UIS_ON);
    const char* offLbl = uiStr(UIS_OFF);
    char valBufs[SETTINGS_ITEM_COUNT][64];
    if (!settingWifiEnabled) {
      snprintf(valBufs[0], sizeof(valBufs[0]), "%s", uiStr(UIS_DISABLED));
    } else {
      snprintf(valBufs[0], sizeof(valBufs[0]), "%s / Auto:%s", onLbl, settingWifiAutoConnect ? onLbl : offLbl);
    }
    snprintf(valBufs[1], sizeof(valBufs[1]), "%u%%", (unsigned)settingDisplayBrightness);
    if (settingDisplayLightSec == 0) {
      snprintf(valBufs[2], sizeof(valBufs[2]), "%s", uiStr(UIS_NEVER_OFF));
    } else {
      snprintf(valBufs[2], sizeof(valBufs[2]), "%u %s", (unsigned)settingDisplayLightSec, uiStr(UIS_SEC_UNIT));
    }
    snprintf(valBufs[3], sizeof(valBufs[3]), "%s", settingTouchVibration ? onLbl : offLbl);
    snprintf(valBufs[4], sizeof(valBufs[4]), "0x80:%u / %ux",
             (unsigned)settingTouchSensitivity, (unsigned)settingWakeTapCount);
    snprintf(valBufs[5], sizeof(valBufs[5]), "%u mA (AXP2101)", (unsigned)settingChargeCurrentMa);
    snprintf(valBufs[6], sizeof(valBufs[6]), "GPS:%s LoRa:%s",
             settingPowerGps ? onLbl : offLbl, settingPowerLora ? onLbl : offLbl);
    snprintf(valBufs[7], sizeof(valBufs[7]), "TCH:%s BMA:%s BTN:%s",
             settingWakeOnTouch ? onLbl : offLbl,
             settingWakeOnBma423 ? onLbl : offLbl,
             settingWakeOnButton ? onLbl : offLbl);
    snprintf(valBufs[8], sizeof(valBufs[8]), "%s", UI_LANG_NAMES[curLang][curLang]);
    uint8_t stIdx = (settingUiStyle < UI_STYLE_COUNT) ? settingUiStyle : 0;
    snprintf(valBufs[9], sizeof(valBufs[9]), "%s", UI_STYLE_NAMES[curLang][stIdx]);
    snprintf(valBufs[10], sizeof(valBufs[10]), "%u MHz (SX1262)", (unsigned)settingLoraFreqMhz);
    snprintf(valBufs[11], sizeof(valBufs[11]), "%u MHz (ESP32-S3)", (unsigned)settingCpuFreqMhz);

    uint8_t maxOffset = (SETTINGS_ITEM_COUNT > SETTINGS_VISIBLE_ROWS)
                          ? (uint8_t)(SETTINGS_ITEM_COUNT - SETTINGS_VISIBLE_ROWS)
                          : 0;
    if (settingsScrollOffset > maxOffset) settingsScrollOffset = maxOffset;

    for (uint8_t i = 0; i < SETTINGS_VISIBLE_ROWS; i++) {
      uint8_t itemIdx = (uint8_t)(settingsScrollOffset + i);
      if (itemIdx >= SETTINGS_ITEM_COUNT) break;
      int16_t ry = (int16_t)(36 + i * 50);
      canvas.fillRoundRect(6, ry, 188, 44, 8, COLOR_HEX_FILL);
      canvas.drawRoundRect(6, ry, 188, 44, 8, COLOR_ACCENT);

      const char* rowTitle = UI_SETTINGS_TITLES[curLang][itemIdx];
      if (!isEn) {
        int16_t ty = is16px ? (int16_t)(ry + 4) : (int16_t)(ry + 9);
        drawUiText(rowTitle, 12, ty, COLOR_TEXT, COLOR_HEX_FILL, 1, 0, 0);
      } else {
        canvas.setTextDatum(top_left);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(rowTitle, 12, ry + 6);
      }

      uint16_t valCol = COLOR_ACCENT;
      if (itemIdx == 0) valCol = settingWifiEnabled ? COLOR_GREEN : COLOR_SUBTEXT;
      else if (itemIdx == 2 && settingDisplayLightSec == 0) valCol = COLOR_GREEN;
      else if (itemIdx == 3) valCol = settingTouchVibration ? COLOR_GREEN : COLOR_SUBTEXT;
      else if (itemIdx == 4) valCol = COLOR_ACCENT;
      else if (itemIdx == 5) valCol = COLOR_WARN;
      else if (itemIdx == 6) valCol = (settingPowerGps || settingPowerLora) ? COLOR_GREEN : COLOR_SUBTEXT;
      else if (itemIdx == 7) valCol = (settingWakeOnTouch || settingWakeOnBma423 || settingWakeOnButton) ? COLOR_GREEN : COLOR_RED;
      else if (itemIdx == 8) valCol = COLOR_ACCENT;
      else if (itemIdx == 9) valCol = COLOR_GREEN;
      else if (itemIdx == 10) valCol = COLOR_ACCENT;
      else if (itemIdx == 11) valCol = (settingCpuFreqMhz == 80) ? COLOR_GREEN : ((settingCpuFreqMhz == 160) ? COLOR_ACCENT : COLOR_WARN);

      if (!isEn) {
        drawUiText(valBufs[itemIdx], 12, ry + 40, valCol, COLOR_HEX_FILL, 1, 0, 2);
      } else {
        canvas.setTextDatum(bottom_left);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(valCol, COLOR_HEX_FILL);
        canvas.drawString(valBufs[itemIdx], 12, ry + 38);
      }

      canvas.fillTriangle(187, ry + 22, 180, ry + 17, 180, ry + 27, COLOR_SUBTEXT);
    }

    bool canUp   = (settingsScrollOffset > 0);
    bool canDown = (settingsScrollOffset < maxOffset);

    canvas.fillRoundRect(200, 36, 34, 44, 7, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 36, 34, 44, 7, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 48, 208, 66, 226, 66, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    char pageBuf[12];
    snprintf(pageBuf, sizeof(pageBuf), "%u-%u/%u",
             (unsigned)(settingsScrollOffset + 1),
             (unsigned)(settingsScrollOffset + SETTINGS_VISIBLE_ROWS),
             (unsigned)SETTINGS_ITEM_COUNT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(pageBuf, 217, 133);

    canvas.fillRoundRect(200, 186, 34, 44, 7, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 186, 34, 44, 7, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 218, 208, 200, 226, 200, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);
    return;
  }

  if (settingsView == SETTINGS_VIEW_WIFI_AUTO) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][0];
    if (!isEn) {
      drawUiText(hdr, 120, 44, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 46);
    }

    int16_t r1Y = 64;
    canvas.fillRoundRect(12, r1Y, 216, 44, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, r1Y, 216, 44, 8, editWifiEnabled ? COLOR_GREEN : COLOR_HEX_BORDER);
    if (!isEn) {
      drawUiText(uiStr(UIS_WIFI_ENABLED), 20, r1Y + 6, COLOR_TEXT, COLOR_HEX_FILL, 1, 0, 0);
      drawUiText(editWifiEnabled ? uiStr(UIS_GLOBAL_RADIO_ON) : uiStr(UIS_GLOBAL_RADIO_OFF),
                 20, r1Y + 26, editWifiEnabled ? COLOR_GREEN : COLOR_SUBTEXT, COLOR_HEX_FILL, 1, 0, 0);
    } else {
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString("Wi-Fi enabled", 20, r1Y + 7);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(editWifiEnabled ? COLOR_GREEN : COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(editWifiEnabled ? "Global radio ON" : "Global radio OFF", 20, r1Y + 29);
    }

    int16_t sw1X = 166, sw1Y = r1Y + 10;
    canvas.fillRoundRect(sw1X, sw1Y, 52, 24, 12, editWifiEnabled ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
    canvas.drawRoundRect(sw1X, sw1Y, 52, 24, 12, editWifiEnabled ? COLOR_GREEN : COLOR_SUBTEXT);
    canvas.fillCircle(editWifiEnabled ? (sw1X + 40) : (sw1X + 12), sw1Y + 12, 9,
                      editWifiEnabled ? COLOR_GREEN : COLOR_SUBTEXT);

    int16_t r2Y = 116;
    bool autoEffOn = editWifiEnabled && editWifiAutoConnect;
    uint16_t r2Fill   = editWifiEnabled ? COLOR_HEX_FILL : COLOR_TOPBAR;
    uint16_t r2Border = autoEffOn ? COLOR_GREEN : COLOR_HEX_BORDER;
    canvas.fillRoundRect(12, r2Y, 216, 44, 8, r2Fill);
    canvas.drawRoundRect(12, r2Y, 216, 44, 8, r2Border);
    if (!isEn) {
      drawUiText(uiStr(UIS_WIFI_AUTO), 20, r2Y + 6, editWifiEnabled ? COLOR_TEXT : COLOR_SUBTEXT, r2Fill, 1, 0, 0);
      drawUiText(editWifiEnabled
                   ? (editWifiAutoConnect ? uiStr(UIS_AUTO_JOIN_ON) : uiStr(UIS_AUTO_JOIN_OFF))
                   : uiStr(UIS_DISABLED),
                 20, r2Y + 26, autoEffOn ? COLOR_GREEN : COLOR_SUBTEXT, r2Fill, 1, 0, 0);
    } else {
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(editWifiEnabled ? COLOR_TEXT : COLOR_SUBTEXT, r2Fill);
      canvas.drawString("Wi-Fi autoconnect", 20, r2Y + 7);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(autoEffOn ? COLOR_GREEN : COLOR_SUBTEXT, r2Fill);
      canvas.drawString(editWifiEnabled
                          ? (editWifiAutoConnect ? "Auto-join ON" : "Auto-join OFF")
                          : "Disabled (Wi-Fi OFF)",
                        20, r2Y + 29);
    }

    int16_t sw2X = 166, sw2Y = r2Y + 10;
    uint16_t sw2Fill   = autoEffOn ? COLOR_HEX_ACTIVE : (editWifiEnabled ? COLOR_TOPBAR : COLOR_BG);
    uint16_t sw2Border = autoEffOn ? COLOR_GREEN : (editWifiEnabled ? COLOR_SUBTEXT : COLOR_HEX_BORDER);
    uint16_t sw2Knob   = autoEffOn ? COLOR_GREEN : (editWifiEnabled ? COLOR_SUBTEXT : COLOR_HEX_BORDER);
    canvas.fillRoundRect(sw2X, sw2Y, 52, 24, 12, sw2Fill);
    canvas.drawRoundRect(sw2X, sw2Y, 52, 24, 12, sw2Border);
    canvas.fillCircle(autoEffOn ? (sw2X + 40) : (sw2X + 12), sw2Y + 12, 9, sw2Knob);
  }
  else if (settingsView == SETTINGS_VIEW_BRIGHTNESS) {
    uint8_t shownBri = editDisplayBrightness;
    if (shownBri < BRIGHTNESS_MIN_PCT) shownBri = BRIGHTNESS_MIN_PCT;
    if (shownBri > 100) shownBri = 100;

    const char* hdr = UI_SETTINGS_TITLES[curLang][1];
    if (!isEn) {
      drawUiText(hdr, 120, 48, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 48);
    }

    char briBuf[12];
    snprintf(briBuf, sizeof(briBuf), "%u%%", (unsigned)shownBri);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString(briBuf, 120, 84);

    int16_t trackX = 22, trackY = 122, trackW = 196, trackH = 14;
    canvas.fillRoundRect(trackX, trackY, trackW, trackH, 7, COLOR_TOPBAR);
    canvas.drawRoundRect(trackX, trackY, trackW, trackH, 7, COLOR_HEX_BORDER);

    int16_t fillW = (int16_t)(((uint32_t)(shownBri - BRIGHTNESS_MIN_PCT) * (uint32_t)trackW) / (100U - BRIGHTNESS_MIN_PCT));
    if (fillW > 2) {
      canvas.fillRoundRect(trackX, trackY, fillW, trackH, 7, COLOR_ACCENT);
    }

    int16_t knobX = (int16_t)(trackX + fillW);
    canvas.fillCircle(knobX, trackY + trackH / 2, 12, COLOR_TEXT);
    canvas.drawCircle(knobX, trackY + trackH / 2, 12, COLOR_ACCENT);
    canvas.fillCircle(knobX, trackY + trackH / 2, 5, COLOR_ACCENT);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.setTextDatum(top_left);
    canvas.drawString("5%", 20, 148);
    canvas.setTextDatum(top_right);
    canvas.drawString("100%", 220, 148);
  }
  else if (settingsView == SETTINGS_VIEW_LIGHT_TIME) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][2];
    if (!isEn) {
      drawUiText(hdr, 120, 48, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 48);
    }

    bool canLeft  = (editDisplayTimeIdx > 0);
    bool canRight = (editDisplayTimeIdx + 1 < DISPLAY_TIME_OPT_COUNT);

    canvas.fillRoundRect(12, 84, 48, 52, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 84, 48, 52, 8, canLeft ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(26, 110, 44, 98, 44, 122, canLeft ? COLOR_ACCENT : COLOR_SUBTEXT);

    canvas.fillRoundRect(180, 84, 48, 52, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(180, 84, 48, 52, 8, canRight ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(214, 110, 196, 98, 196, 122, canRight ? COLOR_ACCENT : COLOR_SUBTEXT);

    uint16_t secVal = DISPLAY_TIME_OPTIONS[editDisplayTimeIdx];
    canvas.fillRoundRect(68, 78, 104, 64, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(68, 78, 104, 64, 8, (secVal == 0) ? COLOR_GREEN : COLOR_ACCENT);

    char secBuf[16];
    snprintf(secBuf, sizeof(secBuf), "%u s", (unsigned)secVal);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor((secVal == 0) ? COLOR_GREEN : COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(secBuf, 120, (secVal == 0) ? 104 : 110);

    if (secVal == 0) {
      if (!isEn) {
        drawUiText(uiStr(UIS_NEVER_OFF), 120, 129, COLOR_GREEN, COLOR_TOPBAR, 1, 1, 1);
      } else {
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
        canvas.drawString("NEVER OFF", 120, 129);
      }
    }
  }
  else if (settingsView == SETTINGS_VIEW_TOUCH_VIB) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][3];
    if (!isEn) {
      drawUiText(hdr, 120, 52, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 52);
    }

    int16_t swX = 72, swY = 82, swW = 96, swH = 44;
    uint16_t trackFill = editTouchVibration ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
    uint16_t trackBord = editTouchVibration ? COLOR_GREEN : COLOR_SUBTEXT;
    canvas.fillRoundRect(swX, swY, swW, swH, 22, trackFill);
    canvas.drawRoundRect(swX, swY, swW, swH, 22, trackBord);

    int16_t knobX = editTouchVibration ? (swX + swW - 22) : (swX + 22);
    canvas.fillCircle(knobX, swY + 22, 16, editTouchVibration ? COLOR_GREEN : COLOR_SUBTEXT);
    canvas.drawCircle(knobX, swY + 22, 16, COLOR_TEXT);

    if (!isEn) {
      drawUiText(editTouchVibration ? uiStr(UIS_ENABLED) : uiStr(UIS_DISABLED),
                 120, 148, editTouchVibration ? COLOR_GREEN : COLOR_SUBTEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(editTouchVibration ? COLOR_GREEN : COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString(editTouchVibration ? "ENABLED" : "DISABLED", 120, 148);
    }
  }
  else if (settingsView == SETTINGS_VIEW_TOUCH_SENS) {
    uint8_t shownSens = editTouchSensitivity;
    if (shownSens < TOUCH_SENS_MIN_VAL) shownSens = TOUCH_SENS_MIN_VAL;
    if (shownSens > TOUCH_SENS_MAX_VAL) shownSens = TOUCH_SENS_MAX_VAL;
    uint8_t thVal = touchSensitivityToThGroup(shownSens);

    const char* hdr = UI_SETTINGS_TITLES[curLang][4];
    if (!isEn) {
      drawUiText(hdr, 120, 40, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 40);
    }

    char sensBuf[28];
    snprintf(sensBuf, sizeof(sensBuf), "Reg 0x80: %u (def 50)", (unsigned)thVal);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString(sensBuf, 120, 58);

    int16_t trackX = 22, trackY = 74, trackW = 196, trackH = 14;
    canvas.fillRoundRect(trackX, trackY, trackW, trackH, 7, COLOR_TOPBAR);
    canvas.drawRoundRect(trackX, trackY, trackW, trackH, 7, COLOR_HEX_BORDER);

    int16_t fillW = (int16_t)(((uint32_t)(shownSens - TOUCH_SENS_MIN_VAL) * (uint32_t)trackW) / (TOUCH_SENS_MAX_VAL - TOUCH_SENS_MIN_VAL));
    if (fillW > 2) {
      canvas.fillRoundRect(trackX, trackY, fillW, trackH, 7, COLOR_ACCENT);
    }

    int16_t knobX = (int16_t)(trackX + fillW);
    canvas.fillCircle(knobX, trackY + trackH / 2, 11, COLOR_TEXT);
    canvas.drawCircle(knobX, trackY + trackH / 2, 11, COLOR_ACCENT);
    canvas.fillCircle(knobX, trackY + trackH / 2, 4, COLOR_ACCENT);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.setTextDatum(top_left);
    canvas.drawString("30", 20, 95);
    canvas.setTextDatum(top_right);
    canvas.drawString("80", 220, 95);

    if (!isEn) {
      drawUiText(uiStr(UIS_WAKE_GESTURE), 120, 115, COLOR_SUBTEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("Wake screen gesture:", 120, 117);
    }

    bool isTriple = (editWakeTapCount == 3);
    canvas.fillRoundRect(16, 128, 98, 34, 7, !isTriple ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
    canvas.drawRoundRect(16, 128, 98, 34, 7, !isTriple ? COLOR_GREEN : COLOR_HEX_BORDER);
    canvas.fillRoundRect(126, 128, 98, 34, 7, isTriple ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
    canvas.drawRoundRect(126, 128, 98, 34, 7, isTriple ? COLOR_GREEN : COLOR_HEX_BORDER);
    if (!isEn) {
      drawUiText(uiStr(UIS_TAP2), 65, 145, !isTriple ? COLOR_GREEN : COLOR_SUBTEXT, !isTriple ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL, 1, 1, 1);
      drawUiText(uiStr(UIS_TAP3), 175, 145, isTriple ? COLOR_GREEN : COLOR_SUBTEXT, isTriple ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(!isTriple ? COLOR_GREEN : COLOR_SUBTEXT, !isTriple ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      canvas.drawString("2x TAP", 65, 145);
      canvas.setTextColor(isTriple ? COLOR_GREEN : COLOR_SUBTEXT, isTriple ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      canvas.drawString("3x TAP", 175, 145);
    }
  }
  else if (settingsView == SETTINGS_VIEW_CHARGE_CURR) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][5];
    if (!isEn) {
      drawUiText(hdr, 120, 44, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 44);
    }

    char regBuf[28];
    snprintf(regBuf, sizeof(regBuf), "AXP2101 Reg 0x62: 0x%02X", (unsigned)chargeCurrentToAxpReg(editChargeCurrentMa));
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(regBuf, 120, 62);

    for (uint8_t i = 0; i < CHARGE_CURRENT_OPT_COUNT; i++) {
      uint16_t ma = CHARGE_CURRENT_OPTIONS[i];
      bool sel = (editChargeCurrentMa == ma);
      int16_t bx = (i % 2 == 0) ? 14 : 124;
      int16_t by = (i < 2) ? 74 : 124;
      canvas.fillRoundRect(bx, by, 102, 42, 8, sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      canvas.drawRoundRect(bx, by, 102, 42, 8, sel ? COLOR_GREEN : COLOR_HEX_BORDER);
      char maBuf[12];
      snprintf(maBuf, sizeof(maBuf), "%u mA", (unsigned)ma);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      canvas.drawString(maBuf, bx + 51, by + 21);
    }
  }
  else if (settingsView == SETTINGS_VIEW_POWER) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][6];
    if (!isEn) {
      drawUiText(hdr, 120, 44, COLOR_TEXT, COLOR_BG, 1, 1, 1);
      drawUiText(uiStr(UIS_AXP_RAILS), 120, 61, COLOR_SUBTEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 44);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("AXP2101 Reg 0x90 LDO Rails", 120, 60);
    }

    canvas.fillRoundRect(12, 72, 216, 44, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 72, 216, 44, 8, editPowerGps ? COLOR_GREEN : COLOR_HEX_BORDER);
    if (!isEn) {
      drawUiText(uiStr(UIS_GPS_POWER), 22, 78, COLOR_TEXT, COLOR_HEX_FILL, 1, 0, 0);
    } else {
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString("GPS power", 22, 78);
    }
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("BLDO1 (3.3V)", 22, 100);
    canvas.fillRoundRect(156, 80, 62, 28, 14, editPowerGps ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
    canvas.drawRoundRect(156, 80, 62, 28, 14, editPowerGps ? COLOR_GREEN : COLOR_SUBTEXT);
    canvas.fillCircle(editPowerGps ? 204 : 170, 94, 10, editPowerGps ? COLOR_GREEN : COLOR_SUBTEXT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(editPowerGps ? COLOR_GREEN : COLOR_SUBTEXT, editPowerGps ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
    canvas.drawString(editPowerGps ? "ON" : "OFF", editPowerGps ? 176 : 196, 94);

    canvas.fillRoundRect(12, 122, 216, 44, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 122, 216, 44, 8, editPowerLora ? COLOR_GREEN : COLOR_HEX_BORDER);
    if (!isEn) {
      drawUiText(uiStr(UIS_LORA_POWER), 22, 128, COLOR_TEXT, COLOR_HEX_FILL, 1, 0, 0);
    } else {
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString("LoRa power", 22, 128);
    }
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("ALDO4 (3.3V)", 22, 150);
    canvas.fillRoundRect(156, 130, 62, 28, 14, editPowerLora ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
    canvas.drawRoundRect(156, 130, 62, 28, 14, editPowerLora ? COLOR_GREEN : COLOR_SUBTEXT);
    canvas.fillCircle(editPowerLora ? 204 : 170, 144, 10, editPowerLora ? COLOR_GREEN : COLOR_SUBTEXT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(editPowerLora ? COLOR_GREEN : COLOR_SUBTEXT, editPowerLora ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
    canvas.drawString(editPowerLora ? "ON" : "OFF", editPowerLora ? 176 : 196, 144);
  }
  else if (settingsView == SETTINGS_VIEW_WAKE_CONDITION) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][7];
    if (!isEn) {
      drawUiText(hdr, 120, 38, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 38);
    }

    const UiStrId wakeIds[3] = {UIS_WAKE_TOUCH, UIS_WAKE_BMA423, UIS_WAKE_BUTTON};
    const char* wakePins[3]  = {"TOUCH_INT (IO16)", "INT1 (IO14)", "BOOT (IO0)"};
    bool wakeVals[3]         = {editWakeOnTouch, editWakeOnBma423, editWakeOnButton};

    for (uint8_t r = 0; r < 3; r++) {
      int16_t ry = (int16_t)(52 + r * 40);
      bool on = wakeVals[r];
      canvas.fillRoundRect(12, ry, 216, 36, 7, COLOR_HEX_FILL);
      canvas.drawRoundRect(12, ry, 216, 36, 7, on ? COLOR_GREEN : COLOR_HEX_BORDER);
      const char* wTitle = uiStr(wakeIds[r]);
      if (!isEn) {
        drawUiText(wTitle, 20, is16px ? (int16_t)(ry + 3) : (int16_t)(ry + 6),
                   COLOR_TEXT, COLOR_HEX_FILL, 1, 0, 0);
      } else {
        canvas.setTextDatum(top_left);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
        canvas.drawString(wTitle, 20, ry + 3);
      }
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(wakePins[r], 20, ry + 23);

      canvas.fillRoundRect(158, ry + 6, 60, 24, 12, on ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
      canvas.drawRoundRect(158, ry + 6, 60, 24, 12, on ? COLOR_GREEN : COLOR_SUBTEXT);
      canvas.fillCircle(on ? 206 : 170, ry + 18, 8, on ? COLOR_GREEN : COLOR_SUBTEXT);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(on ? COLOR_GREEN : COLOR_SUBTEXT, on ? COLOR_HEX_ACTIVE : COLOR_TOPBAR);
      canvas.drawString(on ? "ON" : "OFF", on ? 178 : 196, ry + 18);
    }

    if (!editWakeOnTouch && !editWakeOnBma423 && !editWakeOnButton) {
      if (!isEn) {
        drawUiText(uiStr(UIS_WAKE_MIN_ONE), 120, 173, COLOR_RED, COLOR_BG, 1, 1, 1);
      } else {
        canvas.setTextDatum(middle_center);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(COLOR_RED, COLOR_BG);
        canvas.drawString("Select at least 1 wake source", 120, 173);
      }
    }
  }
  else if (settingsView == SETTINGS_VIEW_LANGUAGE) {
    // Interface language selector: 11 languages (5 visible rows with scroll rail) + OK / Cancel
    const char* hdr = UI_SETTINGS_TITLES[curLang][8];
    if (!isEn) {
      drawUiText(hdr, 120, 38, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 38);
    }

    uint8_t maxLangOff = (UI_LANG_COUNT > UI_LANG_VISIBLE_ROWS)
                           ? (uint8_t)(UI_LANG_COUNT - UI_LANG_VISIBLE_ROWS)
                           : 0;
    if (editUiLangScroll > maxLangOff) editUiLangScroll = maxLangOff;

    for (uint8_t row = 0; row < UI_LANG_VISIBLE_ROWS; row++) {
      uint8_t i = (uint8_t)(editUiLangScroll + row);
      if (i >= UI_LANG_COUNT) break;
      int16_t ry = (int16_t)(50 + row * 24);
      bool sel = (editUiLang == i);
      uint16_t rowFill = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t rowBord = sel ? COLOR_GREEN : COLOR_HEX_BORDER;
      canvas.fillRoundRect(10, ry, 184, 21, 6, rowFill);
      canvas.drawRoundRect(10, ry, 184, 21, 6, rowBord);

      canvas.fillRoundRect(15, ry + 3, 22, 15, 3, COLOR_TOPBAR);
      canvas.drawRoundRect(15, ry + 3, 22, 15, 3, sel ? COLOR_GREEN : COLOR_HEX_BORDER);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(sel ? COLOR_GREEN : COLOR_ACCENT, COLOR_TOPBAR);
      canvas.drawString(UI_LANG_CODES[i], 26, ry + 11);

      const char* lName = UI_LANG_NAMES[curLang][i];
      if (!isEn) {
        drawUiText(lName, 43, ry + 10, sel ? COLOR_GREEN : COLOR_TEXT, rowFill, 1, 0, 1);
      } else {
        canvas.setTextDatum(middle_left);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, rowFill);
        canvas.drawString(lName, 43, ry + 11);
      }

      canvas.drawCircle(182, ry + 10, 5, sel ? COLOR_GREEN : COLOR_SUBTEXT);
      if (sel) {
        canvas.fillCircle(182, ry + 10, 3, COLOR_GREEN);
      }
    }

    bool canUp   = (editUiLangScroll > 0);
    bool canDown = (editUiLangScroll < maxLangOff);

    canvas.fillRoundRect(199, 50, 33, 46, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 50, 33, 46, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(215, 64, 207, 81, 223, 81, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    char lgRangeBuf[10];
    snprintf(lgRangeBuf, sizeof(lgRangeBuf), "%u-%u",
             (unsigned)(editUiLangScroll + 1),
             (unsigned)(editUiLangScroll + UI_LANG_VISIBLE_ROWS));
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(lgRangeBuf, 215, 109);

    canvas.fillRoundRect(199, 122, 33, 46, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 122, 33, 46, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(215, 154, 207, 137, 223, 137, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);
  }
  else if (settingsView == SETTINGS_VIEW_STYLE) {
    const char* hdr = UI_SETTINGS_TITLES[curLang][9];
    if (!isEn) {
      drawUiText(hdr, 120, 38, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 38);
    }

    const uint16_t styleSwatchColors[UI_STYLE_COUNT] = {
      COLOR_ACCENT, COLOR_RED, COLOR_GREEN, 0x3C3F, COLOR_TEXT,
      0xFFE0, 0xFB96, 0x3DFF, 0xFC87, COLOR_TEXT
    };
    uint8_t maxStyleOff = (UI_STYLE_COUNT > UI_STYLE_VISIBLE_ROWS)
                            ? (uint8_t)(UI_STYLE_COUNT - UI_STYLE_VISIBLE_ROWS)
                            : 0;
    if (editUiStyleScroll > maxStyleOff) editUiStyleScroll = maxStyleOff;

    for (uint8_t row = 0; row < UI_STYLE_VISIBLE_ROWS; row++) {
      uint8_t i = (uint8_t)(editUiStyleScroll + row);
      if (i >= UI_STYLE_COUNT) break;
      int16_t ry = (int16_t)(50 + row * 24);
      bool sel = (editUiStyle == i);
      uint16_t rowFill = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t rowBord = sel ? COLOR_GREEN : COLOR_HEX_BORDER;
      canvas.fillRoundRect(10, ry, 184, 21, 6, rowFill);
      canvas.drawRoundRect(10, ry, 184, 21, 6, rowBord);

      if (i == UI_STYLE_COLOR) {
        canvas.fillRect(17, ry + 5, 5, 11, COLOR_RED);
        canvas.fillRect(22, ry + 5, 5, 11, COLOR_GREEN);
        canvas.fillRect(27, ry + 5, 5, 11, COLOR_ACCENT);
        canvas.drawRect(17, ry + 5, 15, 11, COLOR_TEXT);
      } else if (i == UI_STYLE_WHITE_INV) {
        canvas.fillRect(17, ry + 5, 8, 11, COLOR_TEXT);
        canvas.fillRect(25, ry + 5, 7, 11, COLOR_BG);
        canvas.drawRect(17, ry + 5, 15, 11, COLOR_TEXT);
      } else {
        canvas.fillRoundRect(17, ry + 5, 15, 11, 3, styleSwatchColors[i]);
        canvas.drawRoundRect(17, ry + 5, 15, 11, 3, COLOR_SUBTEXT);
      }

      const char* sName = UI_STYLE_NAMES[curLang][i];
      if (!isEn) {
        drawUiText(sName, 39, ry + 10, sel ? COLOR_GREEN : COLOR_TEXT, rowFill, 1, 0, 1);
      } else {
        canvas.setTextDatum(middle_left);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, rowFill);
        canvas.drawString(sName, 39, ry + 11);
      }

      canvas.drawCircle(182, ry + 10, 5, sel ? COLOR_GREEN : COLOR_SUBTEXT);
      if (sel) {
        canvas.fillCircle(182, ry + 10, 3, COLOR_GREEN);
      }
    }

    bool canUp   = (editUiStyleScroll > 0);
    bool canDown = (editUiStyleScroll < maxStyleOff);

    canvas.fillRoundRect(199, 50, 33, 46, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 50, 33, 46, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(215, 64, 207, 81, 223, 81, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    char stRangeBuf[10];
    snprintf(stRangeBuf, sizeof(stRangeBuf), "%u-%u",
             (unsigned)(editUiStyleScroll + 1),
             (unsigned)(editUiStyleScroll + UI_STYLE_VISIBLE_ROWS));
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(stRangeBuf, 215, 109);

    canvas.fillRoundRect(199, 122, 33, 46, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 122, 33, 46, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(215, 154, 207, 137, 223, 137, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);
  }
  else if (settingsView == SETTINGS_VIEW_LORA_FREQ) {
    // LoRa regional frequency selector: 433 / 868 (default) / 915 / 920 MHz + OK / Cancel
    const char* hdr = UI_SETTINGS_TITLES[curLang][10];
    if (!isEn) {
      drawUiText(hdr, 120, 44, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 44);
    }

    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("SX1262 Band (default 868 MHz)", 120, 62);

    for (uint8_t i = 0; i < LORA_FREQ_OPT_COUNT; i++) {
      uint16_t mhz = LORA_FREQ_OPTIONS[i];
      bool sel = (editLoraFreqMhz == mhz);
      int16_t bx = (i % 2 == 0) ? 14 : 124;
      int16_t by = (i < 2) ? 74 : 124;
      canvas.fillRoundRect(bx, by, 102, 42, 8, sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      canvas.drawRoundRect(bx, by, 102, 42, 8, sel ? COLOR_GREEN : COLOR_HEX_BORDER);
      char fBuf[16];
      snprintf(fBuf, sizeof(fBuf), "%u MHz", (unsigned)mhz);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      canvas.drawString(fBuf, bx + 51, by + 21);
    }
  }
  else if (settingsView == SETTINGS_VIEW_CPU_FREQ) {
    // ESP32-S3 CPU frequency selector: 80 (default) / 160 / 240 MHz + OK / Cancel
    const char* hdr = UI_SETTINGS_TITLES[curLang][11];
    if (!isEn) {
      drawUiText(hdr, 120, 40, COLOR_TEXT, COLOR_BG, 1, 1, 1);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_BG);
      canvas.drawString(hdr, 120, 40);
    }

    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("ESP32-S3 Clock (default 80 MHz)", 120, 56);

    const char* cpuHints[CPU_FREQ_OPT_COUNT] = {"Power save", "Balanced", "Max speed"};
    for (uint8_t i = 0; i < CPU_FREQ_OPT_COUNT; i++) {
      uint16_t mhz = CPU_FREQ_OPTIONS[i];
      bool sel = (editCpuFreqMhz == mhz);
      int16_t ry = (int16_t)(66 + i * 36);
      uint16_t rowFill = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t rowBord = sel ? COLOR_GREEN : COLOR_HEX_BORDER;
      canvas.fillRoundRect(12, ry, 216, 32, 7, rowFill);
      canvas.drawRoundRect(12, ry, 216, 32, 7, rowBord);

      char cBuf[16];
      snprintf(cBuf, sizeof(cBuf), "%u MHz", (unsigned)mhz);
      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, rowFill);
      canvas.drawString(cBuf, 22, ry + 16);

      canvas.setTextDatum(middle_right);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(sel ? COLOR_ACCENT : COLOR_SUBTEXT, rowFill);
      canvas.drawString(cpuHints[i], 198, ry + 16);

      canvas.drawCircle(214, ry + 16, 6, sel ? COLOR_GREEN : COLOR_SUBTEXT);
      if (sel) {
        canvas.fillCircle(214, ry + 16, 3, COLOR_GREEN);
      }
    }
  }

  // Shared Cancel (left) and OK (right) buttons for all Settings sub-screens
  canvas.fillRoundRect(10, 178, 104, 44, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 178, 104, 44, 8, COLOR_RED);
  if (!isEn) {
    drawUiText(uiStr(UIS_CANCEL), 62, 200, COLOR_RED, COLOR_HEX_FILL, (!is16px && strlen(uiStr(UIS_CANCEL)) <= 7) ? 2 : 1, 1, 1);
  } else {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
    canvas.drawString("Cancel", 62, 200);
  }

  bool okDisabled = (settingsView == SETTINGS_VIEW_WAKE_CONDITION &&
                     !editWakeOnTouch && !editWakeOnBma423 && !editWakeOnButton);
  uint16_t okFill = okDisabled ? COLOR_TOPBAR : COLOR_HEX_ACTIVE;
  uint16_t okTxt  = okDisabled ? COLOR_SUBTEXT : COLOR_TEXT;
  canvas.fillRoundRect(126, 178, 104, 44, 8, okFill);
  canvas.drawRoundRect(126, 178, 104, 44, 8, okDisabled ? COLOR_HEX_BORDER : COLOR_GREEN);
  if (is16px) {
    drawUiText(uiStr(UIS_OK), 178, 200, okTxt, okFill, 1, 1, 1);
  } else {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(okTxt, okFill);
    canvas.drawString(uiStr(UIS_OK), 178, 200);
  }
}

// Handle touch events on SCREEN_SETTINGS (options list + all 12 editing sub-screens)
void handleSettingsScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu (reverting unsaved brightness)
  if (x <= 44 && y <= 34) {
    if (settingsView == SETTINGS_VIEW_BRIGHTNESS) {
      tft.setBrightness(getFullBrightnessPwm());
    }
    settingsSliderDragging = false;
    touchSensSliderDragging = false;
    settingsView = SETTINGS_VIEW_LIST;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (settingsView == SETTINGS_VIEW_LIST) {
    uint8_t maxOffset = (SETTINGS_ITEM_COUNT > SETTINGS_VISIBLE_ROWS)
                          ? (uint8_t)(SETTINGS_ITEM_COUNT - SETTINGS_VISIBLE_ROWS)
                          : 0;
    // Scroll UP button on top-right
    if (x >= 196 && x <= 239 && y >= 32 && y <= 96) {
      if (settingsScrollOffset > 0) {
        settingsScrollOffset--;
        renderCurrentScreen();
      }
      return;
    }
    // Scroll DOWN button on bottom-right
    if (x >= 196 && x <= 239 && y >= 174 && y <= 239) {
      if (settingsScrollOffset < maxOffset) {
        settingsScrollOffset++;
        renderCurrentScreen();
      }
      return;
    }

    // Select settings item accounting for scroll offset (4 visible rows: y = 36 + i * 50)
    if (x >= 6 && x <= 194 && y >= 36 && y < 236) {
      uint8_t row = (uint8_t)((y - 36) / 50);
      uint8_t itemIdx = (uint8_t)(settingsScrollOffset + row);
      if (itemIdx == 0) {
        editWifiEnabled     = settingWifiEnabled;
        editWifiAutoConnect = settingWifiAutoConnect;
        settingsView = SETTINGS_VIEW_WIFI_AUTO;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 1) {
        editDisplayBrightness = (settingDisplayBrightness < BRIGHTNESS_MIN_PCT)
                                  ? BRIGHTNESS_MIN_PCT
                                  : settingDisplayBrightness;
        settingsView = SETTINGS_VIEW_BRIGHTNESS;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 2) {
        editDisplayTimeIdx = findDisplayTimeOptionIdx(settingDisplayLightSec);
        settingsView = SETTINGS_VIEW_LIGHT_TIME;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 3) {
        editTouchVibration = settingTouchVibration;
        settingsView = SETTINGS_VIEW_TOUCH_VIB;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 4) {
        editTouchSensitivity = settingTouchSensitivity;
        editWakeTapCount = settingWakeTapCount;
        touchSensSliderDragging = false;
        settingsView = SETTINGS_VIEW_TOUCH_SENS;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 5) {
        editChargeCurrentMa = settingChargeCurrentMa;
        settingsView = SETTINGS_VIEW_CHARGE_CURR;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 6) {
        editPowerGps  = settingPowerGps;
        editPowerLora = settingPowerLora;
        settingsView = SETTINGS_VIEW_POWER;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 7) {
        editWakeOnTouch  = settingWakeOnTouch;
        editWakeOnBma423 = settingWakeOnBma423;
        editWakeOnButton = settingWakeOnButton;
        settingsView = SETTINGS_VIEW_WAKE_CONDITION;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 8) {
        editUiLang = settingUiLang;
        editUiLangScroll = (editUiLang >= UI_LANG_VISIBLE_ROWS)
                             ? (uint8_t)(editUiLang - UI_LANG_VISIBLE_ROWS + 1)
                             : 0;
        if (editUiLangScroll + UI_LANG_VISIBLE_ROWS > UI_LANG_COUNT) {
          editUiLangScroll = (uint8_t)(UI_LANG_COUNT - UI_LANG_VISIBLE_ROWS);
        }
        settingsView = SETTINGS_VIEW_LANGUAGE;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 9) {
        editUiStyle = settingUiStyle;
        editUiStyleScroll = (editUiStyle >= UI_STYLE_VISIBLE_ROWS)
                              ? (uint8_t)(editUiStyle - UI_STYLE_VISIBLE_ROWS + 1)
                              : 0;
        if (editUiStyleScroll + UI_STYLE_VISIBLE_ROWS > UI_STYLE_COUNT) {
          editUiStyleScroll = (uint8_t)(UI_STYLE_COUNT - UI_STYLE_VISIBLE_ROWS);
        }
        settingsView = SETTINGS_VIEW_STYLE;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 10) {
        editLoraFreqMhz = sanitizeLoraFreqMhz(settingLoraFreqMhz);
        settingsView = SETTINGS_VIEW_LORA_FREQ;
        renderCurrentScreen();
        return;
      }
      if (itemIdx == 11) {
        editCpuFreqMhz = sanitizeCpuFreqMhz(settingCpuFreqMhz);
        settingsView = SETTINGS_VIEW_CPU_FREQ;
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_WIFI_AUTO) {
    // Row 1: Global "Wi-Fi enabled" toggle
    if (x >= 12 && x <= 228 && y >= 64 && y <= 112) {
      editWifiEnabled = !editWifiEnabled;
      renderCurrentScreen();
      return;
    }
    // Row 2: "Wi-Fi autoconnect" toggle (deactivated when Wi-Fi is disabled)
    if (x >= 12 && x <= 228 && y >= 114 && y <= 164) {
      if (!editWifiEnabled) return;
      editWifiAutoConnect = !editWifiAutoConnect;
      renderCurrentScreen();
      return;
    }
    // Cancel -> return to list without saving
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save to Flash, apply Wi-Fi power state, and return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingWifiEnabled     = editWifiEnabled;
      settingWifiAutoConnect = editWifiAutoConnect;
      saveWatchSettings();
      applyWifiPowerState();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_BRIGHTNESS) {
    // Tap brightness slider (5-100%, min 5%)
    if (x >= 10 && x <= 230 && y >= 102 && y <= 162) {
      int32_t pct = (int32_t)BRIGHTNESS_MIN_PCT + ((int32_t)(x - 22) * (100L - (int32_t)BRIGHTNESS_MIN_PCT) + 98L) / 196L;
      if (pct < BRIGHTNESS_MIN_PCT) pct = BRIGHTNESS_MIN_PCT;
      if (pct > 100) pct = 100;
      editDisplayBrightness = (uint8_t)pct;
      settingsSliderDragging = true;
      tft.setBrightness(getBrightnessPwmFromPercent(editDisplayBrightness));
      renderCurrentScreen();
      return;
    }
    // Cancel -> restore previous brightness and return to list
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsSliderDragging = false;
      tft.setBrightness(getFullBrightnessPwm());
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save brightness to Flash (>= 5%), apply, and return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingsSliderDragging = false;
      if (editDisplayBrightness < BRIGHTNESS_MIN_PCT) editDisplayBrightness = BRIGHTNESS_MIN_PCT;
      settingDisplayBrightness = editDisplayBrightness;
      saveWatchSettings();
      tft.setBrightness(getFullBrightnessPwm());
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_LIGHT_TIME) {
    // Left/right arrows for display backlight timeout
    if (x >= 8 && x <= 64 && y >= 78 && y <= 144) {
      if (editDisplayTimeIdx > 0) {
        editDisplayTimeIdx--;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 176 && x <= 232 && y >= 78 && y <= 144) {
      if (editDisplayTimeIdx + 1 < DISPLAY_TIME_OPT_COUNT) {
        editDisplayTimeIdx++;
        renderCurrentScreen();
      }
      return;
    }
    // Cancel -> return to list without saving
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save to Flash and reset backlight idle timer so watch never sleeps immediately
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingDisplayLightSec = DISPLAY_TIME_OPTIONS[editDisplayTimeIdx];
      saveWatchSettings();
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      lastTouchMs = millis();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_TOUCH_VIB) {
    // Toggle touch vibration switch
    if (x >= 56 && x <= 184 && y >= 72 && y <= 140) {
      editTouchVibration = !editTouchVibration;
      renderCurrentScreen();
      return;
    }
    // Cancel -> return to list without saving
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save toggle state to Flash and return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingTouchVibration = editTouchVibration;
      saveWatchSettings();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_TOUCH_SENS) {
    // Touch sensitivity slider (FT6236 reg 0x80: 30..80)
    if (x >= 10 && x <= 230 && y >= 62 && y <= 106) {
      int32_t val = (int32_t)TOUCH_SENS_MIN_VAL + ((int32_t)(x - 22) * (int32_t)(TOUCH_SENS_MAX_VAL - TOUCH_SENS_MIN_VAL) + 98L) / 196L;
      if (val < TOUCH_SENS_MIN_VAL) val = TOUCH_SENS_MIN_VAL;
      if (val > TOUCH_SENS_MAX_VAL) val = TOUCH_SENS_MAX_VAL;
      editTouchSensitivity = (uint8_t)val;
      touchSensSliderDragging = true;
      renderCurrentScreen();
      return;
    }
    // Screen wake gesture selector: 2x TAP (left) / 3x TAP (right)
    if (y >= 122 && y <= 168) {
      if (x >= 10 && x <= 118) {
        editWakeTapCount = 2;
        renderCurrentScreen();
        return;
      }
      if (x >= 122 && x <= 230) {
        editWakeTapCount = 3;
        renderCurrentScreen();
        return;
      }
    }
    // Cancel -> return to list without saving
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      touchSensSliderDragging = false;
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save settings to Flash, apply to FT6236/FT6336U, and return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      touchSensSliderDragging = false;
      settingTouchSensitivity = editTouchSensitivity;
      settingWakeTapCount = (editWakeTapCount == 3) ? 3 : 2;
      saveWatchSettings();
      initTouchScreen();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_CHARGE_CURR) {
    // 4 charge current option buttons: 100, 200, 300, 400 mA
    for (uint8_t i = 0; i < CHARGE_CURRENT_OPT_COUNT; i++) {
      int16_t bx = (i % 2 == 0) ? 14 : 124;
      int16_t by = (i < 2) ? 74 : 124;
      if (x >= bx && x <= bx + 102 && y >= by && y <= by + 42) {
        editChargeCurrentMa = CHARGE_CURRENT_OPTIONS[i];
        renderCurrentScreen();
        return;
      }
    }
    // Cancel -> return to list without saving
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save charge current to Flash, apply to AXP2101, and return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingChargeCurrentMa = editChargeCurrentMa;
      saveWatchSettings();
      applyAxp2101PowerSettings();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_POWER) {
    // Row 1: GPS power (BLDO1) toggle
    if (x >= 12 && x <= 228 && y >= 72 && y <= 116) {
      editPowerGps = !editPowerGps;
      renderCurrentScreen();
      return;
    }
    // Row 2: LoRa power (ALDO4) toggle
    if (x >= 12 && x <= 228 && y >= 122 && y <= 166) {
      editPowerLora = !editPowerLora;
      renderCurrentScreen();
      return;
    }
    // Cancel -> return to list without saving
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save GPS/LoRa power enables to Flash, set GPS UART Hi-Z if disabled, apply AXP2101 rails, return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingPowerGps  = editPowerGps;
      settingPowerLora = editPowerLora;
      saveWatchSettings();
      if (!settingPowerGps) {
        applyGpsUartState(); // Put GPS RX/TX into high-impedance INPUT before cutting BLDO1
      }
      applyAxp2101PowerSettings();
      if (settingPowerGps) {
        delay(10);
        applyGpsUartState(); // Start GPS UART after BLDO1 power rail stabilizes
      }
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_WAKE_CONDITION) {
    // Row 1: Touch wake (TOUCH_INT_PIN / IO16)
    if (x >= 12 && x <= 228 && y >= 50 && y <= 89) {
      editWakeOnTouch = !editWakeOnTouch;
      renderCurrentScreen();
      return;
    }
    // Row 2: BMA423 interrupt wake (IO14)
    if (x >= 12 && x <= 228 && y >= 90 && y <= 129) {
      editWakeOnBma423 = !editWakeOnBma423;
      renderCurrentScreen();
      return;
    }
    // Row 3: Button wake (IO0)
    if (x >= 12 && x <= 228 && y >= 130 && y <= 169) {
      editWakeOnButton = !editWakeOnButton;
      renderCurrentScreen();
      return;
    }
    // Cancel -> discard edits and return to Settings list
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save wake-up conditions to Flash (requires >= 1 enabled source), apply BMA423 INT1, return to list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      if (!editWakeOnTouch && !editWakeOnBma423 && !editWakeOnButton) {
        return;
      }
      settingWakeOnTouch  = editWakeOnTouch;
      settingWakeOnBma423 = editWakeOnBma423;
      settingWakeOnButton = editWakeOnButton;
      saveWatchSettings();
      configureBma423WakeInterrupt();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_LANGUAGE) {
    // Scrollable 5 visible language rows at y = 50 + row * 24 (11 total languages)
    if (x >= 10 && x <= 195 && y >= 50 && y < 170) {
      uint8_t row = (uint8_t)((y - 50) / 24);
      uint8_t idx = (uint8_t)(editUiLangScroll + row);
      if (idx < UI_LANG_COUNT) {
        editUiLang = idx;
        renderCurrentScreen();
      }
      return;
    }
    // Right vertical scroll buttons (UP / DOWN)
    if (x >= 197 && x <= 236 && y >= 48 && y <= 102) {
      if (editUiLangScroll > 0) {
        editUiLangScroll--;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 197 && x <= 236 && y >= 116 && y <= 172) {
      if (editUiLangScroll + UI_LANG_VISIBLE_ROWS < UI_LANG_COUNT) {
        editUiLangScroll++;
        renderCurrentScreen();
      }
      return;
    }
    // Cancel -> discard edits and return to Settings list
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save interface language to Flash and return to Settings list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingUiLang = (editUiLang < UI_LANG_COUNT) ? editUiLang : UI_LANG_EN;
      saveWatchSettings();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_STYLE) {
    // Scrollable 5 visible style rows at y = 50 + row * 24 (10 total styles)
    if (x >= 10 && x <= 195 && y >= 50 && y < 170) {
      uint8_t row = (uint8_t)((y - 50) / 24);
      uint8_t idx = (uint8_t)(editUiStyleScroll + row);
      if (idx < UI_STYLE_COUNT) {
        editUiStyle = idx;
        renderCurrentScreen();
      }
      return;
    }
    // Right vertical scroll buttons (UP / DOWN)
    if (x >= 197 && x <= 236 && y >= 48 && y <= 102) {
      if (editUiStyleScroll > 0) {
        editUiStyleScroll--;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 197 && x <= 236 && y >= 116 && y <= 172) {
      if (editUiStyleScroll + UI_STYLE_VISIBLE_ROWS < UI_STYLE_COUNT) {
        editUiStyleScroll++;
        renderCurrentScreen();
      }
      return;
    }
    // Cancel -> discard edits and return to Settings list
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save interface style to Flash, rebuild monochrome/inverted LUT, and return to Settings list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingUiStyle = (editUiStyle < UI_STYLE_COUNT) ? editUiStyle : UI_STYLE_COLOR;
      buildUiStyleLut(settingUiStyle);
      saveWatchSettings();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_LORA_FREQ) {
    // 4 LoRa frequency option buttons: 433, 868, 915, 920 MHz
    for (uint8_t i = 0; i < LORA_FREQ_OPT_COUNT; i++) {
      int16_t bx = (i % 2 == 0) ? 14 : 124;
      int16_t by = (i < 2) ? 74 : 124;
      if (x >= bx && x <= bx + 102 && y >= by && y <= by + 42) {
        editLoraFreqMhz = LORA_FREQ_OPTIONS[i];
        renderCurrentScreen();
        return;
      }
    }
    // Cancel -> discard edits and return to Settings list
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save LoRa frequency to Flash and return to Settings list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingLoraFreqMhz = sanitizeLoraFreqMhz(editLoraFreqMhz);
      saveWatchSettings();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (settingsView == SETTINGS_VIEW_CPU_FREQ) {
    // 3 CPU frequency option rows: 80, 160, 240 MHz
    for (uint8_t i = 0; i < CPU_FREQ_OPT_COUNT; i++) {
      int16_t ry = (int16_t)(66 + i * 36);
      if (x >= 12 && x <= 228 && y >= ry && y <= ry + 32) {
        editCpuFreqMhz = CPU_FREQ_OPTIONS[i];
        renderCurrentScreen();
        return;
      }
    }
    // Cancel -> discard edits and return to Settings list without changing CPU clock
    if (x >= 8 && x <= 116 && y >= 174 && y <= 228) {
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    // OK -> save CPU frequency to Flash, reconfigure ESP32-S3 CPU clock, and return to Settings list
    if (x >= 124 && x <= 232 && y >= 174 && y <= 228) {
      settingCpuFreqMhz = sanitizeCpuFreqMhz(editCpuFreqMhz);
      saveWatchSettings();
      applyCpuFrequencySetting();
      settingsView = SETTINGS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    return;
  }
}
