#ifndef APP_ALARM_H
#define APP_ALARM_H

// ============================================================================
// ALARM MODULE (2 INDEPENDENT ALARMS, SNOOZE, RINGTONE, MODAL & TOUCH UI)
// ============================================================================

// Draw Alarm screen (2 alarms, Clock-style time edit, ON/OFF, ringtone, Snooze)
void drawAlarmScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Alarm 1 / Alarm 2 selector tabs
  for (uint8_t idx = 0; idx < ALARM_COUNT; idx++) {
    int16_t bx = (idx == 0) ? 8 : 124;
    bool sel = (selectedAlarmIdx == idx);
    uint16_t fillCol = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t bordCol = sel ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(bx, 32, 108, 24, 6, fillCol);
    canvas.drawRoundRect(bx, 32, 108, 24, 6, bordCol);

    uint16_t dotCol = alarms[idx].snoozePending ? COLOR_WARN : (alarms[idx].enabled ? COLOR_GREEN : COLOR_HEX_BORDER);
    canvas.fillCircle(bx + 14, 44, 4, dotCol);

    char tabBuf[16];
    snprintf(tabBuf, sizeof(tabBuf), "ALARM %u", (unsigned)(idx + 1));
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(sel ? COLOR_TEXT : COLOR_SUBTEXT, fillCol);
    canvas.drawString(tabBuf, bx + 60, 44);
  }

  AlarmEntry &al = alarms[selectedAlarmIdx];

  // Clock-style HH:MM block with < / > triangles and orange underline
  canvas.fillRoundRect(8, 62, 46, 46, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 62, 46, 46, 7, COLOR_ACCENT);
  canvas.fillTriangle(20, 85, 42, 73, 42, 97, COLOR_ACCENT);

  canvas.fillRoundRect(186, 62, 46, 46, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(186, 62, 46, 46, 7, COLOR_ACCENT);
  canvas.fillTriangle(220, 85, 198, 73, 198, 97, COLOR_ACCENT);

  canvas.fillRoundRect(58, 62, 124, 46, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(58, 62, 124, 46, 7, COLOR_HEX_BORDER);

  char hBuf[6], mBuf[6];
  snprintf(hBuf, sizeof(hBuf), "%02u", (unsigned)al.hour);
  snprintf(mBuf, sizeof(mBuf), "%02u", (unsigned)al.minute);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(al.enabled ? COLOR_TEXT : COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(hBuf, 90, 84);
  canvas.drawString(":", 120, 82);
  canvas.drawString(mBuf, 150, 84);

  // Active field underline (Clock style)
  int16_t ulX = (alarmEditField == 0) ? 72 : 132;
  canvas.fillRect(ulX, 102, 36, 3, COLOR_WARN);

  // Row 1: ON / OFF toggle
  canvas.fillRoundRect(8, 116, 224, 34, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 116, 224, 34, 6, al.enabled ? COLOR_GREEN : COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(al.snoozePending ? "Status (Snooze)" : "Status", 16, 133);

  uint16_t pillBg = al.enabled ? COLOR_GREEN : COLOR_HEX_FILL;
  uint16_t pillFg = al.enabled ? COLOR_BG : COLOR_SUBTEXT;
  canvas.fillRoundRect(166, 122, 58, 22, 5, pillBg);
  if (!al.enabled) canvas.drawRoundRect(166, 122, 58, 22, 5, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(pillFg, pillBg);
  canvas.drawString(al.enabled ? "ON" : "OFF", 195, 133);

  // Row 2: Ringtone selector (Beep / Bell)
  canvas.fillRoundRect(8, 156, 224, 34, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 156, 224, 34, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("Ringtone", 16, 173);

  const char* toneLabel = (al.ringtone == RINGTONE_BELL) ? "Bell" : "Beep";
  uint16_t toneCol = (al.ringtone == RINGTONE_BELL) ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(150, 162, 74, 22, 5, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(150, 162, 74, 22, 5, toneCol);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(toneCol, COLOR_HEX_ACTIVE);
  canvas.drawString(toneLabel, 187, 173);

  // Row 3: Snooze duration selector
  canvas.fillRoundRect(8, 196, 224, 34, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 196, 224, 34, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("Snooze", 16, 213);

  char snzBuf[12];
  snprintf(snzBuf, sizeof(snzBuf), "%u min", (unsigned)al.snoozeMin);
  canvas.fillRoundRect(150, 202, 74, 22, 5, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(150, 202, 74, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
  canvas.drawString(snzBuf, 187, 213);
}

// Draw alarm trigger modal content inside alert overlay
void drawAlarmAlertModal() {
  uint8_t idx = (activeAlertAlarmIdx < ALARM_COUNT) ? activeAlertAlarmIdx : 0;
  AlarmEntry &al = alarms[idx];

  // Bell icon at top of dialog
  canvas.fillCircle(120, 56, 9, COLOR_WARN);
  canvas.fillRect(111, 56, 18, 8, COLOR_WARN);
  canvas.fillCircle(120, 67, 3, COLOR_TEXT);

  char hdrBuf[20];
  snprintf(hdrBuf, sizeof(hdrBuf), "ALARM %u", (unsigned)(idx + 1));
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
  canvas.drawString(hdrBuf, 120, 82);

  char tBuf[10];
  snprintf(tBuf, sizeof(tBuf), "%02u:%02u", (unsigned)al.hour, (unsigned)al.minute);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(tBuf, 120, 114);

  char infoBuf[28];
  snprintf(infoBuf, sizeof(infoBuf), "%s | Snooze %um",
           (al.ringtone == RINGTONE_BELL) ? "Bell" : "Beep",
           (unsigned)al.snoozeMin);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(infoBuf, 120, 140);

  // Cancel (left) and Snooze (right) buttons
  canvas.fillRoundRect(22, 158, 92, 48, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(22, 158, 92, 48, 8, COLOR_RED);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString("Cancel", 68, 182);

  canvas.fillRoundRect(126, 158, 92, 48, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(126, 158, 92, 48, 8, COLOR_WARN);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_ACTIVE);
  canvas.drawString("Snooze", 172, 182);
}

// Check both alarms and pending Snooze; returns true if an alarm triggered
bool updateAlarmMonitor(uint32_t now) {
  int32_t minuteKey = ((int32_t)rtcTime.day * 1440L) + ((int32_t)rtcTime.hour * 60L) + (int32_t)rtcTime.minute;
  for (uint8_t i = 0; i < ALARM_COUNT; i++) {
    if (!alarms[i].enabled) continue;
    if (alarms[i].snoozePending && (int32_t)(alarms[i].snoozeTargetMs - now) <= 0) {
      alarms[i].snoozePending = false;
      activeAlertType     = ALERT_ALARM;
      activeAlertAlarmIdx = i;
      wakeDisplayForAlert(alarms[i].ringtone);
      return true;
    }
    if (!alarms[i].snoozePending &&
        rtcTime.hour == alarms[i].hour &&
        rtcTime.minute == alarms[i].minute &&
        rtcTime.second <= 2 &&
        alarms[i].lastTriggeredMin != minuteKey) {
      alarms[i].lastTriggeredMin = minuteKey;
      activeAlertType     = ALERT_ALARM;
      activeAlertAlarmIdx = i;
      wakeDisplayForAlert(alarms[i].ringtone);
      return true;
    }
  }
  return false;
}

void handleAlarmScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Switch between Alarm 1 and Alarm 2
  if (y >= 30 && y <= 58) {
    if (x >= 6 && x <= 118) {
      selectedAlarmIdx = 0;
      renderCurrentScreen();
      return;
    }
    if (x >= 122 && x <= 234) {
      selectedAlarmIdx = 1;
      renderCurrentScreen();
      return;
    }
  }

  AlarmEntry &al = alarms[selectedAlarmIdx];

  // Select time field (HH or MM) and < / > arrows (Clock style)
  if (y >= 60 && y <= 112) {
    if (x >= 6 && x <= 56) {
      if (alarmEditField == 0) {
        al.hour = (uint8_t)((al.hour + 23) % 24);
      } else {
        al.minute = (uint8_t)((al.minute + 59) % 60);
      }
      al.snoozePending = false;
      al.lastTriggeredMin = -1;
      saveWatchSettings();
      renderCurrentScreen();
      return;
    }
    if (x >= 184 && x <= 234) {
      if (alarmEditField == 0) {
        al.hour = (uint8_t)((al.hour + 1) % 24);
      } else {
        al.minute = (uint8_t)((al.minute + 1) % 60);
      }
      al.snoozePending = false;
      al.lastTriggeredMin = -1;
      saveWatchSettings();
      renderCurrentScreen();
      return;
    }
    if (x >= 58 && x < 120) {
      alarmEditField = 0;
      renderCurrentScreen();
      return;
    }
    if (x >= 120 && x <= 182) {
      alarmEditField = 1;
      renderCurrentScreen();
      return;
    }
  }

  // ON / OFF toggle
  if (x >= 8 && x <= 232 && y >= 115 && y <= 152) {
    al.enabled = !al.enabled;
    al.snoozePending = false;
    al.lastTriggeredMin = -1;
    saveWatchSettings();
    renderCurrentScreen();
    return;
  }

  // Ringtone selector: Beep / Bell
  if (x >= 8 && x <= 232 && y >= 155 && y <= 192) {
    al.ringtone = (al.ringtone == RINGTONE_BEEP) ? RINGTONE_BELL : RINGTONE_BEEP;
    saveWatchSettings();
    renderCurrentScreen();
    return;
  }

  // Snooze duration selector (5 -> 10 -> 15 -> 20 -> 30 min)
  if (x >= 8 && x <= 232 && y >= 195 && y <= 234) {
    uint8_t nextIdx = 0;
    for (uint8_t k = 0; k < ALARM_SNOOZE_OPT_COUNT; k++) {
      if (ALARM_SNOOZE_OPTIONS[k] == al.snoozeMin) {
        nextIdx = (uint8_t)((k + 1) % ALARM_SNOOZE_OPT_COUNT);
        break;
      }
    }
    al.snoozeMin = ALARM_SNOOZE_OPTIONS[nextIdx];
    saveWatchSettings();
    renderCurrentScreen();
    return;
  }
}

#endif // APP_ALARM_H
