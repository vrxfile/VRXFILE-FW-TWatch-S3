#ifndef APP_TIMER_H
#define APP_TIMER_H

// ============================================================================
// TIMER MODULE (COUNTDOWN TIMER, RINGTONE, COMPLETION MODAL & TOUCH UI)
// ============================================================================

uint32_t getTimerSetTotalMs() {
  return ((uint32_t)timerSetH * 3600UL + (uint32_t)timerSetM * 60UL + (uint32_t)timerSetS) * 1000UL;
}

uint32_t getTimerDisplayRemainingMs() {
  if (timerRunning) {
    int32_t diff = (int32_t)(timerEndMs - millis());
    return (diff > 0) ? (uint32_t)diff : 0UL;
  }
  if (timerPaused) {
    return timerRemainingMs;
  }
  return getTimerSetTotalMs();
}

// Draw Timer screen (Clock-style time edit, Start/Pause/Reset, ringtone selector)
void drawTimerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  bool isIdle = (!timerRunning && !timerPaused);
  uint32_t remMs = getTimerDisplayRemainingMs();
  uint32_t totalSec = (remMs + 999UL) / 1000UL;
  if (isIdle) totalSec = getTimerSetTotalMs() / 1000UL;

  uint8_t hr  = (uint8_t)((totalSec / 3600UL) % 100UL);
  uint8_t mn  = (uint8_t)((totalSec / 60UL) % 60UL);
  uint8_t sec = (uint8_t)(totalSec % 60UL);

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(timerRunning ? COLOR_GREEN : (timerPaused ? COLOR_WARN : COLOR_ACCENT), COLOR_BG);
  canvas.drawString(timerRunning ? "TIMER RUNNING" : (timerPaused ? "TIMER PAUSED" : "COUNTDOWN TIMER"), 120, 32);

  // HH:MM:SS time card with active field underline (Clock style)
  canvas.fillRoundRect(8, 52, 224, 54, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 52, 224, 54, 7, timerRunning ? COLOR_GREEN : COLOR_HEX_BORDER);

  char hBuf[6], mBuf[6], sBuf[6];
  snprintf(hBuf, sizeof(hBuf), "%02u", (unsigned)hr);
  snprintf(mBuf, sizeof(mBuf), "%02u", (unsigned)mn);
  snprintf(sBuf, sizeof(sBuf), "%02u", (unsigned)sec);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(hBuf, 50, 77);
  canvas.drawString(":", 85, 75);
  canvas.drawString(mBuf, 120, 77);
  canvas.drawString(":", 155, 75);
  canvas.drawString(sBuf, 190, 77);

  if (isIdle) {
    int16_t ulX = (timerEditField == 0) ? 32 : ((timerEditField == 1) ? 102 : 172);
    canvas.fillRect(ulX, 96, 36, 3, COLOR_WARN);
  } else {
    uint32_t setMs = getTimerSetTotalMs();
    int16_t progW = (setMs > 0) ? (int16_t)((remMs * 204UL) / setMs) : 0;
    if (progW > 204) progW = 204;
    canvas.fillRoundRect(18, 97, 204, 5, 2, COLOR_HEX_FILL);
    if (progW > 0) {
      canvas.fillRoundRect(18, 97, progW, 5, 2, timerRunning ? COLOR_GREEN : COLOR_WARN);
    }
  }

  // Middle row: < / > arrows (Clock style) + Beep / Bell ringtone selector
  canvas.fillRoundRect(8, 114, 50, 36, 7, isIdle ? COLOR_HEX_FILL : COLOR_TOPBAR);
  canvas.drawRoundRect(8, 114, 50, 36, 7, isIdle ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(21, 132, 41, 122, 41, 142, isIdle ? COLOR_ACCENT : COLOR_HEX_BORDER);

  uint16_t toneCol = (timerRingtone == RINGTONE_BELL) ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(64, 114, 112, 36, 7, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(64, 114, 112, 36, 7, toneCol);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(toneCol, COLOR_HEX_ACTIVE);
  canvas.drawString((timerRingtone == RINGTONE_BELL) ? "Tone: Bell" : "Tone: Beep", 120, 132);

  canvas.fillRoundRect(182, 114, 50, 36, 7, isIdle ? COLOR_HEX_FILL : COLOR_TOPBAR);
  canvas.drawRoundRect(182, 114, 50, 36, 7, isIdle ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(219, 132, 199, 122, 199, 142, isIdle ? COLOR_ACCENT : COLOR_HEX_BORDER);

  // Bottom row: Start / Pause / Reset
  bool canStart = (!timerRunning) && (getTimerDisplayRemainingMs() > 0);
  uint16_t startFill = canStart ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
  uint16_t startBord = canStart ? COLOR_GREEN : COLOR_HEX_BORDER;
  uint16_t startText = canStart ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(8, 160, 71, 56, 8, startFill);
  canvas.drawRoundRect(8, 160, 71, 56, 8, startBord);
  canvas.setTextColor(startText, startFill);
  canvas.drawString("Start", 43, 188);

  uint16_t pauseFill = timerRunning ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
  uint16_t pauseBord = timerRunning ? COLOR_WARN : COLOR_HEX_BORDER;
  uint16_t pauseText = timerRunning ? COLOR_WARN : COLOR_SUBTEXT;
  canvas.fillRoundRect(84, 160, 71, 56, 8, pauseFill);
  canvas.drawRoundRect(84, 160, 71, 56, 8, pauseBord);
  canvas.setTextColor(pauseText, pauseFill);
  canvas.drawString("Pause", 119, 188);

  uint16_t rstFill = COLOR_HEX_FILL;
  uint16_t rstBord = COLOR_ACCENT;
  canvas.fillRoundRect(160, 160, 72, 56, 8, rstFill);
  canvas.drawRoundRect(160, 160, 72, 56, 8, rstBord);
  canvas.setTextColor(COLOR_TEXT, rstFill);
  canvas.drawString("Reset", 196, 188);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(isIdle ? "Tap HH/MM/SS + </> to set" : "Countdown active", 120, 228);
}

// Draw timer completion modal content inside alert overlay
void drawTimerAlertModal() {
  // Modal timer completion dialog with OK button
  canvas.fillCircle(120, 56, 10, COLOR_ACCENT);
  canvas.fillCircle(120, 56, 7, COLOR_TOPBAR);
  canvas.drawLine(120, 56, 120, 50, COLOR_ACCENT);
  canvas.drawLine(120, 56, 125, 56, COLOR_GREEN);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString("TIMER FINISHED", 120, 82);

  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString("00:00:00", 120, 114);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString((timerRingtone == RINGTONE_BELL) ? "Ringtone: Bell" : "Ringtone: Beep", 120, 140);

  canvas.fillRoundRect(56, 158, 128, 48, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(56, 158, 128, 48, 8, COLOR_GREEN);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 120, 182);
}

// Check countdown timer completion; returns true if timer just fired
bool updateTimerMonitor(uint32_t now) {
  if (timerRunning && (int32_t)(timerEndMs - now) <= 0) {
    timerRunning     = false;
    timerPaused      = false;
    timerRemainingMs = 0;
    activeAlertType  = ALERT_TIMER;
    wakeDisplayForAlert(timerRingtone);
    return true;
  }
  return false;
}

void handleTimerScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  bool isIdle = (!timerRunning && !timerPaused);

  // Select HH / MM / SS field by tapping (Clock style)
  if (isIdle && y >= 50 && y <= 108) {
    if (x >= 8 && x < 85) {
      timerEditField = 0;
      renderCurrentScreen();
      return;
    }
    if (x >= 85 && x < 155) {
      timerEditField = 1;
      renderCurrentScreen();
      return;
    }
    if (x >= 155 && x <= 232) {
      timerEditField = 2;
      renderCurrentScreen();
      return;
    }
  }

  // Middle row: < / > arrows (set time) and Beep / Bell ringtone selector
  if (y >= 112 && y <= 152) {
    if (isIdle && x >= 6 && x <= 60) {
      if (timerEditField == 0) timerSetH = (uint8_t)((timerSetH + 23) % 24);
      else if (timerEditField == 1) timerSetM = (uint8_t)((timerSetM + 59) % 60);
      else timerSetS = (uint8_t)((timerSetS + 59) % 60);
      timerRemainingMs = getTimerSetTotalMs();
      renderCurrentScreen();
      return;
    }
    if (isIdle && x >= 180 && x <= 234) {
      if (timerEditField == 0) timerSetH = (uint8_t)((timerSetH + 1) % 24);
      else if (timerEditField == 1) timerSetM = (uint8_t)((timerSetM + 1) % 60);
      else timerSetS = (uint8_t)((timerSetS + 1) % 60);
      timerRemainingMs = getTimerSetTotalMs();
      renderCurrentScreen();
      return;
    }
    if (x >= 62 && x <= 178) {
      timerRingtone = (timerRingtone == RINGTONE_BEEP) ? RINGTONE_BELL : RINGTONE_BEEP;
      saveWatchSettings();
      renderCurrentScreen();
      return;
    }
  }

  // Bottom row: Start / Pause / Reset
  if (y >= 158 && y <= 224) {
    if (x >= 6 && x <= 81) {
      if (!timerRunning) {
        uint32_t startMs = timerPaused ? timerRemainingMs : getTimerSetTotalMs();
        if (startMs > 0) {
          timerRemainingMs = startMs;
          timerEndMs       = millis() + startMs;
          timerRunning     = true;
          timerPaused      = false;
          lastTimerDrawMs  = millis();
          renderCurrentScreen();
        }
      }
      return;
    }
    if (x >= 82 && x <= 157) {
      if (timerRunning) {
        timerRemainingMs = getTimerDisplayRemainingMs();
        timerRunning     = false;
        timerPaused      = true;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 158 && x <= 234) {
      timerRunning     = false;
      timerPaused      = false;
      timerRemainingMs = getTimerSetTotalMs();
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_TIMER_H
