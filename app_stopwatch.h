#ifndef APP_STOPWATCH_H
#define APP_STOPWATCH_H

// ============================================================================
// STOPWATCH MODULE (CENTISECOND CHRONOGRAPH & START/STOP/RESET TOUCH UI)
// ============================================================================

uint32_t getStopwatchElapsedMs() {
  if (swRunning) {
    return swAccumulatedMs + (millis() - swStartMs);
  }
  return swAccumulatedMs;
}

// Draw Stopwatch screen (Start, Stop, Reset buttons)
void drawStopwatchScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  uint32_t elapsed = getStopwatchElapsedMs();
  uint32_t totalSec = elapsed / 1000UL;
  uint8_t cs  = (uint8_t)((elapsed % 1000UL) / 10UL);
  uint8_t sec = (uint8_t)(totalSec % 60UL);
  uint8_t mn  = (uint8_t)((totalSec / 60UL) % 60UL);
  uint8_t hr  = (uint8_t)((totalSec / 3600UL) % 100UL);

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("STOPWATCH", 120, 34);

  const char* stateLabel = swRunning ? "RUNNING" : ((elapsed > 0) ? "STOPPED" : "READY");
  uint16_t stateCol = swRunning ? COLOR_GREEN : ((elapsed > 0) ? COLOR_WARN : COLOR_SUBTEXT);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(stateCol, COLOR_BG);
  canvas.drawString(stateLabel, 120, 56);

  // Time display card
  canvas.fillRoundRect(10, 74, 220, 74, 8, COLOR_TOPBAR);
  canvas.drawRoundRect(10, 74, 220, 74, 8, swRunning ? COLOR_GREEN : COLOR_HEX_BORDER);

  char mainBuf[16];
  char csBuf[8];
  if (hr > 0) {
    snprintf(mainBuf, sizeof(mainBuf), "%02u:%02u:%02u", (unsigned)hr, (unsigned)mn, (unsigned)sec);
  } else {
    snprintf(mainBuf, sizeof(mainBuf), "%02u:%02u", (unsigned)mn, (unsigned)sec);
  }
  snprintf(csBuf, sizeof(csBuf), ".%02u", (unsigned)cs);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(mainBuf, (hr > 0) ? 94 : 96, 106);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(csBuf, (hr > 0) ? 186 : 168, 110);

  // Seconds progress bar (0..60 s)
  int16_t barW = (int16_t)((((uint32_t)sec * 100UL + (uint32_t)cs) * 196UL) / 6000UL);
  canvas.fillRoundRect(22, 134, 196, 5, 2, COLOR_HEX_FILL);
  if (barW > 0) {
    canvas.fillRoundRect(22, 134, barW, 5, 2, swRunning ? COLOR_GREEN : COLOR_ACCENT);
  }

  // Three bottom buttons: Start / Stop / Reset
  uint16_t startFill = swRunning ? COLOR_TOPBAR : COLOR_HEX_ACTIVE;
  uint16_t startBord = swRunning ? COLOR_HEX_BORDER : COLOR_GREEN;
  uint16_t startText = swRunning ? COLOR_SUBTEXT : COLOR_GREEN;
  canvas.fillRoundRect(8, 168, 71, 56, 8, startFill);
  canvas.drawRoundRect(8, 168, 71, 56, 8, startBord);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(startText, startFill);
  canvas.drawString("Start", 43, 196);

  uint16_t stopFill = swRunning ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
  uint16_t stopBord = swRunning ? COLOR_RED : COLOR_HEX_BORDER;
  uint16_t stopText = swRunning ? COLOR_RED : COLOR_SUBTEXT;
  canvas.fillRoundRect(84, 168, 71, 56, 8, stopFill);
  canvas.drawRoundRect(84, 168, 71, 56, 8, stopBord);
  canvas.setTextColor(stopText, stopFill);
  canvas.drawString("Stop", 119, 196);

  bool canReset = (elapsed > 0) || swRunning;
  uint16_t rstFill = canReset ? COLOR_HEX_FILL : COLOR_TOPBAR;
  uint16_t rstBord = canReset ? COLOR_ACCENT : COLOR_HEX_BORDER;
  uint16_t rstText = canReset ? COLOR_TEXT : COLOR_SUBTEXT;
  canvas.fillRoundRect(160, 168, 72, 56, 8, rstFill);
  canvas.drawRoundRect(160, 168, 72, 56, 8, rstBord);
  canvas.setTextColor(rstText, rstFill);
  canvas.drawString("Reset", 196, 196);
}

void handleStopwatchScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Start / Stop / Reset buttons
  if (y >= 164 && y <= 230) {
    if (x >= 6 && x <= 81) {
      if (!swRunning) {
        swRunning    = true;
        swStartMs    = millis();
        lastSwDrawMs = swStartMs;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 82 && x <= 157) {
      if (swRunning) {
        swAccumulatedMs += (millis() - swStartMs);
        swRunning = false;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 158 && x <= 234) {
      swRunning       = false;
      swAccumulatedMs = 0;
      swStartMs       = millis();
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_STOPWATCH_H
