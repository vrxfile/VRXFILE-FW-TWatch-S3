#ifndef APP_FLASHLIGHT_H
#define APP_FLASHLIGHT_H

// ============================================================================
// FLASHLIGHT MODULE (8-COLOR FLOODLIGHT, BRIGHTNESS SLIDER & TOUCH/DRAG UI)
// ============================================================================

// Draw Flashlight screen (ON/OFF, 8 colors: white..cyan, brightness slider 5..100%, top-left X)
void drawFlashlightScreen() {
  const FlashlightColorItem& col = FLASHLIGHT_COLORS[flashlightColorIdx % FLASHLIGHT_COLOR_COUNT];
  uint8_t shownBri = flashlightBrightness;
  if (shownBri < BRIGHTNESS_MIN_PCT) shownBri = BRIGHTNESS_MIN_PCT;
  if (shownBri > 100) shownBri = 100;

  if (flashlightOn) {
    // Full-screen solid floodlight illumination in selected color
    canvas.fillScreen(col.rgb565);

    // High-contrast top-left close X button (always visible on any flood color)
    canvas.fillRoundRect(4, 4, 34, 24, 6, COLOR_BG);
    canvas.drawRoundRect(4, 4, 34, 24, 6, COLOR_RED);
    canvas.drawLine(15, 10, 27, 22, COLOR_RED);
    canvas.drawLine(27, 10, 15, 22, COLOR_RED);

    // Compact dark dock at bottom so upper area stays pure floodlight
    canvas.fillRoundRect(8, 126, 224, 108, 10, COLOR_BG);
    canvas.drawRoundRect(8, 126, 224, 108, 10, COLOR_HEX_BORDER);
  } else {
    canvas.fillScreen(COLOR_BG);
    drawTopStatusBar();
    drawTopLeftCloseIcon();

    // Lamp status and selected color preview card
    canvas.fillRoundRect(12, 36, 216, 80, 10, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 36, 216, 80, 10, COLOR_HEX_BORDER);

    // Lamp swatch circle
    canvas.fillCircle(48, 76, 22, col.rgb565);
    canvas.drawCircle(48, 76, 22, COLOR_TEXT);
    canvas.drawCircle(48, 76, 24, COLOR_HEX_BORDER);

    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString("Flashlight", 82, 60);

    char stBuf[24];
    snprintf(stBuf, sizeof(stBuf), "OFF  |  %u%%", (unsigned)shownBri);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString(stBuf, 82, 82);

    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString(col.name, 82, 98);
  }

  // Brightness slider (x = 22..218, y = 138, 5..100%)
  int16_t trackX = 22, trackY = 138, trackW = 196, trackH = 12;
  canvas.fillRoundRect(trackX, trackY, trackW, trackH, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(trackX, trackY, trackW, trackH, 6, COLOR_HEX_BORDER);

  int16_t fillW = (int16_t)(((uint32_t)(shownBri - BRIGHTNESS_MIN_PCT) * (uint32_t)trackW) / (100U - BRIGHTNESS_MIN_PCT));
  if (fillW > 2) {
    canvas.fillRoundRect(trackX, trackY, fillW, trackH, 6, COLOR_ACCENT);
  }
  int16_t knobX = (int16_t)(trackX + fillW);
  canvas.fillCircle(knobX, trackY + trackH / 2, 9, COLOR_TEXT);
  canvas.drawCircle(knobX, trackY + trackH / 2, 9, COLOR_ACCENT);

  char briLbl[18];
  snprintf(briLbl, sizeof(briLbl), "Bri: %u%%", (unsigned)shownBri);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_center);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(briLbl, 120, 154);

  // Color selector button (left, y = 166..194) and ON/OFF button (bottom, y = 198..230)
  canvas.fillRoundRect(14, 164, 212, 30, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(14, 164, 212, 30, 7, COLOR_ACCENT);
  canvas.fillCircle(32, 179, 8, col.rgb565);
  canvas.drawCircle(32, 179, 8, COLOR_TEXT);
  char colBuf[24];
  snprintf(colBuf, sizeof(colBuf), "Color: %s", col.name);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(colBuf, 48, 179);
  canvas.fillTriangle(216, 179, 208, 174, 208, 184, COLOR_ACCENT);

  // ON / OFF primary toggle button
  uint16_t btnFill = flashlightOn ? COLOR_RED : COLOR_GREEN;
  uint16_t btnText = flashlightOn ? COLOR_TEXT : COLOR_BG;
  canvas.fillRoundRect(14, 198, 212, 32, 8, btnFill);
  canvas.drawRoundRect(14, 198, 212, 32, 8, COLOR_TEXT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(btnText, btnFill);
  canvas.drawString(flashlightOn ? "OFF  (TURN OFF)" : "ON  (TURN ON)", 120, 214);
}

void handleFlashlightScreenTap(int16_t x, int16_t y) {
  // Top-left X -> turn off flashlight, restore user brightness, exit to main menu
  if (x <= 44 && y <= 34) {
    flashlightOn             = false;
    flashlightSliderDragging = false;
    tft.setBrightness(getFullBrightnessPwm());
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Brightness slider (x = 10..230, y = 126..160)
  if (x >= 10 && x <= 230 && y >= 126 && y <= 160) {
    int32_t pct = (int32_t)BRIGHTNESS_MIN_PCT + ((int32_t)(x - 22) * (100L - (int32_t)BRIGHTNESS_MIN_PCT) + 98L) / 196L;
    if (pct < BRIGHTNESS_MIN_PCT) pct = BRIGHTNESS_MIN_PCT;
    if (pct > 100) pct = 100;
    flashlightBrightness     = (uint8_t)pct;
    flashlightSliderDragging = true;
    if (flashlightOn) {
      tft.setBrightness(getBrightnessPwmFromPercent(flashlightBrightness));
    }
    renderCurrentScreen();
    return;
  }
  // Color selector button (y = 162..195)
  if (x >= 10 && x <= 230 && y >= 162 && y <= 195) {
    flashlightColorIdx = (uint8_t)((flashlightColorIdx + 1) % FLASHLIGHT_COLOR_COUNT);
    renderCurrentScreen();
    return;
  }
  // ON / OFF toggle button (y = 196..236)
  if (x >= 10 && x <= 230 && y >= 196 && y <= 236) {
    flashlightOn = !flashlightOn;
    if (flashlightOn) {
      tft.setBrightness(getBrightnessPwmFromPercent(flashlightBrightness));
    } else {
      tft.setBrightness(getFullBrightnessPwm());
    }
    renderCurrentScreen();
    return;
  }
}

void handleFlashlightSliderDrag(int16_t tx) {
  int32_t pct = (int32_t)BRIGHTNESS_MIN_PCT + ((int32_t)(tx - 22) * (100L - (int32_t)BRIGHTNESS_MIN_PCT) + 98L) / 196L;
  if (pct < BRIGHTNESS_MIN_PCT) pct = BRIGHTNESS_MIN_PCT;
  if (pct > 100) pct = 100;
  if ((uint8_t)pct != flashlightBrightness) {
    flashlightBrightness = (uint8_t)pct;
    if (flashlightOn) {
      tft.setBrightness(getBrightnessPwmFromPercent(flashlightBrightness));
    }
    renderCurrentScreen();
  }
}

#endif // APP_FLASHLIGHT_H
