#ifndef APP_COLOR_TABLE_H
#define APP_COLOR_TABLE_H

// ============================================================================
// COLOR TABLE MODULE (RGB / CMYK / HEX REFERENCE, DETAIL MODAL & UI)
// ============================================================================

#define COLOR_TABLE_COUNT   32
#define COLOR_TABLE_VISIBLE 6

static const ColorTableEntry COLOR_TABLE_DATA[COLOR_TABLE_COUNT] = {
  {"Red",        255,   0,   0},
  {"Crimson",    220,  20,  60},
  {"Coral",      255, 127,  80},
  {"Orange",     255, 165,   0},
  {"Gold",       255, 215,   0},
  {"Yellow",     255, 255,   0},
  {"Chartreuse", 127, 255,   0},
  {"Lime",         0, 255,   0},
  {"Green",        0, 128,   0},
  {"Emerald",     46, 204, 113},
  {"Spring",       0, 255, 127},
  {"Teal",         0, 128, 128},
  {"Cyan",         0, 255, 255},
  {"Sky Blue",   135, 206, 235},
  {"Azure",        0, 127, 255},
  {"Blue",         0,   0, 255},
  {"Navy",         0,   0, 128},
  {"Indigo",      75,   0, 130},
  {"Violet",     138,  43, 226},
  {"Purple",     128,   0, 128},
  {"Magenta",    255,   0, 255},
  {"Deep Pink",  255,  20, 147},
  {"Pink",       255, 192, 203},
  {"Salmon",     250, 128, 114},
  {"Brown",      165,  42,  42},
  {"Maroon",     128,   0,   0},
  {"Olive",      128, 128,   0},
  {"Beige",      245, 245, 220},
  {"White",      255, 255, 255},
  {"Silver",     192, 192, 192},
  {"Gray",       128, 128, 128},
  {"Black",        0,   0,   0}
};

bool colorTableCmykMode    = false;
int16_t colorTableScroll   = 0;
int16_t colorTableSelected = -1;

// Convert 8-bit RGB888 to 16-bit RGB565 for LovyanGFX sprite
uint16_t colorRgb888To565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | ((uint16_t)(b >> 3)));
}

// Convert RGB888 (0..255) to CMYK percentages (0..100)
void colorRgbToCmyk(uint8_t r, uint8_t g, uint8_t b, uint8_t &c, uint8_t &m, uint8_t &y, uint8_t &k) {
  if (r == 0 && g == 0 && b == 0) {
    c = 0; m = 0; y = 0; k = 100;
    return;
  }
  uint8_t maxV = r;
  if (g > maxV) maxV = g;
  if (b > maxV) maxV = b;
  float rf = (float)r / 255.0f;
  float gf = (float)g / 255.0f;
  float bf = (float)b / 255.0f;
  float kf = 1.0f - ((float)maxV / 255.0f);
  float denom = 1.0f - kf;
  if (denom <= 0.0001f) {
    c = 0; m = 0; y = 0; k = 100;
    return;
  }
  c = (uint8_t)constrain((int)lroundf(((1.0f - rf - kf) / denom) * 100.0f), 0, 100);
  m = (uint8_t)constrain((int)lroundf(((1.0f - gf - kf) / denom) * 100.0f), 0, 100);
  y = (uint8_t)constrain((int)lroundf(((1.0f - bf - kf) / denom) * 100.0f), 0, 100);
  k = (uint8_t)constrain((int)lroundf(kf * 100.0f), 0, 100);
}

// Top-right RGB / CMYK toggle button for Color table
void drawTopRightColorModeIcon() {
  uint16_t bordCol = colorTableCmykMode ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(198, 2, 38, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 2, 38, 24, 6, bordCol);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(bordCol, COLOR_HEX_FILL);
  canvas.drawString(colorTableCmykMode ? "CMYK" : "RGB", 217, 14);
}

// Render Color table screen (SCREEN_COLOR_TABLE)
void drawColorTableScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightColorModeIcon();

  // Detail modal when user taps a color row
  if (colorTableSelected >= 0 && colorTableSelected < COLOR_TABLE_COUNT) {
    const ColorTableEntry& e = COLOR_TABLE_DATA[colorTableSelected];
    uint16_t col565 = colorRgb888To565(e.r, e.g, e.b);
    uint8_t c = 0, m = 0, y = 0, k = 0;
    colorRgbToCmyk(e.r, e.g, e.b, c, m, y, k);

    canvas.fillRoundRect(10, 34, 220, 198, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(10, 34, 220, 198, 8, COLOR_ACCENT);

    // Big color preview swatch
    canvas.fillRoundRect(20, 44, 200, 48, 6, col565);
    canvas.drawRoundRect(20, 44, 200, 48, 6, COLOR_TEXT);

    char hexBuf[12];
    char rgbBuf[28];
    char cmykBuf[32];
    char c565Buf[24];
    snprintf(hexBuf, sizeof(hexBuf), "#%02X%02X%02X", e.r, e.g, e.b);
    snprintf(rgbBuf, sizeof(rgbBuf), "RGB:  %u, %u, %u", e.r, e.g, e.b);
    snprintf(cmykBuf, sizeof(cmykBuf), "CMYK: %u%% %u%% %u%% %u%%", c, m, y, k);
    snprintf(c565Buf, sizeof(c565Buf), "RGB565: 0x%04X", col565);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(top_left);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(e.name, 20, 100);
    canvas.setTextDatum(top_right);
    canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
    canvas.drawString(hexBuf, 220, 100);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_left);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(rgbBuf, 20, 126);
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString(cmykBuf, 20, 144);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString(c565Buf, 20, 162);

    canvas.fillRoundRect(70, 192, 100, 30, 6, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(70, 192, 100, 30, 6, COLOR_GREEN);
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
    canvas.drawString("OK", 120, 207);
    return;
  }

  // Subtitle bar (y = 30..45)
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(colorTableCmykMode ? COLOR_WARN : COLOR_ACCENT, COLOR_BG);
  canvas.drawString(colorTableCmykMode ? "Color table [CMYK]" : "Color table [RGB]", 8, 38);

  char rangeBuf[16];
  int16_t firstNum = (int16_t)(colorTableScroll + 1);
  int16_t lastNum = (int16_t)(colorTableScroll + COLOR_TABLE_VISIBLE);
  if (lastNum > COLOR_TABLE_COUNT) lastNum = COLOR_TABLE_COUNT;
  snprintf(rangeBuf, sizeof(rangeBuf), "%d-%d/%d", (int)firstNum, (int)lastNum, COLOR_TABLE_COUNT);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(rangeBuf, 232, 38);

  // 6 visible color rows (y = 48..234, height 30, stride 31, width 197)
  for (int16_t r = 0; r < COLOR_TABLE_VISIBLE; r++) {
    int16_t idx = (int16_t)(colorTableScroll + r);
    if (idx >= COLOR_TABLE_COUNT) break;
    const ColorTableEntry& e = COLOR_TABLE_DATA[idx];
    int16_t ry = (int16_t)(48 + r * 31);
    uint16_t col565 = colorRgb888To565(e.r, e.g, e.b);

    canvas.fillRoundRect(6, ry, 197, 29, 4, COLOR_HEX_FILL);
    canvas.drawRoundRect(6, ry, 197, 29, 4, COLOR_HEX_BORDER);

    // Color swatch
    canvas.fillRoundRect(10, ry + 4, 22, 21, 3, col565);
    canvas.drawRoundRect(10, ry + 4, 22, 21, 3, COLOR_SUBTEXT);

    char hexBuf[10];
    snprintf(hexBuf, sizeof(hexBuf), "#%02X%02X%02X", e.r, e.g, e.b);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_left);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(e.name, 37, ry + 4);

    canvas.setTextDatum(top_right);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString(hexBuf, 198, ry + 4);

    char valBuf[32];
    if (colorTableCmykMode) {
      uint8_t c = 0, m = 0, y = 0, k = 0;
      colorRgbToCmyk(e.r, e.g, e.b, c, m, y, k);
      snprintf(valBuf, sizeof(valBuf), "C:%u M:%u Y:%u K:%u%%", c, m, y, k);
      canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    } else {
      snprintf(valBuf, sizeof(valBuf), "R:%u G:%u B:%u", e.r, e.g, e.b);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    }
    canvas.setTextDatum(top_left);
    canvas.drawString(valBuf, 37, ry + 16);
  }

  // Right scrollbar with Up / Down triangles (x = 207..235)
  bool canUp = (colorTableScroll > 0);
  bool canDn = (colorTableScroll + COLOR_TABLE_VISIBLE < COLOR_TABLE_COUNT);
  canvas.fillRoundRect(207, 48, 28, 46, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(207, 48, 28, 46, 5, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(221, 61, 213, 79, 229, 79, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(217, 100, 8, 82, 3, COLOR_TOPBAR);
  int16_t maxScroll = COLOR_TABLE_COUNT - COLOR_TABLE_VISIBLE;
  int16_t thumbH = 22;
  int16_t thumbY = (maxScroll > 0) ? (int16_t)(100 + ((int32_t)colorTableScroll * (82 - thumbH)) / maxScroll) : 100;
  canvas.fillRoundRect(217, thumbY, 8, thumbH, 3, COLOR_ACCENT);

  canvas.fillRoundRect(207, 188, 28, 46, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(207, 188, 28, 46, 5, canDn ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(221, 221, 213, 203, 229, 203, canDn ? COLOR_ACCENT : COLOR_SUBTEXT);
}

void handleColorTableScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    colorTableSelected = -1;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right RGB / CMYK toggle button
  if (x >= 194 && y <= 34) {
    colorTableCmykMode = !colorTableCmykMode;
    renderCurrentScreen();
    return;
  }
  // Detail modal dismiss (OK button or tap inside modal)
  if (colorTableSelected >= 0) {
    if (y >= 184 || x < 10 || x > 230) {
      colorTableSelected = -1;
      renderCurrentScreen();
    }
    return;
  }
  // Right scrollbar Up / Down buttons
  if (x >= 204 && y >= 46 && y <= 104) {
    if (colorTableScroll > 0) {
      colorTableScroll -= 3;
      if (colorTableScroll < 0) colorTableScroll = 0;
      renderCurrentScreen();
    }
    return;
  }
  if (x >= 204 && y >= 178 && y <= 239) {
    int16_t maxScroll = COLOR_TABLE_COUNT - COLOR_TABLE_VISIBLE;
    if (colorTableScroll < maxScroll) {
      colorTableScroll += 3;
      if (colorTableScroll > maxScroll) colorTableScroll = maxScroll;
      renderCurrentScreen();
    }
    return;
  }
  // Row tap -> open full color detail modal
  if (x >= 6 && x <= 203 && y >= 48 && y < 48 + COLOR_TABLE_VISIBLE * 31) {
    int16_t row = (int16_t)((y - 48) / 31);
    int16_t idx = (int16_t)(colorTableScroll + row);
    if (idx >= 0 && idx < COLOR_TABLE_COUNT) {
      colorTableSelected = idx;
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_COLOR_TABLE_H
