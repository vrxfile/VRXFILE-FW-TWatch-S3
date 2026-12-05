#ifndef APP_ASCII_TABLE_H
#define APP_ASCII_TABLE_H

// ============================================================================
// ASCII TABLE MODULE (ASCII 0..127 + CP1251 128..255 REFERENCE & UI)
// ============================================================================

// Format ASCII character label (0..127)
void formatAsciiCharName(uint8_t code, char* outBuf, size_t bufSize) {
  if (code < 32) {
    snprintf(outBuf, bufSize, "%s", ASCII_CTRL_NAMES[code]);
  } else if (code == 32) {
    snprintf(outBuf, bufSize, "SP");
  } else if (code == 127) {
    snprintf(outBuf, bufSize, "DEL");
  } else {
    snprintf(outBuf, bufSize, "%c", (char)code);
  }
}

// Draw ASCII table screen (ASCII 0..127 + CP1251 128..255: DEC, HEX, glyph + scroll triangles)
void drawAsciiTableScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Table header
  canvas.fillRect(6, 32, 188, 16, COLOR_TOPBAR);
  canvas.drawRect(6, 32, 188, 16, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString("DEC", 16, 40);
  canvas.drawString("HEX", 72, 40);
  canvas.drawString("CHR", 136, 40);

  // Right vertical scroll bar (top and bottom triangles)
  bool canUp   = (asciiScrollOffset > 0);
  bool canDown = ((uint16_t)asciiScrollOffset + ASCII_VISIBLE_ROWS < ASCII_TOTAL_CODES);

  canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

  char pageBuf[12];
  snprintf(pageBuf, sizeof(pageBuf), "%u/32", (unsigned)(asciiScrollOffset / ASCII_VISIBLE_ROWS + 1));
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(pageBuf, 217, 136);

  // ASCII + CP1251 table rows (8 visible rows)
  canvas.setFont(&fonts::Font2);
  for (uint8_t r = 0; r < ASCII_VISIBLE_ROWS; r++) {
    uint16_t code16 = (uint16_t)asciiScrollOffset + r;
    if (code16 >= ASCII_TOTAL_CODES) break;
    uint8_t code = (uint8_t)code16;

    int16_t ry = (int16_t)(50 + r * 23);
    uint16_t rowBg = (r % 2 == 0) ? COLOR_HEX_FILL : COLOR_TOPBAR;
    canvas.fillRect(6, ry, 188, 22, rowBg);
    canvas.drawFastHLine(6, ry + 22, 188, COLOR_BG);

    char decBuf[8], hexBuf[8], chrBuf[8];
    snprintf(decBuf, sizeof(decBuf), "%3u", (unsigned)code);
    snprintf(hexBuf, sizeof(hexBuf), "0x%02X", (unsigned)code);

    canvas.setTextDatum(middle_left);
    canvas.setTextColor(COLOR_TEXT, rowBg);
    canvas.drawString(decBuf, 14, ry + 11);

    canvas.setTextColor(COLOR_ACCENT, rowBg);
    canvas.drawString(hexBuf, 66, ry + 11);

    if (code < 128) {
      formatAsciiCharName(code, chrBuf, sizeof(chrBuf));
      bool isControl = (code <= 32 || code == 127);
      canvas.setTextColor(isControl ? COLOR_WARN : COLOR_GREEN, rowBg);
      canvas.drawString(chrBuf, 136, ry + 11);
    } else if (code == 0x98) {
      canvas.setTextColor(COLOR_SUBTEXT, rowBg);
      canvas.drawString("---", 136, ry + 11);
    } else if (code == 0xA0) {
      canvas.setTextColor(COLOR_WARN, rowBg);
      canvas.drawString("NBS", 136, ry + 11);
    } else if (code == 0xAD) {
      canvas.setTextColor(COLOR_WARN, rowBg);
      canvas.drawString("SHY", 136, ry + 11);
    } else {
      drawCp1251Glyph5x7(code, 136, (int16_t)(ry + 4), COLOR_GREEN, 2);
    }
  }
}

// Handle touch tap on ASCII table screen
void handleAsciiTableScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Table scroll triangles on top-right and bottom-right (ASCII + CP1251, 0..255)
  if (x >= 196 && y >= 32 && y <= 94) {
    if (asciiScrollOffset >= ASCII_VISIBLE_ROWS) {
      asciiScrollOffset = (uint8_t)(asciiScrollOffset - ASCII_VISIBLE_ROWS);
    } else {
      asciiScrollOffset = 0;
    }
    renderCurrentScreen();
    return;
  }
  if (x >= 196 && y >= 178 && y <= 239) {
    if ((uint16_t)asciiScrollOffset + ASCII_VISIBLE_ROWS < ASCII_TOTAL_CODES) {
      uint16_t nextOff = (uint16_t)asciiScrollOffset + ASCII_VISIBLE_ROWS;
      if (nextOff > ASCII_TOTAL_CODES - ASCII_VISIBLE_ROWS) {
        nextOff = ASCII_TOTAL_CODES - ASCII_VISIBLE_ROWS;
      }
      asciiScrollOffset = (uint8_t)nextOff;
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_ASCII_TABLE_H
