#ifndef APP_MORSE_CODE_H
#define APP_MORSE_CODE_H

// ============================================================================
// MORSE CODE MODULE (EN + RU + DIGITS + SYM REFERENCE TABLE & CW AUDIO PLAYER)
// ============================================================================

// Start playing a single Morse code entry from MORSE_TABLE[]
void startMorsePlayback(uint8_t idx) {
  if (idx >= MORSE_TOTAL_COUNT) return;
  if (sosActive) stopSosSignal();
  morsePlayingIdx  = (int8_t)idx;
  morsePlayElemIdx = 0;
  morsePlayToneOn  = true;
  const char* code = MORSE_TABLE[idx].code;
  uint32_t dur     = (code[0] == '-') ? (MORSE_UNIT_MS * 3UL) : MORSE_UNIT_MS;
  morsePlayNextMs  = millis() + dur;
  startCwToneAudio(800.0f, 0.72f);
  cwToneGateOn = true;
}

void stopMorsePlayback() {
  morsePlayingIdx  = -1;
  morsePlayElemIdx = 0;
  morsePlayToneOn  = false;
  cwToneGateOn     = false;
  stopCwToneAudio();
}

void updateMorsePlayback() {
  if (morsePlayingIdx < 0 || morsePlayingIdx >= MORSE_TOTAL_COUNT) return;
  uint32_t now = millis();
  if ((int32_t)(now - morsePlayNextMs) < 0) return;

  const char* code = MORSE_TABLE[morsePlayingIdx].code;
  uint8_t len      = (uint8_t)strlen(code);

  if (morsePlayToneOn) {
    // Finished current dot/dash; enter intra-character silence gap or stop
    cwToneGateOn    = false;
    morsePlayToneOn = false;
    if (morsePlayElemIdx + 1 < len) {
      morsePlayNextMs = now + MORSE_UNIT_MS;
      renderCurrentScreen();
    } else {
      stopMorsePlayback();
      renderCurrentScreen();
    }
  } else {
    // Finished silence gap; play next dot or dash
    morsePlayElemIdx++;
    if (morsePlayElemIdx < len) {
      morsePlayToneOn = true;
      cwToneGateOn    = true;
      uint32_t dur    = (code[morsePlayElemIdx] == '-') ? (MORSE_UNIT_MS * 3UL) : MORSE_UNIT_MS;
      morsePlayNextMs = now + dur;
      renderCurrentScreen();
    } else {
      stopMorsePlayback();
      renderCurrentScreen();
    }
  }
}

// Draw Morse code table screen (analogous to ASCII table: EN + RU + Digits + Punctuation, tap row to play)
void drawMorseCodeScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right quick section jump button (EN -> RU -> 0-9 -> SYM -> EN)
  const char* nextSecLbl = "RU";
  if (morseScrollOffset >= MORSE_SYM_OFFSET) {
    nextSecLbl = "EN";
  } else if (morseScrollOffset >= MORSE_NUM_OFFSET) {
    nextSecLbl = "SYM";
  } else if (morseScrollOffset >= MORSE_EN_COUNT) {
    nextSecLbl = "0-9";
  }
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(nextSecLbl, 217, 15);

  // Table header
  canvas.fillRect(6, 32, 188, 16, COLOR_TOPBAR);
  canvas.drawRect(6, 32, 188, 16, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString("CHR", 12, 40);
  canvas.drawString("CAT", 46, 40);
  canvas.drawString("MORSE (TAP)", 82, 40);

  // Right vertical scroll bar (top and bottom triangles, analogous to ASCII table)
  bool canUp   = (morseScrollOffset > 0);
  bool canDown = ((uint16_t)morseScrollOffset + MORSE_VISIBLE_ROWS < MORSE_TOTAL_COUNT);

  canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

  uint8_t totalPages = (uint8_t)((MORSE_TOTAL_COUNT + MORSE_VISIBLE_ROWS - 1) / MORSE_VISIBLE_ROWS);
  uint8_t curPage    = (uint8_t)(morseScrollOffset / MORSE_VISIBLE_ROWS + 1);
  if (curPage > totalPages) curPage = totalPages;
  char pageBuf[12];
  snprintf(pageBuf, sizeof(pageBuf), "%u/%u", (unsigned)curPage, (unsigned)totalPages);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(pageBuf, 217, 136);

  // 7 visible table rows (y = 50 + r * 26, height 24 px each)
  for (uint8_t r = 0; r < MORSE_VISIBLE_ROWS; r++) {
    uint8_t idx = (uint8_t)(morseScrollOffset + r);
    if (idx >= MORSE_TOTAL_COUNT) break;
    const MorseCodeEntry& entry = MORSE_TABLE[idx];
    bool isPlaying = (morsePlayingIdx == (int8_t)idx);

    int16_t ry = (int16_t)(50 + r * 26);
    uint16_t rowBg = isPlaying ? COLOR_HEX_ACTIVE : ((r % 2 == 0) ? COLOR_HEX_FILL : COLOR_TOPBAR);
    canvas.fillRect(6, ry, 188, 24, rowBg);
    if (isPlaying) {
      canvas.drawRect(6, ry, 188, 24, COLOR_ACCENT);
    } else {
      canvas.drawFastHLine(6, ry + 24, 188, COLOR_BG);
    }

    // Column 1: Glyph (ASCII Font2 for EN/Digits/Punctuation, CP1251 5x7 bitmap for RU)
    uint16_t chrCol = isPlaying ? COLOR_WARN : COLOR_GREEN;
    if (entry.isRu != 1) {
      char chBuf[2] = {(char)entry.cp1251, '\0'};
      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(chrCol, rowBg);
      canvas.drawString(chBuf, 14, ry + 12);
    } else {
      drawCp1251Glyph5x7(entry.cp1251, 14, (int16_t)(ry + 5), chrCol, 2);
    }

    // Column 2: Category tag (EN / RU / 0-9 / SYM)
    const char* tagStr = "EN";
    uint16_t tagCol    = COLOR_ACCENT;
    if (entry.isRu == 1) {
      tagStr = "RU";
      tagCol = COLOR_WARN;
    } else if (entry.isRu == 2) {
      tagStr = "0-9";
      tagCol = COLOR_GREEN;
    } else if (entry.isRu == 3) {
      tagStr = "SYM";
      tagCol = 0xF81F;
    }
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(tagCol, rowBg);
    canvas.drawString(tagStr, 46, ry + 12);

    // Column 3: Graphical Morse dots and dashes (highlights active sounding element)
    int16_t mx = 80;
    int16_t my = (int16_t)(ry + 12);
    for (uint8_t c = 0; entry.code[c] != '\0'; c++) {
      bool elemLit = (isPlaying && morsePlayToneOn && c == morsePlayElemIdx);
      uint16_t symCol = elemLit ? 0xFFE0 : (isPlaying ? COLOR_ACCENT : COLOR_TEXT);
      if (entry.code[c] == '-') {
        canvas.fillRoundRect(mx, my - 3, 14, 6, 2, symCol);
        mx += 18;
      } else {
        canvas.fillCircle(mx + 3, my, 3, symCol);
        mx += 10;
      }
    }
  }
}

void handleMorseCodeScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop Morse playback and exit to main menu
  if (x <= 44 && y <= 34) {
    stopMorsePlayback();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right quick section jump button (EN -> RU -> 0-9 -> SYM -> EN)
  if (x >= 194 && y <= 32) {
    if (morseScrollOffset >= MORSE_SYM_OFFSET) {
      morseScrollOffset = 0;
    } else if (morseScrollOffset >= MORSE_NUM_OFFSET) {
      morseScrollOffset = MORSE_SYM_OFFSET;
    } else if (morseScrollOffset >= MORSE_EN_COUNT) {
      morseScrollOffset = MORSE_NUM_OFFSET;
    } else {
      morseScrollOffset = MORSE_EN_COUNT;
    }
    renderCurrentScreen();
    return;
  }
  // Right UP scroll triangle
  if (x >= 196 && y >= 32 && y <= 94) {
    if (morseScrollOffset >= MORSE_VISIBLE_ROWS) {
      morseScrollOffset = (uint8_t)(morseScrollOffset - MORSE_VISIBLE_ROWS);
    } else {
      morseScrollOffset = 0;
    }
    renderCurrentScreen();
    return;
  }
  // Right DOWN scroll triangle
  if (x >= 196 && y >= 178 && y <= 239) {
    uint8_t maxOff = (MORSE_TOTAL_COUNT > MORSE_VISIBLE_ROWS)
                       ? (uint8_t)(MORSE_TOTAL_COUNT - MORSE_VISIBLE_ROWS)
                       : 0;
    if ((uint16_t)morseScrollOffset + MORSE_VISIBLE_ROWS <= maxOff) {
      morseScrollOffset = (uint8_t)(morseScrollOffset + MORSE_VISIBLE_ROWS);
    } else {
      morseScrollOffset = maxOff;
    }
    renderCurrentScreen();
    return;
  }
  // Tap any visible table row (x = 6..194, y = 50..232) -> play its Morse code
  if (x >= 6 && x <= 194 && y >= 50 && y < 50 + MORSE_VISIBLE_ROWS * 26) {
    uint8_t row = (uint8_t)((y - 50) / 26);
    uint8_t idx = (uint8_t)(morseScrollOffset + row);
    if (idx < MORSE_TOTAL_COUNT) {
      startMorsePlayback(idx);
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_MORSE_CODE_H
