#ifndef APP_FOOD_ADDITIVES_H
#define APP_FOOD_ADDITIVES_H

// ============================================================================
// FOOD E-ADDITIVES MODULE (100 E-NUMBER REFERENCE, HAZARD RATINGS & UI)
// ============================================================================

// Hazard level color for food additive
uint16_t getEAddHazardColor(uint8_t level) {
  switch (level) {
    case 0:  return COLOR_GREEN;
    case 1:  return COLOR_ACCENT;
    case 2:  return COLOR_WARN;
    default: return COLOR_RED;
  }
}

// Draw string wrapped across up to 2 lines at spaces (up to maxChars on first line)
void drawWrappedText2Lines(const char* text, int16_t x, int16_t y, uint8_t maxChars, uint16_t fg, uint16_t bg) {
  size_t len = strlen(text);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(fg, bg);
  if (len <= maxChars) {
    canvas.drawString(text, x, y);
    return;
  }
  size_t split = maxChars;
  for (size_t i = maxChars; i > 0; i--) {
    if (text[i] == ' ') {
      split = i;
      break;
    }
  }
  char line1[40];
  size_t copyLen = (split < sizeof(line1) - 1) ? split : (sizeof(line1) - 1);
  memcpy(line1, text, copyLen);
  line1[copyLen] = '\0';
  canvas.drawString(line1, x, y);

  const char* rest = text + split;
  while (*rest == ' ') rest++;
  if (*rest != '\0') {
    canvas.drawString(rest, x, y + 11);
  }
}

// Draw Food e-additives screen (E-number list + detail dialog)
void drawEAdditivesScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (eAddView == EADD_VIEW_LIST) {
    bool canUp   = (eAddScrollOffset > 0);
    bool canDown = ((uint16_t)eAddScrollOffset + EADD_VISIBLE_ROWS < EADD_COUNT);

    // Scroll-up triangle (top-right)
    canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    // Scroll-down triangle (bottom-right)
    canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

    // Current list page indicator
    uint8_t totalPages = (uint8_t)((EADD_COUNT + EADD_VISIBLE_ROWS - 1) / EADD_VISIBLE_ROWS);
    uint8_t currPage   = (uint8_t)(eAddScrollOffset / EADD_VISIBLE_ROWS + 1);
    char pgBuf[12];
    snprintf(pgBuf, sizeof(pgBuf), "%u/%u", (unsigned)currPage, (unsigned)totalPages);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(pgBuf, 217, 136);

    // 5 visible list rows (E-code + short name)
    for (uint8_t r = 0; r < EADD_VISIBLE_ROWS; r++) {
      uint16_t idx = (uint16_t)eAddScrollOffset + r;
      if (idx >= EADD_COUNT) break;
      const FoodEAdditive &item = FOOD_E_ADDITIVES[idx];
      int16_t ry = (int16_t)(34 + r * 41);
      uint16_t hazCol = getEAddHazardColor(item.hazardLevel);

      canvas.fillRoundRect(6, ry, 188, 37, 6, COLOR_HEX_FILL);
      canvas.drawRoundRect(6, ry, 188, 37, 6, COLOR_HEX_BORDER);
      // Colored vertical hazard bar on left inside card
      canvas.fillRoundRect(8, ry + 5, 4, 27, 2, hazCol);

      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
      canvas.drawString(item.code, 16, ry + 18);

      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(item.shortName, 68, ry + 18);
    }
    return;
  }

  // Food additive detail dialog
  if (eAddSelectedIdx < 0 || eAddSelectedIdx >= EADD_COUNT) return;
  const FoodEAdditive &item = FOOD_E_ADDITIVES[eAddSelectedIdx];
  uint16_t hazCol = getEAddHazardColor(item.hazardLevel);

  canvas.fillRoundRect(8, 32, 224, 152, 8, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 32, 224, 152, 8, hazCol);

  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(item.code, 16, 46);

  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(hazCol, COLOR_TOPBAR);
  canvas.drawString(EADD_HAZARD_LABELS[item.hazardLevel % 4], 224, 46);

  canvas.drawFastHLine(14, 59, 212, COLOR_HEX_BORDER);

  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("FULL NAME:", 16, 65);
  drawWrappedText2Lines(item.fullName, 16, 77, 33, COLOR_TEXT, COLOR_TOPBAR);

  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("TYPE:", 16, 104);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(item.category, 16, 116);

  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("HAZARD:", 16, 136);
  canvas.setTextColor(hazCol, COLOR_TOPBAR);
  canvas.drawString(EADD_HAZARD_LABELS[item.hazardLevel % 4], 16, 148);
  drawWrappedText2Lines(item.hazardNote, 16, 160, 33, COLOR_TEXT, COLOR_TOPBAR);

  // OK button to return to Food e-additives list
  canvas.fillRoundRect(60, 192, 120, 40, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(60, 192, 120, 40, 8, COLOR_GREEN);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 120, 212);
}

// Handle touch tap on Food e-additives screen
void handleEAdditivesScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    eAddView = EADD_VIEW_LIST;
    eAddSelectedIdx = -1;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (eAddView == EADD_VIEW_LIST) {
    // Scroll list via top-right and bottom-right triangles
    if (x >= 196 && y >= 32 && y <= 94) {
      if (eAddScrollOffset >= EADD_VISIBLE_ROWS) {
        eAddScrollOffset = (uint8_t)(eAddScrollOffset - EADD_VISIBLE_ROWS);
      } else {
        eAddScrollOffset = 0;
      }
      renderCurrentScreen();
      return;
    }
    if (x >= 196 && y >= 178 && y <= 239) {
      if ((uint16_t)eAddScrollOffset + EADD_VISIBLE_ROWS < EADD_COUNT) {
        eAddScrollOffset = (uint8_t)(eAddScrollOffset + EADD_VISIBLE_ROWS);
        if (eAddScrollOffset > EADD_COUNT - EADD_VISIBLE_ROWS) {
          eAddScrollOffset = (uint8_t)(EADD_COUNT - EADD_VISIBLE_ROWS);
        }
        renderCurrentScreen();
      }
      return;
    }

    // Tap list item -> open food additive detail dialog
    if (x >= 4 && x <= 195 && y >= 34 && y < 34 + EADD_VISIBLE_ROWS * 41) {
      uint8_t row = (uint8_t)((y - 34) / 41);
      uint16_t idx = (uint16_t)eAddScrollOffset + row;
      if (idx < EADD_COUNT) {
        eAddSelectedIdx = (int16_t)idx;
        eAddView = EADD_VIEW_DIALOG;
        renderCurrentScreen();
      }
    }
    return;
  }

  // OK button in dialog -> return to list
  if (x >= 52 && x <= 188 && y >= 186 && y <= 236) {
    eAddView = EADD_VIEW_LIST;
    eAddSelectedIdx = -1;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_FOOD_ADDITIVES_H
