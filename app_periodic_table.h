#ifndef APP_PERIODIC_TABLE_H
#define APP_PERIODIC_TABLE_H

// ============================================================================
// PERIODIC TABLE MODULE (118 ELEMENTS, 4 PAGES, ELEMENT DETAIL DIALOG & UI)
// ============================================================================

// Chemical element category color (RGB565)
uint16_t getPeriodicCategoryColor(uint8_t cat) {
  switch (cat) {
    case 0:  return COLOR_GREEN;   // Nonmetal
    case 1:  return 0x07FF;        // Noble gas (cyan)
    case 2:  return COLOR_RED;     // Alkali metal
    case 3:  return COLOR_WARN;    // Alkaline earth
    case 4:  return 0x05F7;        // Metalloid (teal)
    case 5:  return 0xFFE0;        // Halogen (yellow)
    case 6:  return COLOR_ACCENT;  // Transition metal
    case 7:  return 0x7BEF;        // Post-transition (light steel)
    case 8:  return 0xFD20;        // Lanthanide (orange)
    default: return 0xF81F;        // Actinide (magenta)
  }
}

// Periodic table page switch button in top-right corner (1/4 .. 4/4)
void drawTopRightPeriodicPageIcon(uint8_t page) {
  uint16_t bordCol = (page == 3) ? 0xF81F : ((page == 0) ? COLOR_ACCENT : COLOR_WARN);
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, bordCol);
  char pBuf[8];
  snprintf(pBuf, sizeof(pBuf), "%u/%u", (unsigned)(page + 1), (unsigned)PERIODIC_PAGE_COUNT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(bordCol, COLOR_HEX_FILL);
  canvas.drawString(pBuf, 220, 14);
}

// Compute element cell coordinates on the given Periodic table page (false if not on page)
bool getPeriodicElementSlot(uint8_t idx, uint8_t page, int16_t &rx, int16_t &ry, int16_t &rw, int16_t &rh) {
  if (idx >= PERIODIC_ELEMENT_COUNT) return false;
  const PeriodicElement &el = PERIODIC_ELEMENTS[idx];
  if (page <= 2) {
    uint8_t gStart = (uint8_t)(page * 6 + 1);
    uint8_t gEnd   = (uint8_t)(gStart + 5);
    int8_t row = -1;
    int8_t col = -1;
    if (el.period >= 1 && el.period <= 7 && el.group >= gStart && el.group <= gEnd) {
      row = (int8_t)(el.period - 1);
      col = (int8_t)(el.group - gStart);
    } else if (page == 0 && el.atomicNumber == 57) {
      row = 5;
      col = 2;
    } else if (page == 0 && el.atomicNumber == 89) {
      row = 6;
      col = 2;
    }
    if (row >= 0 && col >= 0) {
      rx = (int16_t)(16 + col * 37);
      ry = (int16_t)(54 + row * 26);
      rw = 35;
      rh = 24;
      return true;
    }
    return false;
  }

  // Page 4 (page == 3): lanthanides (57-71) and actinides (89-103)
  if (el.period == 8) {
    uint8_t pos = (uint8_t)(el.group - 1);
    rx = (int16_t)(6 + (pos % 5) * 46);
    ry = (int16_t)(52 + (pos / 5) * 27);
    rw = 44;
    rh = 25;
    return true;
  } else if (el.period == 9) {
    uint8_t pos = (uint8_t)(el.group - 1);
    rx = (int16_t)(6 + (pos % 5) * 46);
    ry = (int16_t)(148 + (pos / 5) * 27);
    rw = 44;
    rh = 25;
    return true;
  }
  return false;
}

// Draw Periodic table screen (4 pages of periodic table + element detail dialog)
void drawPeriodicTableScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (periodicView == PERIODIC_VIEW_TABLE) {
    drawTopRightPeriodicPageIcon(periodicPage);

    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString(PERIODIC_PAGE_TITLES[periodicPage % PERIODIC_PAGE_COUNT], 120, 31);

    if (periodicPage <= 2) {
      // Group number headers (top) and period headers (left)
      uint8_t gStart = (uint8_t)(periodicPage * 6 + 1);
      canvas.setTextDatum(middle_center);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      for (uint8_t c = 0; c < 6; c++) {
        char gBuf[4];
        snprintf(gBuf, sizeof(gBuf), "%u", (unsigned)(gStart + c));
        canvas.drawString(gBuf, 16 + c * 37 + 17, 46);
      }
      for (uint8_t r = 0; r < 7; r++) {
        char pBuf[4];
        snprintf(pBuf, sizeof(pBuf), "%u", (unsigned)(r + 1));
        canvas.drawString(pBuf, 7, 54 + r * 26 + 12);
      }
    } else {
      canvas.setTextDatum(top_left);
      canvas.setTextColor(0xFD20, COLOR_BG);
      canvas.drawString("Lanthanides (57-71)", 8, 42);
      canvas.setTextColor(0xF81F, COLOR_BG);
      canvas.drawString("Actinides (89-103)", 8, 138);
    }

    // Chemical element cells on current page
    for (uint8_t i = 0; i < PERIODIC_ELEMENT_COUNT; i++) {
      int16_t bx, by, bw, bh;
      if (!getPeriodicElementSlot(i, periodicPage, bx, by, bw, bh)) continue;

      const PeriodicElement &el = PERIODIC_ELEMENTS[i];
      uint16_t catCol = getPeriodicCategoryColor(el.category);
      canvas.fillRoundRect(bx, by, bw, bh, 3, COLOR_HEX_FILL);
      canvas.drawRoundRect(bx, by, bw, bh, 3, catCol);

      char zBuf[6];
      snprintf(zBuf, sizeof(zBuf), "%u", (unsigned)el.atomicNumber);
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(zBuf, bx + 2, by + 2);

      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(el.symbol, bx + bw / 2 + 2, by + bh / 2 + 4);
    }
    return;
  }

  // Element detail dialog with basic properties
  if (periodicSelectedIdx < 0 || periodicSelectedIdx >= PERIODIC_ELEMENT_COUNT) return;
  const PeriodicElement &el = PERIODIC_ELEMENTS[periodicSelectedIdx];
  uint16_t catCol = getPeriodicCategoryColor(el.category);

  canvas.fillRoundRect(8, 32, 224, 152, 8, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 32, 224, 152, 8, catCol);

  // Symbol and atomic number badge at top-left
  canvas.fillRoundRect(15, 38, 46, 38, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(15, 38, 46, 38, 6, catCol);
  char zBuf[8];
  snprintf(zBuf, sizeof(zBuf), "%u", (unsigned)el.atomicNumber);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(catCol, COLOR_HEX_FILL);
  canvas.drawString(zBuf, 19, 41);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(el.symbol, 38, 62);

  // Element name and category to the right of symbol
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(el.name, 68, 41);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(catCol, COLOR_TOPBAR);
  canvas.drawString(PERIODIC_CATEGORIES[el.category % 10], 68, 63);

  canvas.drawFastHLine(14, 82, 212, COLOR_HEX_BORDER);

  // Key physical/chemical properties (atomic number, mass, STP density, MP and BP in deg C)
  char valBuf[32];
  const int16_t rowYs[5] = {91, 109, 127, 145, 163};
  const char* rowLabels[5] = {
    "Atomic num:",
    "Atomic mass:",
    "Density (STP):",
    "Melting pt:",
    "Boiling pt:"
  };

  for (uint8_t r = 0; r < 5; r++) {
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString(rowLabels[r], 16, rowYs[r]);

    bool isTempRow = (r == 3 || r == 4);
    bool isNA = false;
    if (r == 0) {
      snprintf(valBuf, sizeof(valBuf), "%u", (unsigned)el.atomicNumber);
    } else if (r == 1) {
      snprintf(valBuf, sizeof(valBuf), "%s u", el.mass);
    } else if (r == 2) {
      if (strcmp(el.density, "N/A") == 0) {
        snprintf(valBuf, sizeof(valBuf), "N/A");
        isNA = true;
      } else {
        snprintf(valBuf, sizeof(valBuf), "%s g/cm3", el.density);
      }
    } else if (r == 3) {
      if (strcmp(el.meltC, "N/A") == 0) {
        snprintf(valBuf, sizeof(valBuf), "N/A");
        isNA = true;
      } else {
        snprintf(valBuf, sizeof(valBuf), "%s  C", el.meltC);
      }
    } else {
      if (strcmp(el.boilC, "N/A") == 0) {
        snprintf(valBuf, sizeof(valBuf), "N/A");
        isNA = true;
      } else {
        snprintf(valBuf, sizeof(valBuf), "%s  C", el.boilC);
      }
    }

    canvas.setTextDatum(middle_right);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(isNA ? COLOR_SUBTEXT : COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(valBuf, 224, rowYs[r]);
    if (isTempRow && !isNA) {
      // Degree circle before letter "C"
      canvas.drawCircle(214, rowYs[r] - 2, 1, COLOR_TEXT);
    }
  }

  // OK button to return to Periodic table
  canvas.fillRoundRect(60, 192, 120, 40, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(60, 192, 120, 40, 8, COLOR_GREEN);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 120, 212);
}

// Handle touch tap on Periodic table screen
void handlePeriodicTableScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    periodicView = PERIODIC_VIEW_TABLE;
    periodicSelectedIdx = -1;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (periodicView == PERIODIC_VIEW_TABLE) {
    // Top-right button -> cycle Periodic table pages
    if (x >= 196 && y <= 34) {
      periodicPage = (uint8_t)((periodicPage + 1) % PERIODIC_PAGE_COUNT);
      renderCurrentScreen();
      return;
    }

    // Tap chemical element -> open properties dialog
    for (uint8_t i = 0; i < PERIODIC_ELEMENT_COUNT; i++) {
      int16_t bx, by, bw, bh;
      if (!getPeriodicElementSlot(i, periodicPage, bx, by, bw, bh)) continue;
      if (x >= bx && x <= bx + bw && y >= by && y <= by + bh) {
        periodicSelectedIdx = (int16_t)i;
        periodicView = PERIODIC_VIEW_DIALOG;
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  // OK button in dialog -> return to Periodic table
  if (x >= 52 && x <= 188 && y >= 186 && y <= 236) {
    periodicView = PERIODIC_VIEW_TABLE;
    periodicSelectedIdx = -1;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_PERIODIC_TABLE_H
