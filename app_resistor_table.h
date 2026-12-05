#ifndef APP_RESISTOR_TABLE_H
#define APP_RESISTOR_TABLE_H

// ============================================================================
// RESISTOR TABLE MODULE (IEC 60062 4-BAND / 5-BAND DECODER & UI)
// ============================================================================

#define RES_COLOR_COUNT   12
#define RES_TABLE_VISIBLE 6

static const ResistorColorEntry RES_COLOR_DATA[RES_COLOR_COUNT] = {
  {"Black",   20,  20,  20,  0, "x1",    1.0,         "-"},
  {"Brown",  139,  69,  19,  1, "x10",   10.0,        "1%"},
  {"Red",    220,  38,  38,  2, "x100",  100.0,       "2%"},
  {"Orange", 249, 115,  22,  3, "x1k",   1000.0,      "-"},
  {"Yellow", 250, 204,  21,  4, "x10k",  10000.0,     "-"},
  {"Green",   34, 197,  94,  5, "x100k", 100000.0,    "0.5%"},
  {"Blue",    59, 130, 246,  6, "x1M",   1000000.0,   "0.25%"},
  {"Violet", 168,  85, 247,  7, "x10M",  10000000.0,  "0.1%"},
  {"Gray",   148, 163, 184,  8, "x100M", 100000000.0, "0.05%"},
  {"White",  248, 250, 252,  9, "x1G",   1000000000.0,"-"},
  {"Gold",   212, 175,  55, -1, "x0.1",  0.1,         "5%"},
  {"Silver", 192, 192, 192, -1, "x0.01", 0.01,        "10%"}
};

bool resistorFiveBand        = false;
uint8_t resistorBands[5]     = {2, 7, 0, 3, 10}; // 4B: Red-Violet-Orange-Gold (27 kOhm +/-5%); 5B: Red-Violet-Black-Orange-Gold (270 kOhm +/-5%)
uint8_t resistorSelectedBand = 0;
int16_t resistorTableScroll  = 0;

// Check if color index (0..11) is valid for a given band slot in 4-band or 5-band mode
bool isResistorColorValidForSlot(uint8_t colorIdx, uint8_t slot, bool fiveBand) {
  if (colorIdx >= RES_COLOR_COUNT) return false;
  uint8_t multSlot = fiveBand ? 3 : 2;
  uint8_t tolSlot  = fiveBand ? 4 : 3;
  if (slot < multSlot) {
    // Significant digit band (0..9 only, non-zero preferred for B1 though 0 is allowed on B2/B3)
    if (RES_COLOR_DATA[colorIdx].digit < 0) return false;
    if (slot == 0 && colorIdx == 0) return false; // 1st band is non-zero (1..9)
    return true;
  }
  if (slot == multSlot) return true; // All 12 colors have IEC 60062 multipliers
  if (slot == tolSlot) {
    return (RES_COLOR_DATA[colorIdx].tolLabel[0] != '-');
  }
  return false;
}

// Format decoded resistor value (Ohms / kOhm / MOhm / GOhm) + tolerance into pure ASCII string
void formatResistorValue(char* outBuf, size_t outSize) {
  double sig = 0.0;
  uint8_t multIdx = resistorBands[3];
  uint8_t tolIdx  = resistorBands[4];
  if (multIdx >= RES_COLOR_COUNT) multIdx = 0;
  if (tolIdx >= RES_COLOR_COUNT) tolIdx = 10;

  int d1 = RES_COLOR_DATA[resistorBands[0]].digit;
  int d2 = RES_COLOR_DATA[resistorBands[1]].digit;
  int d3 = RES_COLOR_DATA[resistorBands[2]].digit;
  if (d1 < 0) d1 = 1;
  if (d2 < 0) d2 = 0;
  if (d3 < 0) d3 = 0;

  if (resistorFiveBand) {
    sig = (double)(d1 * 100 + d2 * 10 + d3);
  } else {
    sig = (double)(d1 * 10 + d2);
  }

  double ohms = sig * RES_COLOR_DATA[multIdx].multValue;
  const char* unit = "Ohm";
  double scaled = ohms;
  if (ohms >= 1e9) {
    scaled = ohms / 1e9;
    unit = "GOhm";
  } else if (ohms >= 1e6) {
    scaled = ohms / 1e6;
    unit = "MOhm";
  } else if (ohms >= 1e3) {
    scaled = ohms / 1e3;
    unit = "kOhm";
  }

  char numBuf[16];
  if (fabs(scaled - round(scaled)) < 0.005) {
    snprintf(numBuf, sizeof(numBuf), "%.0f", round(scaled));
  } else if (fabs(scaled * 10.0 - round(scaled * 10.0)) < 0.05) {
    snprintf(numBuf, sizeof(numBuf), "%.1f", scaled);
  } else {
    snprintf(numBuf, sizeof(numBuf), "%.2f", scaled);
  }
  const char* tolStr = RES_COLOR_DATA[tolIdx].tolLabel;
  if (tolStr[0] == '-') tolStr = "5%";
  snprintf(outBuf, outSize, "%s %s +/-%s", numBuf, unit, tolStr);
}

// Top-right 4B / 5B toggle button for Resistor table
void drawTopRightResistorModeIcon() {
  uint16_t bordCol = resistorFiveBand ? COLOR_GREEN : COLOR_ACCENT;
  canvas.fillRoundRect(202, 2, 34, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(202, 2, 34, 24, 6, bordCol);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(bordCol, COLOR_HEX_FILL);
  canvas.drawString(resistorFiveBand ? "5B" : "4B", 219, 14);
}

// Render Resistor color code table & interactive 4-band/5-band decoder (SCREEN_RESISTOR_TABLE)
void drawResistorTableScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightResistorModeIcon();

  // Top interactive resistor diagram + live resistance readout (y = 31..89)
  canvas.fillRoundRect(6, 31, 228, 58, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 58, 5, resistorFiveBand ? COLOR_GREEN : COLOR_ACCENT);

  char valBuf[32];
  formatResistorValue(valBuf, sizeof(valBuf));

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(resistorFiveBand ? "5-Band IEC" : "4-Band IEC", 11, 34);
  canvas.setTextDatum(top_right);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString(valBuf, 229, 34);

  // Axial metallic leads and resistor ceramic body (y = 48..68)
  canvas.fillRect(16, 56, 30, 4, COLOR_SUBTEXT);
  canvas.fillRect(194, 56, 30, 4, COLOR_SUBTEXT);
  uint16_t bodyCol = resistorFiveBand ? 0x3C79 : 0xD5B1; // Blue metal-film (5B) vs Tan carbon-film (4B)
  canvas.fillRoundRect(46, 48, 148, 20, 6, bodyCol);
  canvas.drawRoundRect(46, 48, 148, 20, 6, COLOR_TEXT);

  uint8_t bandCount = resistorFiveBand ? 5 : 4;
  if (resistorSelectedBand >= bandCount) resistorSelectedBand = 0;

  static const int16_t BAND4_X[4] = {64, 90, 116, 162};
  static const int16_t BAND5_X[5] = {58, 80, 102, 124, 166};
  static const char* BAND4_LBL[4] = {"B1", "B2", "Mul", "Tol"};
  static const char* BAND5_LBL[5] = {"B1", "B2", "B3", "Mul", "Tol"};

  for (uint8_t b = 0; b < bandCount; b++) {
    int16_t bx = resistorFiveBand ? BAND5_X[b] : BAND4_X[b];
    uint8_t cIdx = resistorFiveBand ? resistorBands[b] : ((b < 2) ? resistorBands[b] : resistorBands[b + 1]);
    if (cIdx >= RES_COLOR_COUNT) cIdx = 0;
    uint16_t bCol = colorRgb888To565(RES_COLOR_DATA[cIdx].r, RES_COLOR_DATA[cIdx].g, RES_COLOR_DATA[cIdx].b);
    canvas.fillRect(bx, 49, 12, 18, bCol);
    if (b == resistorSelectedBand) {
      canvas.drawRect(bx - 1, 47, 14, 22, COLOR_WARN);
    }

    // Band selector chip below resistor body (y = 71..86)
    int16_t chipW = resistorFiveBand ? 40 : 50;
    int16_t chipX = resistorFiveBand ? (int16_t)(12 + b * 44) : (int16_t)(12 + b * 55);
    bool sel = (b == resistorSelectedBand);
    uint16_t cFill = sel ? COLOR_HEX_ACTIVE : COLOR_BG;
    uint16_t cBord = sel ? COLOR_WARN : COLOR_HEX_BORDER;
    uint16_t cTxt  = sel ? COLOR_WARN : COLOR_SUBTEXT;
    canvas.fillRoundRect(chipX, 71, chipW, 15, 3, cFill);
    canvas.drawRoundRect(chipX, 71, chipW, 15, 3, cBord);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(cTxt, cFill);
    canvas.drawString(resistorFiveBand ? BAND5_LBL[b] : BAND4_LBL[b], chipX + chipW / 2, 78);
  }

  // Table column header (y = 92..104)
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("Color", 10, 98);
  canvas.drawString(resistorFiveBand ? "D1-3" : "D1-2", 86, 98);
  canvas.drawString("Mult", 124, 98);
  canvas.drawString("Tol", 172, 98);

  // Currently selected band's assigned color index
  uint8_t activeColorIdx = resistorFiveBand
    ? resistorBands[resistorSelectedBand]
    : ((resistorSelectedBand < 2) ? resistorBands[resistorSelectedBand] : resistorBands[resistorSelectedBand + 1]);

  // 6 visible IEC 60062 color rows (y = 107..233, height 20, stride 21)
  for (int16_t r = 0; r < RES_TABLE_VISIBLE; r++) {
    int16_t idx = (int16_t)(resistorTableScroll + r);
    if (idx >= RES_COLOR_COUNT) break;
    const ResistorColorEntry& e = RES_COLOR_DATA[idx];
    int16_t ry = (int16_t)(107 + r * 21);
    bool isAssigned = (idx == (int16_t)activeColorIdx);
    bool validForSlot = isResistorColorValidForSlot((uint8_t)idx, resistorSelectedBand, resistorFiveBand);
    uint16_t rFill = isAssigned ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t rBord = isAssigned ? COLOR_WARN : COLOR_HEX_BORDER;

    canvas.fillRoundRect(6, ry, 197, 19, 3, rFill);
    canvas.drawRoundRect(6, ry, 197, 19, 3, rBord);

    uint16_t swCol = colorRgb888To565(e.r, e.g, e.b);
    canvas.fillRoundRect(9, ry + 3, 14, 13, 2, swCol);
    canvas.drawRoundRect(9, ry + 3, 14, 13, 2, COLOR_SUBTEXT);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(validForSlot ? COLOR_TEXT : COLOR_SUBTEXT, rFill);
    canvas.drawString(e.name, 27, ry + 10);

    char digBuf[4];
    if (e.digit >= 0) {
      snprintf(digBuf, sizeof(digBuf), "%d", (int)e.digit);
    } else {
      snprintf(digBuf, sizeof(digBuf), "-");
    }
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(COLOR_ACCENT, rFill);
    canvas.drawString(digBuf, 98, ry + 10);
    canvas.setTextColor(COLOR_TEXT, rFill);
    canvas.drawString(e.multLabel, 142, ry + 10);
    canvas.setTextColor(e.tolLabel[0] != '-' ? COLOR_GREEN : COLOR_SUBTEXT, rFill);
    canvas.drawString(e.tolLabel, 184, ry + 10);
  }

  // Right scrollbar with Up / Down triangles (x = 207..235, y = 107..232)
  bool canUp = (resistorTableScroll > 0);
  bool canDn = (resistorTableScroll + RES_TABLE_VISIBLE < RES_COLOR_COUNT);
  canvas.fillRoundRect(207, 107, 28, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(207, 107, 28, 36, 5, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(221, 117, 213, 133, 229, 133, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(217, 148, 8, 42, 3, COLOR_TOPBAR);
  int16_t maxScroll = RES_COLOR_COUNT - RES_TABLE_VISIBLE;
  int16_t thumbH = 18;
  int16_t thumbY = (maxScroll > 0) ? (int16_t)(148 + ((int32_t)resistorTableScroll * (42 - thumbH)) / maxScroll) : 148;
  canvas.fillRoundRect(217, thumbY, 8, thumbH, 3, COLOR_ACCENT);

  canvas.fillRoundRect(207, 196, 28, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(207, 196, 28, 36, 5, canDn ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(221, 222, 213, 206, 229, 206, canDn ? COLOR_ACCENT : COLOR_SUBTEXT);
}

void handleResistorTableScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right 4B / 5B toggle button
  if (x >= 196 && y <= 34) {
    resistorFiveBand = !resistorFiveBand;
    if (!resistorFiveBand && resistorSelectedBand >= 4) {
      resistorSelectedBand = 3;
    }
    renderCurrentScreen();
    return;
  }
  // Band selector tap on resistor card (y = 46..89)
  if (y >= 46 && y <= 89 && x >= 10 && x <= 230) {
    if (resistorFiveBand) {
      int8_t b = constrain((int8_t)((x - 12) / 44), (int8_t)0, (int8_t)4);
      resistorSelectedBand = (uint8_t)b;
    } else {
      int8_t b = constrain((int8_t)((x - 12) / 55), (int8_t)0, (int8_t)3);
      resistorSelectedBand = (uint8_t)b;
    }
    renderCurrentScreen();
    return;
  }
  // Right scrollbar Up / Down buttons
  if (x >= 204 && y >= 105 && y <= 148) {
    if (resistorTableScroll > 0) {
      resistorTableScroll -= 3;
      if (resistorTableScroll < 0) resistorTableScroll = 0;
      renderCurrentScreen();
    }
    return;
  }
  if (x >= 204 && y >= 192 && y <= 239) {
    int16_t maxScroll = RES_COLOR_COUNT - RES_TABLE_VISIBLE;
    if (resistorTableScroll < maxScroll) {
      resistorTableScroll += 3;
      if (resistorTableScroll > maxScroll) resistorTableScroll = maxScroll;
      renderCurrentScreen();
    }
    return;
  }
  // Table row tap -> assign color to selected resistor band if valid per IEC 60062
  if (x >= 6 && x <= 203 && y >= 107 && y < 107 + RES_TABLE_VISIBLE * 21) {
    int16_t row = (int16_t)((y - 107) / 21);
    int16_t idx = (int16_t)(resistorTableScroll + row);
    if (idx >= 0 && idx < RES_COLOR_COUNT &&
        isResistorColorValidForSlot((uint8_t)idx, resistorSelectedBand, resistorFiveBand)) {
      if (resistorFiveBand) {
        resistorBands[resistorSelectedBand] = (uint8_t)idx;
      } else {
        uint8_t storageSlot = (resistorSelectedBand < 2) ? resistorSelectedBand : (uint8_t)(resistorSelectedBand + 1);
        resistorBands[storageSlot] = (uint8_t)idx;
      }
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_RESISTOR_TABLE_H
