#ifndef APP_CALC_H
#define APP_CALC_H

// ============================================================================
// CALCULATOR MODULE (SCREEN_CALC): 5-PAGE SCIENTIFIC CALC & BASE CONVERTER
// Included from VRXFILE-FW-TWatch-S3.ino after shared globals and UI helpers.
// ============================================================================

// Button labels for calculator page 1
const char* CALC_PAGE1_LABELS[5][4] = {
  {"C", "+/-", "%", "/"},
  {"7", "8",   "9", "*"},
  {"4", "5",   "6", "-"},
  {"1", "2",   "3", "+"},
  {"0", "",    ".", "="}
};

// 16 button labels for calculator page 2 (includes |x| and rnd)
const char* CALC_PAGE2_LABELS[16] = {
  "n!",  "sqrt",  "ln",   "lg",
  "e^x", "2^x",   "10^x", "1/x",
  "x^2", "log_y", "x^y",  "x^1/y",
  "pi",  "e",     "|x|",  "rnd"
};

// 14 button labels for calculator page 3 (trigonometric and hyperbolic functions)
const char* CALC_PAGE3_LABELS[14] = {
  "sin",  "cos",  "tan",  "cot",
  "asin", "acos", "atan", "acot",
  "sinh", "cosh", "tanh", "coth",
  "sech", "csch"
};

// 6 button labels for calculator page 4 (inverse hyperbolic functions)
const char* CALC_PAGE4_LABELS[6] = {
  "asinh", "acosh",
  "atanh", "acoth",
  "asech", "acsch"
};

// Base selector and 5x4 keypad for calculator page 5 (number base converter with fractional support)
const uint8_t CALC_PAGE5_BASE_VALS[4] = {2, 8, 10, 16};
const char* CALC_PAGE5_BASE_LABELS[4] = {"BIN", "OCT", "DEC", "HEX"};
const char* CALC_PAGE5_KEYS[5][4] = {
  {"A", "B", "C",   "D"},
  {"7", "8", "9",   "E"},
  {"4", "5", "6",   "F"},
  {"1", "2", "3",   "DEL"},
  {"0", ".", "+/-", "CLR"}
};

// Letter F icon in top-right corner to cycle 5 calculator pages
void drawTopRightFuncIcon(bool active) {
  uint16_t borderCol = COLOR_ACCENT;
  uint16_t textCol   = COLOR_TEXT;
  const char* label  = "F";
  if (active) {
    if (calcPage == 1) {
      borderCol = COLOR_WARN;
      textCol   = COLOR_WARN;
      label     = "F2";
    } else if (calcPage == 2) {
      borderCol = COLOR_GREEN;
      textCol   = COLOR_GREEN;
      label     = "F3";
    } else if (calcPage == 3) {
      borderCol = 0xF81F;
      textCol   = 0xF81F;
      label     = "F4";
    } else {
      borderCol = 0xFD20;
      textCol   = 0xFD20;
      label     = "F5";
    }
  }

  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(textCol, COLOR_HEX_FILL);
  canvas.drawString(label, 220, 14);
}

bool isCalcBaseKeyAllowed(const char* key, uint8_t base) {
  if (key == NULL || key[0] == '\0') return false;
  if (strcmp(key, ".") == 0 || strcmp(key, "+/-") == 0 ||
      strcmp(key, "DEL") == 0 || strcmp(key, "CLR") == 0) {
    return true;
  }
  if (key[1] == '\0') {
    int8_t d = -1;
    if (key[0] >= '0' && key[0] <= '9') d = (int8_t)(key[0] - '0');
    else if (key[0] >= 'A' && key[0] <= 'F') d = (int8_t)(10 + (key[0] - 'A'));
    return (d >= 0 && d < (int8_t)base);
  }
  return false;
}

// Vector rendering of mathematical symbols for calculator page 2 buttons
void drawCalcMathSymbol(int8_t funcIndex, int16_t cx, int16_t cy) {
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);

  if (funcIndex == 1) {
    // Square root symbol: sqrt(x)
    canvas.drawLine(cx - 12, cy + 1, cx - 9,  cy + 1, COLOR_TEXT);
    canvas.drawLine(cx - 9,  cy + 1, cx - 6,  cy + 7, COLOR_TEXT);
    canvas.drawLine(cx - 6,  cy + 7, cx - 2,  cy - 7, COLOR_TEXT);
    canvas.drawLine(cx - 5,  cy + 7, cx - 1,  cy - 7, COLOR_TEXT);
    canvas.drawLine(cx - 2,  cy - 7, cx + 11, cy - 7, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.drawString("x", cx + 5, cy + 2);
  } else if (funcIndex == 4) {
    // Exponential symbol: e^x
    canvas.setFont(&fonts::Font2);
    canvas.drawString("e", cx - 4, cy + 2);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("x", cx + 6, cy - 5);
  } else if (funcIndex == 5) {
    // Power of two symbol: 2^x
    canvas.setFont(&fonts::Font2);
    canvas.drawString("2", cx - 4, cy + 2);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("x", cx + 6, cy - 5);
  } else if (funcIndex == 6) {
    // Power of ten symbol: 10^x
    canvas.setFont(&fonts::Font2);
    canvas.drawString("10", cx - 5, cy + 2);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("x", cx + 10, cy - 5);
  } else if (funcIndex == 8) {
    // Square symbol: x^2
    canvas.setFont(&fonts::Font2);
    canvas.drawString("x", cx - 4, cy + 2);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("2", cx + 6, cy - 5);
  } else if (funcIndex == 9) {
    // Arbitrary-base logarithm symbol: log_y(x)
    canvas.setFont(&fonts::Font2);
    canvas.drawString("log", cx - 9, cy - 1);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("y", cx + 6, cy + 7);
    canvas.setFont(&fonts::Font2);
    canvas.drawString("x", cx + 15, cy - 1);
  } else if (funcIndex == 10) {
    // Arbitrary power symbol: x^y
    canvas.setFont(&fonts::Font2);
    canvas.drawString("x", cx - 4, cy + 2);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("y", cx + 6, cy - 5);
  } else if (funcIndex == 11) {
    // Arbitrary root symbol: y-th root of x
    canvas.setFont(&fonts::Font0);
    canvas.drawString("y", cx - 11, cy - 5);
    canvas.drawLine(cx - 11, cy + 2, cx - 8,  cy + 2, COLOR_TEXT);
    canvas.drawLine(cx - 8,  cy + 2, cx - 5,  cy + 8, COLOR_TEXT);
    canvas.drawLine(cx - 5,  cy + 8, cx - 1,  cy - 7, COLOR_TEXT);
    canvas.drawLine(cx - 4,  cy + 8, cx,      cy - 7, COLOR_TEXT);
    canvas.drawLine(cx - 1,  cy - 7, cx + 12, cy - 7, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.drawString("x", cx + 6, cy + 2);
  } else {
    canvas.setFont(&fonts::Font2);
    canvas.drawString(CALC_PAGE2_LABELS[funcIndex], cx, cy);
  }
}

// Draw infinity symbol (inf or -inf) in calculator result line
void drawCalcInfinitySymbol(int8_t sign) {
  int16_t cy = 48;
  canvas.drawCircle(206, cy, 6, COLOR_TEXT);
  canvas.drawCircle(206, cy, 5, COLOR_TEXT);
  canvas.drawCircle(218, cy, 6, COLOR_TEXT);
  canvas.drawCircle(218, cy, 5, COLOR_TEXT);

  if (sign < 0) {
    canvas.fillRect(184, cy - 1, 11, 2, COLOR_TEXT);
  }
}

// Draw Calculator screen (SCREEN_CALC, 5 pages)
void drawCalcScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightFuncIcon(calcSecondPage);

  canvas.fillRoundRect(6, 31, 228, 34, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 34, 5, (calcPage == 4) ? 0xFD20 : COLOR_HEX_BORDER);

  if (calcPage == 4) {
    // Active number base tag on left of display box
    const char* baseTag = "DEC";
    if (calcBaseMode == 2) baseTag = "BIN";
    else if (calcBaseMode == 8) baseTag = "OCT";
    else if (calcBaseMode == 16) baseTag = "HEX";
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0xFD20, COLOR_TOPBAR);
    canvas.drawString(baseTag, 11, 48);

    // Converted value right-aligned with dynamic font size for long binary/fractional strings
    canvas.setTextDatum(middle_right);
    uint16_t strLen = (uint16_t)strlen(calcBaseStr);
    if (strLen > 18) {
      canvas.setFont(&fonts::Font0);
    } else if (strLen > 10) {
      canvas.setFont(&fonts::Font2);
    } else {
      canvas.setFont(&fonts::Font4);
    }
    canvas.setTextColor(calcBaseError ? COLOR_RED : COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(calcBaseStr, 228, 49);
  } else {
    if (calcPendingOp != 0) {
      const char* opLabel = (calcPendingOp == 'r') ? "rt"
                          : ((calcPendingOp == 'l') ? "log" : NULL);
      char opStr[4];
      if (opLabel != NULL) {
        snprintf(opStr, sizeof(opStr), "%s", opLabel);
      } else {
        opStr[0] = calcPendingOp;
        opStr[1] = '\0';
      }
      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
      canvas.drawString(opStr, 10, 48);
    }

    if (calcInfSign != 0) {
      drawCalcInfinitySymbol(calcInfSign);
    } else {
      canvas.setTextDatum(middle_right);
      uint16_t strLen = (uint16_t)strlen(calcDisplayStr);
      if (strLen > 24) {
        canvas.setFont(&fonts::Font0);
      } else if (strLen > 11) {
        canvas.setFont(&fonts::Font2);
      } else {
        canvas.setFont(&fonts::Font4);
      }
      canvas.setTextColor(calcError ? COLOR_RED : COLOR_TEXT, COLOR_TOPBAR);
      canvas.drawString(calcDisplayStr, 228, 49);
    }
  }

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);

  if (calcPage == 0) {
    for (int8_t r = 0; r < 5; r++) {
      for (int8_t c = 0; c < 4; c++) {
        if (r == 4 && c == 1) continue;

        int16_t bx = 6 + c * 57;
        int16_t by = 69 + r * 34;
        int16_t bw = (r == 4 && c == 0) ? 111 : 54;
        int16_t bh = 31;

        uint16_t fillCol = COLOR_HEX_FILL;
        uint16_t bordCol = COLOR_HEX_BORDER;
        if (c == 3) {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = COLOR_ACCENT;
        } else if (r == 0) {
          bordCol = COLOR_WARN;
        }

        canvas.fillRoundRect(bx, by, bw, bh, 5, fillCol);
        canvas.drawRoundRect(bx, by, bw, bh, 5, bordCol);
        canvas.setTextColor(COLOR_TEXT, fillCol);
        canvas.drawString(CALC_PAGE1_LABELS[r][c], bx + bw / 2, by + bh / 2);
      }
    }
  } else if (calcPage == 1) {
    for (int8_t i = 0; i < 16; i++) {
      int8_t r = i / 4;
      int8_t c = i % 4;
      int16_t bx = 6 + c * 57;
      int16_t by = 69 + r * 42;
      int16_t bw = 54;
      int16_t bh = 38;

      uint16_t bordCol = (i == 9 || i == 10 || i == 11) ? COLOR_WARN : ((i == 14 || i == 15) ? COLOR_GREEN : COLOR_ACCENT);
      canvas.fillRoundRect(bx, by, bw, bh, 5, COLOR_HEX_ACTIVE);
      canvas.drawRoundRect(bx, by, bw, bh, 5, bordCol);
      drawCalcMathSymbol(i, bx + bw / 2, by + bh / 2);
    }
  } else if (calcPage == 2) {
    for (int8_t i = 0; i < 14; i++) {
      int16_t bx, by, bw, bh;
      if (i < 12) {
        int8_t r = i / 4;
        int8_t c = i % 4;
        bx = 6 + c * 57;
        by = 69 + r * 42;
        bw = 54;
        bh = 38;
      } else if (i == 12) {
        bx = 6;
        by = 69 + 3 * 42;
        bw = 111;
        bh = 38;
      } else {
        bx = 120;
        by = 69 + 3 * 42;
        bw = 114;
        bh = 38;
      }

      uint16_t bordCol = (i >= 8) ? COLOR_GREEN : COLOR_ACCENT;
      canvas.fillRoundRect(bx, by, bw, bh, 5, COLOR_HEX_ACTIVE);
      canvas.drawRoundRect(bx, by, bw, bh, 5, bordCol);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
      canvas.drawString(CALC_PAGE3_LABELS[i], bx + bw / 2, by + bh / 2);
    }
  } else if (calcPage == 3) {
    // Calculator page 4: 6 inverse hyperbolic functions (3x2 grid)
    for (int8_t i = 0; i < 6; i++) {
      int8_t r = i / 2;
      int8_t c = i % 2;
      int16_t bx = (int16_t)(6 + c * 117);
      int16_t by = (int16_t)(72 + r * 55);
      int16_t bw = (c == 0) ? 111 : 114;
      int16_t bh = 50;

      canvas.fillRoundRect(bx, by, bw, bh, 6, COLOR_HEX_ACTIVE);
      canvas.drawRoundRect(bx, by, bw, bh, 6, 0xF81F);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_ACTIVE);
      canvas.drawString(CALC_PAGE4_LABELS[i], bx + bw / 2, by + bh / 2);
    }
  } else {
    // Calculator page 5: Number base converter (BIN / OCT / DEC / HEX + 0-9, A-F, ., +/-, DEL, CLR)
    for (int8_t c = 0; c < 4; c++) {
      int16_t bx = (int16_t)(6 + c * 57);
      int16_t by = 69;
      int16_t bw = 54;
      int16_t bh = 24;
      bool activeBase = (calcBaseMode == CALC_PAGE5_BASE_VALS[c]);
      uint16_t fillCol = activeBase ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
      uint16_t bordCol = activeBase ? 0xFD20 : COLOR_HEX_BORDER;
      uint16_t textCol = activeBase ? 0xFD20 : COLOR_SUBTEXT;
      canvas.fillRoundRect(bx, by, bw, bh, 5, fillCol);
      canvas.drawRoundRect(bx, by, bw, bh, 5, bordCol);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(textCol, fillCol);
      canvas.drawString(CALC_PAGE5_BASE_LABELS[c], bx + bw / 2, by + bh / 2);
    }

    for (int8_t r = 0; r < 5; r++) {
      for (int8_t c = 0; c < 4; c++) {
        const char* key = CALC_PAGE5_KEYS[r][c];
        int16_t bx = (int16_t)(6 + c * 57);
        int16_t by = (int16_t)(96 + r * 28);
        int16_t bw = 54;
        int16_t bh = 25;
        bool allowed = isCalcBaseKeyAllowed(key, calcBaseMode);
        bool isHexLetter = (key[1] == '\0' && key[0] >= 'A' && key[0] <= 'F');
        bool isResetKey  = (strcmp(key, "CLR") == 0 || strcmp(key, "DEL") == 0);
        bool isDotOrSign = (strcmp(key, ".") == 0 || strcmp(key, "+/-") == 0);

        uint16_t fillCol = COLOR_HEX_FILL;
        uint16_t bordCol = COLOR_HEX_BORDER;
        uint16_t textCol = COLOR_TEXT;

        if (!allowed) {
          fillCol = COLOR_TOPBAR;
          bordCol = 0x2104;
          textCol = 0x4A49;
        } else if (isResetKey) {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = (strcmp(key, "CLR") == 0) ? COLOR_RED : COLOR_WARN;
          textCol = (strcmp(key, "CLR") == 0) ? COLOR_RED : COLOR_WARN;
        } else if (isDotOrSign) {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = COLOR_ACCENT;
          textCol = COLOR_ACCENT;
        } else if (isHexLetter) {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = 0xFD20;
          textCol = COLOR_TEXT;
        }

        canvas.fillRoundRect(bx, by, bw, bh, 5, fillCol);
        canvas.drawRoundRect(bx, by, bw, bh, 5, bordCol);
        if (strlen(key) >= 3) {
          canvas.setFont(&fonts::Font0);
        } else {
          canvas.setFont(&fonts::Font2);
        }
        canvas.setTextColor(textCol, fillCol);
        canvas.drawString(key, bx + bw / 2, by + bh / 2);
      }
    }
  }
}

// Helper to format a real number (up to 12 decimal digits) into buffer
void formatRealPart(double val, char* outBuf, uint8_t bufSize, uint8_t decimals) {
  if (fabs(val) < 1e-13) {
    snprintf(outBuf, bufSize, "0");
    return;
  }

  if (fabs(val) >= 1e12 || fabs(val) < 1e-9) {
    snprintf(outBuf, bufSize, "%.12g", val);
    return;
  }

  char fmt[8];
  snprintf(fmt, sizeof(fmt), "%%.%uf", (uint16_t)decimals);
  snprintf(outBuf, bufSize, fmt, val);

  char* dotPos = strchr(outBuf, '.');
  if (dotPos != NULL) {
    int16_t endIdx = (int16_t)strlen(outBuf) - 1;
    while (endIdx > 0 && outBuf[endIdx] == '0') {
      outBuf[endIdx] = '\0';
      endIdx--;
    }
    if (endIdx > 0 && outBuf[endIdx] == '.') {
      outBuf[endIdx] = '\0';
    }
  }
}

// Format double value into calculator string (up to 12 decimals + inf / -inf)
void formatCalcNumber(double val) {
  if (isnan(val)) {
    snprintf(calcDisplayStr, sizeof(calcDisplayStr), "Error");
    calcInfSign = 0;
    calcError = true;
    calcNewInput = true;
    return;
  }

  if (isinf(val)) {
    calcError = false;
    calcInfSign = (val > 0.0) ? 1 : -1;
    snprintf(calcDisplayStr, sizeof(calcDisplayStr), (val > 0.0) ? "INF" : "-INF");
    calcNewInput = true;
    return;
  }

  calcInfSign = 0;
  calcError = false;
  formatRealPart(val, calcDisplayStr, (uint8_t)sizeof(calcDisplayStr), 12);
}

// Format complex number re + im*i into calculator string
void formatCalcComplex(double re, double im) {
  calcInfSign = 0;
  calcError = false;

  if (isnan(re) || isnan(im) || isinf(re) || isinf(im)) {
    formatCalcNumber(NAN);
    return;
  }

  if (fabs(im) < 1e-12) {
    formatCalcNumber(re);
    return;
  }

  char reBuf[24];
  char imBuf[24];

  if (fabs(re) < 1e-12) {
    formatRealPart(fabs(im), imBuf, (uint8_t)sizeof(imBuf), 12);
    if (im < 0.0) {
      snprintf(calcDisplayStr, sizeof(calcDisplayStr), "-%si", imBuf);
    } else {
      snprintf(calcDisplayStr, sizeof(calcDisplayStr), "%si", imBuf);
    }
  } else {
    formatRealPart(re, reBuf, (uint8_t)sizeof(reBuf), 10);
    formatRealPart(fabs(im), imBuf, (uint8_t)sizeof(imBuf), 10);
    snprintf(calcDisplayStr, sizeof(calcDisplayStr), "%s%c%si",
             reBuf, (im >= 0.0) ? '+' : '-', imBuf);
  }
}

// Execute pending calculator binary operation (+, -, *, /, x^y, x^1/y, log_y(x))
double evaluateBinaryOp(double a, double b, char op) {
  switch (op) {
    case '+': return a + b;
    case '-': return a - b;
    case '*': return a * b;
    case '/':
      if (fabs(b) < 1e-15) {
        if (a > 0.0) return INFINITY;
        if (a < 0.0) return -INFINITY;
        calcError = true;
        return NAN;
      }
      return a / b;
    case '^':
      return pow(a, b);
    case 'r':
      if (fabs(b) < 1e-15) {
        calcError = true;
        return NAN;
      }
      if (a < 0.0) {
        double rB = round(b);
        if (fabs(b - rB) < 1e-9 && ((int32_t)rB % 2 != 0)) {
          return -pow(-a, 1.0 / b);
        }
        return NAN;
      }
      return pow(a, 1.0 / b);
    case 'l':
      // Arbitrary-base logarithm: log_b(a) = ln(a) / ln(b)
      if (a <= 0.0 || b <= 0.0 || fabs(b - 1.0) < 1e-15) {
        calcError = true;
        return NAN;
      }
      return log(a) / log(b);
  }
  return b;
}

// Handle button press on calculator page 1
void handleCalcPage1Button(const char* label) {
  if (strcmp(label, "C") == 0) {
    snprintf(calcDisplayStr, sizeof(calcDisplayStr), "0");
    calcStoredVal = 0.0;
    calcPendingOp = 0;
    calcNewInput  = true;
    calcError     = false;
    calcInfSign   = 0;
    return;
  }

  if (calcError || calcInfSign != 0 || strchr(calcDisplayStr, 'i') != NULL) {
    snprintf(calcDisplayStr, sizeof(calcDisplayStr), "0");
    calcError = false;
    calcInfSign = 0;
    calcNewInput = true;
  }

  if (label[0] >= '0' && label[0] <= '9' && label[1] == '\0') {
    if (calcNewInput || strcmp(calcDisplayStr, "0") == 0) {
      calcDisplayStr[0] = label[0];
      calcDisplayStr[1] = '\0';
      calcNewInput = false;
    } else if (strlen(calcDisplayStr) < 18) {
      uint8_t len = (uint8_t)strlen(calcDisplayStr);
      calcDisplayStr[len] = label[0];
      calcDisplayStr[len + 1] = '\0';
    }
    return;
  }

  if (strcmp(label, ".") == 0) {
    if (calcNewInput) {
      snprintf(calcDisplayStr, sizeof(calcDisplayStr), "0.");
      calcNewInput = false;
    } else if (strchr(calcDisplayStr, '.') == NULL && strlen(calcDisplayStr) < 17) {
      strcat(calcDisplayStr, ".");
    }
    return;
  }

  double currentVal = atof(calcDisplayStr);

  if (strcmp(label, "+/-") == 0) {
    if (fabs(currentVal) > 0.0) {
      formatCalcNumber(-currentVal);
    }
    return;
  }

  if (strcmp(label, "%") == 0) {
    if (calcPendingOp == '+' || calcPendingOp == '-') {
      currentVal = calcStoredVal * (currentVal / 100.0);
    } else {
      currentVal = currentVal / 100.0;
    }
    formatCalcNumber(currentVal);
    calcNewInput = true;
    return;
  }

  if (strcmp(label, "=") == 0) {
    if (calcPendingOp != 0) {
      if (calcPendingOp == 'r' && calcStoredVal < 0.0) {
        if (fabs(currentVal) < 1e-15) {
          formatCalcNumber(NAN);
        } else {
          double rB = round(currentVal);
          if (fabs(currentVal - rB) < 1e-9 && ((int32_t)rB % 2 != 0)) {
            formatCalcNumber(-pow(-calcStoredVal, 1.0 / currentVal));
          } else {
            double mag = pow(-calcStoredVal, 1.0 / currentVal);
            double angle = M_PI / currentVal;
            formatCalcComplex(mag * cos(angle), mag * sin(angle));
          }
        }
      } else {
        double res = evaluateBinaryOp(calcStoredVal, currentVal, calcPendingOp);
        formatCalcNumber(res);
      }
      calcPendingOp = 0;
      calcNewInput = true;
    }
    return;
  }

  if (label[0] == '+' || label[0] == '-' || label[0] == '*' || label[0] == '/') {
    if (calcPendingOp != 0 && !calcNewInput) {
      calcStoredVal = evaluateBinaryOp(calcStoredVal, currentVal, calcPendingOp);
      formatCalcNumber(calcStoredVal);
    } else {
      calcStoredVal = currentVal;
    }
    calcPendingOp = label[0];
    calcNewInput = true;
  }
}

// Handle function button press on calculator page 2
void handleCalcPage2Button(int8_t funcIndex) {
  if (calcError && funcIndex != 12 && funcIndex != 13 && funcIndex != 15) {
    return;
  }
  if (calcInfSign != 0 && funcIndex != 12 && funcIndex != 13 && funcIndex != 14 && funcIndex != 15) {
    return;
  }
  if (funcIndex == 14 && calcInfSign != 0) {
    calcInfSign = 1;
    calcNewInput = true;
    return;
  }

  double x = atof(calcDisplayStr);

  if (funcIndex == 9 || funcIndex == 10 || funcIndex == 11) {
    char op = (funcIndex == 9) ? 'l' : ((funcIndex == 10) ? '^' : 'r');
    if (calcPendingOp != 0 && !calcNewInput) {
      calcStoredVal = evaluateBinaryOp(calcStoredVal, x, calcPendingOp);
      formatCalcNumber(calcStoredVal);
    } else {
      calcStoredVal = x;
    }
    calcPendingOp = op;
    calcNewInput = true;
    calcPage = 0;
    calcSecondPage = false;
    return;
  }

  if (funcIndex == 0) {
    if (x < 0.0 || floor(x) != x || x > 10000000.0) {
      formatCalcNumber(NAN);
    } else if (x <= 170.0) {
      double factRes = 1.0;
      int32_t n = (int32_t)x;
      for (int32_t i = 2; i <= n; i++) {
        factRes *= (double)i;
      }
      formatCalcNumber(factRes);
    } else {
      double log10Val = lgamma(x + 1.0) / log(10.0);
      double expPart  = floor(log10Val);
      double mantissa = pow(10.0, log10Val - expPart);
      calcInfSign = 0;
      calcError = false;
      snprintf(calcDisplayStr, sizeof(calcDisplayStr), "%.12fe+%" PRId64,
               mantissa, (int64_t)expPart);
    }
    calcNewInput = true;
    return;
  }

  if (funcIndex == 1) {
    if (x < 0.0) {
      formatCalcComplex(0.0, sqrt(-x));
    } else {
      formatCalcNumber(sqrt(x));
    }
    calcNewInput = true;
    return;
  }

  double res = 0.0;
  switch (funcIndex) {
    case 2: res = (x <= 0.0) ? NAN : log(x); break;
    case 3: res = (x <= 0.0) ? NAN : log10(x); break;
    case 4: res = exp(x); break;
    case 5: res = pow(2.0, x); break;
    case 6: res = pow(10.0, x); break;
    case 7: res = (fabs(x) < 1e-15) ? INFINITY : (1.0 / x); break;
    case 8: res = x * x; break;
    case 12:
      res = M_PI;
      calcError = false;
      calcInfSign = 0;
      break;
    case 13:
      res = M_E;
      calcError = false;
      calcInfSign = 0;
      break;
    case 14:
      res = fabs(x);
      break;
    case 15:
      res = (double)esp_random() / 4294967296.0;
      calcError = false;
      calcInfSign = 0;
      break;
  }

  formatCalcNumber(res);
  calcNewInput = true;
}

// Handle function button press on calculator page 3
void handleCalcPage3Button(int8_t funcIndex) {
  if (calcError || calcInfSign != 0) {
    return;
  }

  double x = atof(calcDisplayStr);
  double res = 0.0;

  switch (funcIndex) {
    case 0: res = sin(x); break;
    case 1: res = cos(x); break;
    case 2: {
      double c = cos(x);
      res = (fabs(c) < 1e-15) ? ((sin(x) >= 0.0) ? INFINITY : -INFINITY) : tan(x);
      break;
    }
    case 3: {
      double s = sin(x);
      res = (fabs(s) < 1e-15) ? ((cos(x) >= 0.0) ? INFINITY : -INFINITY) : (cos(x) / s);
      break;
    }
    case 4: res = (x < -1.0 || x > 1.0) ? NAN : asin(x); break;
    case 5: res = (x < -1.0 || x > 1.0) ? NAN : acos(x); break;
    case 6: res = atan(x); break;
    case 7: res = atan2(1.0, x); break;
    case 8: res = sinh(x); break;
    case 9: res = cosh(x); break;
    case 10: res = tanh(x); break;
    case 11: {
      double sh = sinh(x);
      res = (fabs(sh) < 1e-15) ? INFINITY : (cosh(x) / sh);
      break;
    }
    case 12: res = 1.0 / cosh(x); break;
    case 13: {
      double sh = sinh(x);
      res = (fabs(sh) < 1e-15) ? INFINITY : (1.0 / sh);
      break;
    }
  }

  formatCalcNumber(res);
  calcNewInput = true;
}

// Handle function button press on calculator page 4 (inverse hyperbolic functions)
void handleCalcPage4Button(int8_t funcIndex) {
  if (calcError || calcInfSign != 0) {
    return;
  }

  double x = atof(calcDisplayStr);
  double res = 0.0;

  switch (funcIndex) {
    case 0: // asinh(x)
      res = asinh(x);
      break;
    case 1: // acosh(x), x >= 1
      res = (x < 1.0) ? NAN : acosh(x);
      break;
    case 2: // atanh(x), |x| < 1
      if (fabs(x - 1.0) < 1e-15) res = INFINITY;
      else if (fabs(x + 1.0) < 1e-15) res = -INFINITY;
      else if (fabs(x) > 1.0) res = NAN;
      else res = atanh(x);
      break;
    case 3: // acoth(x) = 0.5 * ln((x + 1)/(x - 1)), |x| > 1
      if (fabs(x - 1.0) < 1e-15) res = INFINITY;
      else if (fabs(x + 1.0) < 1e-15) res = -INFINITY;
      else if (fabs(x) < 1.0) res = NAN;
      else res = 0.5 * log((x + 1.0) / (x - 1.0));
      break;
    case 4: // asech(x) = acosh(1 / x), 0 < x <= 1
      if (fabs(x) < 1e-15) res = INFINITY;
      else if (x < 0.0 || x > 1.0) res = NAN;
      else res = acosh(1.0 / x);
      break;
    case 5: // acsch(x) = asinh(1 / x), x != 0
      if (fabs(x) < 1e-15) res = INFINITY;
      else res = asinh(1.0 / x);
      break;
  }

  formatCalcNumber(res);
  calcNewInput = true;
}

// Convert ASCII digit/hex char to numeric value (0..15) or -1 if invalid
int8_t calcBaseCharToVal(char ch) {
  if (ch >= '0' && ch <= '9') return (int8_t)(ch - '0');
  if (ch >= 'A' && ch <= 'F') return (int8_t)(10 + (ch - 'A'));
  if (ch >= 'a' && ch <= 'f') return (int8_t)(10 + (ch - 'a'));
  return -1;
}

// Parse signed integer or fractional number string in arbitrary base (2, 8, 10, 16)
double parseCalcBaseNumber(const char* str, uint8_t base) {
  if (str == NULL || str[0] == '\0' || base < 2 || base > 16) return 0.0;
  bool neg = false;
  size_t idx = 0;
  if (str[idx] == '-') {
    neg = true;
    idx++;
  } else if (str[idx] == '+') {
    idx++;
  }

  double intVal  = 0.0;
  double fracVal = 0.0;
  double weight  = 1.0 / (double)base;
  bool inFrac    = false;

  for (; str[idx] != '\0'; idx++) {
    char c = str[idx];
    if (c == '.') {
      if (inFrac) break;
      inFrac = true;
      continue;
    }
    int8_t d = calcBaseCharToVal(c);
    if (d < 0 || d >= (int8_t)base) continue;
    if (!inFrac) {
      intVal = intVal * (double)base + (double)d;
    } else {
      fracVal += (double)d * weight;
      weight  /= (double)base;
    }
  }

  double total = intVal + fracVal;
  return (neg && total > 0.0) ? -total : total;
}

// Format signed integer or fractional double value in target base (2, 8, 10, 16)
void formatCalcBaseNumber(double val, uint8_t base, char* outBuf, size_t outSize) {
  static const char DIGITS[] = "0123456789ABCDEF";
  if (outBuf == NULL || outSize < 4) return;
  if (!isfinite(val) || fabs(val) >= 4503599627370496.0) {
    calcBaseError = true;
    snprintf(outBuf, outSize, "Overflow");
    return;
  }

  calcBaseError = false;
  bool neg = (val < 0.0);
  double absVal = fabs(val);
  uint8_t maxFrac = (base == 2) ? 12 : 8;

  uint64_t intPart = (uint64_t)floor(absVal);
  double frac = absVal - (double)intPart;

  uint8_t fracDigits[16];
  for (uint8_t i = 0; i < maxFrac; i++) {
    frac *= (double)base;
    int8_t d = (int8_t)floor(frac);
    if (d < 0) d = 0;
    if (d >= (int8_t)base) d = (int8_t)(base - 1);
    fracDigits[i] = (uint8_t)d;
    frac -= (double)d;
  }

  // Round to nearest at maxFrac-th digit and propagate carry into integer part if needed
  if (frac >= 0.5 - 1e-9) {
    bool carry = true;
    for (int8_t i = (int8_t)maxFrac - 1; i >= 0 && carry; i--) {
      fracDigits[i]++;
      if (fracDigits[i] >= base) {
        fracDigits[i] = 0;
      } else {
        carry = false;
      }
    }
    if (carry) {
      intPart++;
    }
  }

  // Trim trailing fractional zeros
  int8_t fracLen = (int8_t)maxFrac;
  while (fracLen > 0 && fracDigits[fracLen - 1] == 0) {
    fracLen--;
  }

  // Convert integer part to reversed digits
  char intRev[64];
  uint8_t intLen = 0;
  if (intPart == 0) {
    intRev[intLen++] = '0';
  } else {
    uint64_t tmp = intPart;
    while (tmp > 0 && intLen < 60) {
      intRev[intLen++] = DIGITS[tmp % base];
      tmp /= base;
    }
  }

  // Avoid "-0"
  if (intPart == 0 && fracLen == 0) {
    neg = false;
  }

  size_t pos = 0;
  if (neg && pos + 1 < outSize) {
    outBuf[pos++] = '-';
  }
  for (int8_t i = (int8_t)intLen - 1; i >= 0 && pos + 1 < outSize; i--) {
    outBuf[pos++] = intRev[i];
  }
  if (fracLen > 0 && pos + 2 < outSize) {
    outBuf[pos++] = '.';
    for (int8_t i = 0; i < fracLen && pos + 1 < outSize; i++) {
      outBuf[pos++] = DIGITS[fracDigits[i]];
    }
  }
  outBuf[pos] = '\0';
}

// Sync current decimal Calc value into Page 5 base converter
void syncCalcToBaseConverter() {
  if (calcError || calcInfSign != 0 || strchr(calcDisplayStr, 'i') != NULL) {
    calcBaseExactVal = 0.0;
    calcBaseError    = false;
    snprintf(calcBaseStr, sizeof(calcBaseStr), "0");
    return;
  }
  calcBaseExactVal = atof(calcDisplayStr);
  formatCalcBaseNumber(calcBaseExactVal, calcBaseMode, calcBaseStr, sizeof(calcBaseStr));
}

// Sync Page 5 base converter value back to decimal Calc display
void syncBaseConverterToCalc() {
  if (calcBaseError) {
    formatCalcNumber(NAN);
    return;
  }
  formatCalcNumber(calcBaseExactVal);
  calcNewInput = true;
}

// Switch active number system on calculator page 5 (BIN / OCT / DEC / HEX)
void handleCalcPage5BaseSelect(uint8_t newBase) {
  if (newBase != 2 && newBase != 8 && newBase != 10 && newBase != 16) return;
  if (newBase == calcBaseMode) return;
  calcBaseMode = newBase;
  if (calcBaseError) {
    calcBaseExactVal = 0.0;
    calcBaseError    = false;
    snprintf(calcBaseStr, sizeof(calcBaseStr), "0");
    return;
  }
  formatCalcBaseNumber(calcBaseExactVal, calcBaseMode, calcBaseStr, sizeof(calcBaseStr));
}

// Handle keypad press on calculator page 5 (0-9, A-F, ., +/-, DEL, CLR)
void handleCalcPage5Key(const char* key) {
  if (!isCalcBaseKeyAllowed(key, calcBaseMode)) return;

  if (strcmp(key, "CLR") == 0) {
    snprintf(calcBaseStr, sizeof(calcBaseStr), "0");
    calcBaseExactVal = 0.0;
    calcBaseError    = false;
    return;
  }

  if (calcBaseError) {
    snprintf(calcBaseStr, sizeof(calcBaseStr), "0");
    calcBaseExactVal = 0.0;
    calcBaseError    = false;
  }

  if (strcmp(key, "DEL") == 0) {
    size_t len = strlen(calcBaseStr);
    if (len <= 1 || (len == 2 && calcBaseStr[0] == '-')) {
      snprintf(calcBaseStr, sizeof(calcBaseStr), "0");
    } else {
      calcBaseStr[len - 1] = '\0';
      if (strcmp(calcBaseStr, "-") == 0) {
        snprintf(calcBaseStr, sizeof(calcBaseStr), "0");
      }
    }
    calcBaseExactVal = parseCalcBaseNumber(calcBaseStr, calcBaseMode);
    return;
  }

  if (strcmp(key, "+/-") == 0) {
    if (strcmp(calcBaseStr, "0") == 0 || strcmp(calcBaseStr, "0.") == 0) return;
    if (calcBaseStr[0] == '-') {
      memmove(calcBaseStr, calcBaseStr + 1, strlen(calcBaseStr));
    } else if (strlen(calcBaseStr) + 1 < sizeof(calcBaseStr)) {
      memmove(calcBaseStr + 1, calcBaseStr, strlen(calcBaseStr) + 1);
      calcBaseStr[0] = '-';
    }
    calcBaseExactVal = parseCalcBaseNumber(calcBaseStr, calcBaseMode);
    return;
  }

  if (strcmp(key, ".") == 0) {
    if (strchr(calcBaseStr, '.') == NULL && strlen(calcBaseStr) < 26) {
      strcat(calcBaseStr, ".");
    }
    calcBaseExactVal = parseCalcBaseNumber(calcBaseStr, calcBaseMode);
    return;
  }

  // Valid digit or hex letter (0-9, A-F)
  char ch = key[0];
  uint8_t maxLen = (calcBaseMode == 2) ? 26 : 18;
  if (strcmp(calcBaseStr, "0") == 0) {
    calcBaseStr[0] = ch;
    calcBaseStr[1] = '\0';
  } else if (strcmp(calcBaseStr, "-0") == 0) {
    calcBaseStr[0] = '-';
    calcBaseStr[1] = ch;
    calcBaseStr[2] = '\0';
  } else if (strlen(calcBaseStr) < maxLen) {
    size_t len = strlen(calcBaseStr);
    calcBaseStr[len]     = ch;
    calcBaseStr[len + 1] = '\0';
  }
  calcBaseExactVal = parseCalcBaseNumber(calcBaseStr, calcBaseMode);
}

// Handle touch input on Calculator screen (SCREEN_CALC)
void handleCalcScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (x >= 196 && y <= 34) {
    uint8_t prevPage = calcPage;
    calcPage = (uint8_t)((calcPage + 1) % 5);
    calcSecondPage = (calcPage != 0);
    if (calcPage == 4 && prevPage != 4) {
      syncCalcToBaseConverter();
    } else if (prevPage == 4 && calcPage == 0) {
      syncBaseConverterToCalc();
    }
    renderCurrentScreen();
    return;
  }

  if (y >= 68) {
    if (calcPage == 0) {
      int8_t row = (int8_t)((y - 69) / 34);
      int8_t col = (int8_t)((x - 6) / 57);
      row = constrain(row, (int8_t)0, (int8_t)4);
      col = constrain(col, (int8_t)0, (int8_t)3);
      if (row == 4 && col == 1) col = 0;
      handleCalcPage1Button(CALC_PAGE1_LABELS[row][col]);
    } else if (calcPage == 1) {
      int8_t row = (int8_t)((y - 69) / 42);
      int8_t col = (int8_t)((x - 6) / 57);
      row = constrain(row, (int8_t)0, (int8_t)3);
      col = constrain(col, (int8_t)0, (int8_t)3);
      handleCalcPage2Button((int8_t)(row * 4 + col));
    } else if (calcPage == 2) {
      int8_t row = (int8_t)((y - 69) / 42);
      int8_t col = (int8_t)((x - 6) / 57);
      row = constrain(row, (int8_t)0, (int8_t)3);
      col = constrain(col, (int8_t)0, (int8_t)3);
      if (row < 3) {
        handleCalcPage3Button((int8_t)(row * 4 + col));
      } else {
        handleCalcPage3Button((col < 2) ? 12 : 13);
      }
    } else if (calcPage == 3) {
      // Page 4 (inverse hyperbolic functions, 3x2 grid)
      int8_t row = (int8_t)((y - 72) / 55);
      int8_t col = (x < 120) ? 0 : 1;
      row = constrain(row, (int8_t)0, (int8_t)2);
      handleCalcPage4Button((int8_t)(row * 2 + col));
    } else {
      // Page 5 (number base converter: top row BIN/OCT/DEC/HEX, 5x4 keypad below)
      int8_t col = (int8_t)((x - 6) / 57);
      col = constrain(col, (int8_t)0, (int8_t)3);
      if (y <= 94) {
        handleCalcPage5BaseSelect(CALC_PAGE5_BASE_VALS[col]);
      } else {
        int8_t row = (int8_t)((y - 96) / 28);
        row = constrain(row, (int8_t)0, (int8_t)4);
        handleCalcPage5Key(CALC_PAGE5_KEYS[row][col]);
      }
    }
    renderCurrentScreen();
  }
}

#endif // APP_CALC_H
