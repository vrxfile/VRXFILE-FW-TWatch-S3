#ifndef APP_VOLTAGE_DIVIDER_H
#define APP_VOLTAGE_DIVIDER_H

// ============================================================================
// VOLTAGE DIVIDER MODULE (VIN / R1 / R2 CALCULATOR, SPINBOXES & UI)
// ============================================================================

#define VDIV_RES_VAL_COUNT 48
#define VDIV_VIN_MIN_MV    100L
#define VDIV_VIN_MAX_MV    100000L

static const float VDIV_RES_VALS[VDIV_RES_VAL_COUNT] = {
  1.0f, 1.2f, 1.5f, 1.8f, 2.0f, 2.2f, 2.7f, 3.0f, 3.3f, 3.9f, 4.7f, 5.0f,
  5.1f, 5.6f, 6.8f, 8.2f, 10.0f, 12.0f, 15.0f, 18.0f, 20.0f, 22.0f, 27.0f, 30.0f,
  33.0f, 39.0f, 47.0f, 50.0f, 51.0f, 56.0f, 68.0f, 82.0f, 100.0f, 120.0f, 150.0f, 180.0f,
  200.0f, 220.0f, 270.0f, 300.0f, 330.0f, 390.0f, 470.0f, 500.0f, 510.0f, 560.0f, 680.0f, 820.0f
};
static const char* VDIV_UNIT_NAMES[3] = {"Ohm", "kOhm", "MOhm"};
static const double VDIV_UNIT_MULTS[3] = {1.0, 1000.0, 1000000.0};
static const int32_t VDIV_VIN_STEPS_MV[4] = {100L, 500L, 1000L, 5000L};
static const char* VDIV_VIN_STEP_LABELS[4] = {"0.1V", "0.5V", "1V", "5V"};

int32_t vdivVinMv      = 5000L; // Default 5.0 V (5V -> 3.33V classic ESP32 divider)
uint8_t vdivVinStepIdx = 1;     // +/-0.5 V
uint8_t vdivR1ValIdx   = 16;    // 10
uint8_t vdivR1Unit     = 1;     // kOhm -> 10 kOhm
uint8_t vdivR2ValIdx   = 20;    // 20
uint8_t vdivR2Unit     = 1;     // kOhm -> 20 kOhm

double getVdivResistanceOhms(uint8_t valIdx, uint8_t unitIdx) {
  if (valIdx >= VDIV_RES_VAL_COUNT) valIdx = 0;
  if (unitIdx > 2) unitIdx = 1;
  return (double)VDIV_RES_VALS[valIdx] * VDIV_UNIT_MULTS[unitIdx];
}

void stepVdivResistor(uint8_t &valIdx, uint8_t &unitIdx, int8_t delta) {
  if (delta > 0) {
    if (valIdx + 1 < VDIV_RES_VAL_COUNT) {
      valIdx++;
    } else if (unitIdx < 2) {
      unitIdx++;
      valIdx = 0;
    }
  } else if (delta < 0) {
    if (valIdx > 0) {
      valIdx--;
    } else if (unitIdx > 0) {
      unitIdx--;
      valIdx = VDIV_RES_VAL_COUNT - 1;
    }
  }
}

void formatVdivResistorLabel(uint8_t valIdx, uint8_t unitIdx, char* outBuf, size_t outSize) {
  if (valIdx >= VDIV_RES_VAL_COUNT) valIdx = 0;
  if (unitIdx > 2) unitIdx = 1;
  float v = VDIV_RES_VALS[valIdx];
  if (v < 10.0f) {
    snprintf(outBuf, outSize, "%.1f %s", v, VDIV_UNIT_NAMES[unitIdx]);
  } else {
    snprintf(outBuf, outSize, "%.0f %s", v, VDIV_UNIT_NAMES[unitIdx]);
  }
}

void formatVdivVoltage(double volts, char* outBuf, size_t outSize) {
  if (volts < 1.0) {
    double mv = volts * 1000.0;
    if (mv >= 100.0) {
      snprintf(outBuf, outSize, "%.0f mV", mv);
    } else {
      snprintf(outBuf, outSize, "%.1f mV", mv);
    }
  } else if (volts < 10.0) {
    snprintf(outBuf, outSize, "%.2f V", volts);
  } else {
    snprintf(outBuf, outSize, "%.1f V", volts);
  }
}

void formatVdivCurrent(double amps, char* outBuf, size_t outSize) {
  if (amps < 1e-3) {
    double ua = amps * 1e6;
    if (ua >= 100.0) {
      snprintf(outBuf, outSize, "%.0f uA", ua);
    } else {
      snprintf(outBuf, outSize, "%.1f uA", ua);
    }
  } else if (amps < 1.0) {
    double ma = amps * 1e3;
    if (ma >= 10.0) {
      snprintf(outBuf, outSize, "%.1f mA", ma);
    } else {
      snprintf(outBuf, outSize, "%.2f mA", ma);
    }
  } else {
    snprintf(outBuf, outSize, "%.2f A", amps);
  }
}

void formatVdivPower(double watts, char* outBuf, size_t outSize) {
  if (watts < 1e-3) {
    double uw = watts * 1e6;
    if (uw >= 100.0) {
      snprintf(outBuf, outSize, "%.0f uW", uw);
    } else {
      snprintf(outBuf, outSize, "%.1f uW", uw);
    }
  } else if (watts < 1.0) {
    double mw = watts * 1e3;
    if (mw >= 10.0) {
      snprintf(outBuf, outSize, "%.1f mW", mw);
    } else {
      snprintf(outBuf, outSize, "%.2f mW", mw);
    }
  } else {
    snprintf(outBuf, outSize, "%.2f W", watts);
  }
}

// Helper to render one SpinBox row ("-" | header + value | "+")
void drawVdivSpinBox(int16_t y, const char* topLabel, const char* valStr, uint16_t valColor, uint16_t bordColor) {
  canvas.fillRoundRect(8,   y, 40, 37, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(8,   y, 40, 37, 6, COLOR_HEX_BORDER);
  canvas.fillRoundRect(52,  y, 136, 37, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(52,  y, 136, 37, 6, bordColor);
  canvas.fillRoundRect(192, y, 40, 37, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, y, 40, 37, 6, COLOR_HEX_BORDER);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("-", 28,  y + 19);
  canvas.drawString("+", 212, y + 19);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(topLabel, 120, y + 9);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(valColor, COLOR_TOPBAR);
  canvas.drawString(valStr, 120, y + 25);
}

// Render Voltage divider calculator screen (SCREEN_VOLTAGE_DIVIDER)
void drawVoltageDividerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  double vinV = (double)vdivVinMv / 1000.0;
  double r1Ohms = getVdivResistanceOhms(vdivR1ValIdx, vdivR1Unit);
  double r2Ohms = getVdivResistanceOhms(vdivR2ValIdx, vdivR2Unit);
  double rTot = r1Ohms + r2Ohms;
  double ratio = (rTot > 0.0) ? (r2Ohms / rTot) : 0.0;
  double voutV = vinV * ratio;
  double currentA = (rTot > 0.0) ? (vinV / rTot) : 0.0;
  double powerW = (rTot > 0.0) ? ((vinV * vinV) / rTot) : 0.0;

  // Top result + mini schematic card (y = 31..107, height 76)
  canvas.fillRoundRect(6, 31, 228, 76, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 76, 6, COLOR_GREEN);

  // Left mini voltage divider schematic (x = 12..82, y = 35..103)
  int16_t sx = 34;
  canvas.fillCircle(sx, 40, 2, COLOR_WARN);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
  canvas.drawString("Vin", sx - 5, 40);

  canvas.drawFastVLine(sx, 42, 6, COLOR_TEXT);
  canvas.fillRect(sx - 5, 48, 11, 15, COLOR_HEX_FILL);
  canvas.drawRect(sx - 5, 48, 11, 15, COLOR_ACCENT);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("R1", sx - 8, 55);

  canvas.drawFastVLine(sx, 63, 11, COLOR_TEXT);
  canvas.fillCircle(sx, 68, 2, COLOR_GREEN);
  canvas.drawFastHLine(sx + 2, 68, 20, COLOR_GREEN);
  canvas.fillCircle(sx + 23, 68, 2, COLOR_GREEN);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString("Vout", sx + 27, 68);

  canvas.fillRect(sx - 5, 74, 11, 15, COLOR_HEX_FILL);
  canvas.drawRect(sx - 5, 74, 11, 15, COLOR_ACCENT);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("R2", sx - 8, 81);

  canvas.drawFastVLine(sx, 89, 6, COLOR_TEXT);
  canvas.drawFastHLine(sx - 8, 95, 17, COLOR_SUBTEXT);
  canvas.drawFastHLine(sx - 5, 98, 11, COLOR_SUBTEXT);
  canvas.drawFastHLine(sx - 2, 101, 5, COLOR_SUBTEXT);

  // Right Vout, Ratio %, Current I, Power P readout (x = 92..228)
  char voutBuf[20];
  char ratioBuf[16];
  char curBuf[20];
  char pwrBuf[20];
  formatVdivVoltage(voutV, voutBuf, sizeof(voutBuf));
  snprintf(ratioBuf, sizeof(ratioBuf), "%.1f%%", ratio * 100.0);
  formatVdivCurrent(currentA, curBuf, sizeof(curBuf));
  formatVdivPower(powerW, pwrBuf, sizeof(pwrBuf));

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("Vout", 96, 36);
  canvas.setTextDatum(top_right);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(ratioBuf, 226, 36);

  canvas.setFont(&fonts::Font4);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString(voutBuf, 226, 62);

  char iLine[24];
  char pLine[24];
  snprintf(iLine, sizeof(iLine), "I:%s", curBuf);
  snprintf(pLine, sizeof(pLine), "P:%s", pwrBuf);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(bottom_left);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(iLine, 96, 102);
  canvas.setTextDatum(bottom_right);
  canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
  canvas.drawString(pLine, 226, 102);

  // 3 SpinBoxes: Vin (y = 112), R1 (y = 154), R2 (y = 196)
  char vinTop[24], vinVal[16];
  snprintf(vinTop, sizeof(vinTop), "Vin  +/-%s", VDIV_VIN_STEP_LABELS[vdivVinStepIdx]);
  snprintf(vinVal, sizeof(vinVal), "%.1f V", vinV);
  drawVdivSpinBox(112, vinTop, vinVal, COLOR_WARN, COLOR_WARN);

  char r1Top[24], r1Val[20];
  snprintf(r1Top, sizeof(r1Top), "R1 (top) [%s]", VDIV_UNIT_NAMES[vdivR1Unit]);
  formatVdivResistorLabel(vdivR1ValIdx, vdivR1Unit, r1Val, sizeof(r1Val));
  drawVdivSpinBox(154, r1Top, r1Val, COLOR_ACCENT, COLOR_ACCENT);

  char r2Top[24], r2Val[20];
  snprintf(r2Top, sizeof(r2Top), "R2 (bot) [%s]", VDIV_UNIT_NAMES[vdivR2Unit]);
  formatVdivResistorLabel(vdivR2ValIdx, vdivR2Unit, r2Val, sizeof(r2Val));
  drawVdivSpinBox(196, r2Top, r2Val, COLOR_ACCENT, COLOR_ACCENT);
}

void handleVoltageDividerScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // 1. Vin SpinBox (y = 110..151)
  if (y >= 110 && y <= 151) {
    int32_t stepMv = VDIV_VIN_STEPS_MV[vdivVinStepIdx];
    if (x <= 50) {
      vdivVinMv -= stepMv;
      if (vdivVinMv < VDIV_VIN_MIN_MV) vdivVinMv = VDIV_VIN_MIN_MV;
      renderCurrentScreen();
    } else if (x >= 190) {
      vdivVinMv += stepMv;
      if (vdivVinMv > VDIV_VIN_MAX_MV) vdivVinMv = VDIV_VIN_MAX_MV;
      renderCurrentScreen();
    } else {
      vdivVinStepIdx = (uint8_t)((vdivVinStepIdx + 1) % 4);
      renderCurrentScreen();
    }
    return;
  }
  // 2. R1 SpinBox (y = 152..193)
  if (y >= 152 && y <= 193) {
    if (x <= 50) {
      stepVdivResistor(vdivR1ValIdx, vdivR1Unit, -1);
      renderCurrentScreen();
    } else if (x >= 190) {
      stepVdivResistor(vdivR1ValIdx, vdivR1Unit, 1);
      renderCurrentScreen();
    } else {
      vdivR1Unit = (uint8_t)((vdivR1Unit + 1) % 3);
      renderCurrentScreen();
    }
    return;
  }
  // 3. R2 SpinBox (y = 194..238)
  if (y >= 194 && y <= 238) {
    if (x <= 50) {
      stepVdivResistor(vdivR2ValIdx, vdivR2Unit, -1);
      renderCurrentScreen();
    } else if (x >= 190) {
      stepVdivResistor(vdivR2ValIdx, vdivR2Unit, 1);
      renderCurrentScreen();
    } else {
      vdivR2Unit = (uint8_t)((vdivR2Unit + 1) % 3);
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_VOLTAGE_DIVIDER_H
