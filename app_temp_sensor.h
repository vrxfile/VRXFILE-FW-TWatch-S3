#ifndef APP_TEMP_SENSOR_H
#define APP_TEMP_SENSOR_H

// ============================================================================
// TEMP. SENSOR MODULE (ESP32, BMA423, AXP2101 MULTI-TRACE GRAPH & C/K/F UI)
// ============================================================================

// Read ESP32, BMA423, and AXP2101 temperatures (in deg C) and append to history (1 Hz)
void recordEsp32TempSample() {
  float tC = temperatureRead();
  if (isnan(tC) || tC < -60.0f || tC > 150.0f) {
    tC = currentTempC;
  }
  currentTempC = tC;

  float bmaC = currentBmaTempC;
  bool bmaOk = readBma423TempC(bmaC);
  if (bmaOk) {
    currentBmaTempC = bmaC;
    bmaTempValid = true;
  }

  float axpC = currentAxpTempC;
  bool axpOk = readAxp2101TempC(axpC);
  if (axpOk) {
    currentAxpTempC = axpC;
    axpTempValid = true;
  }

  if (tempHistoryCount < TEMP_HISTORY_MAX) {
    tempHistoryC[tempHistoryCount]        = tC;
    bmaTempHistoryC[tempHistoryCount]     = currentBmaTempC;
    bmaTempHistoryValid[tempHistoryCount] = bmaTempValid;
    axpTempHistoryC[tempHistoryCount]     = currentAxpTempC;
    axpTempHistoryValid[tempHistoryCount] = axpTempValid;
    tempHistoryCount++;
  } else {
    for (uint8_t i = 0; i + 1 < TEMP_HISTORY_MAX; i++) {
      tempHistoryC[i]        = tempHistoryC[i + 1];
      bmaTempHistoryC[i]     = bmaTempHistoryC[i + 1];
      bmaTempHistoryValid[i] = bmaTempHistoryValid[i + 1];
      axpTempHistoryC[i]     = axpTempHistoryC[i + 1];
      axpTempHistoryValid[i] = axpTempHistoryValid[i + 1];
    }
    tempHistoryC[TEMP_HISTORY_MAX - 1]        = tC;
    bmaTempHistoryC[TEMP_HISTORY_MAX - 1]     = currentBmaTempC;
    bmaTempHistoryValid[TEMP_HISTORY_MAX - 1] = bmaTempValid;
    axpTempHistoryC[TEMP_HISTORY_MAX - 1]     = currentAxpTempC;
    axpTempHistoryValid[TEMP_HISTORY_MAX - 1] = axpTempValid;
  }
}

// Convert temperature from deg C to selected display unit (C, K, F)
float convertTempFromC(float tempC, TempDisplayUnit unit) {
  if (unit == TEMP_UNIT_K) return tempC + 273.15f;
  if (unit == TEMP_UNIT_F) return tempC * 1.8f + 32.0f;
  return tempC;
}

// Draw Temp. sensor screen (ESP32 red + BMA423 orange + AXP2101 yellow traces + 3-temp C/K/F boxes)
void drawTempSensorScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  const char* unitTag = (tempGraphUnit == TEMP_UNIT_C) ? "C" : ((tempGraphUnit == TEMP_UNIT_K) ? "K" : "F");
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);

  canvas.fillRect(42, 33, 5, 5, COLOR_RED);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString("ESP32", 49, 35);

  canvas.fillRect(83, 33, 5, 5, COLOR_ORANGE);
  canvas.setTextColor(COLOR_ORANGE, COLOR_BG);
  canvas.drawString("BMA423", 90, 35);

  canvas.fillRect(130, 33, 5, 5, COLOR_YELLOW);
  canvas.setTextColor(COLOR_YELLOW, COLOR_BG);
  canvas.drawString("AXP2101", 137, 35);

  char unitBuf[8];
  snprintf(unitBuf, sizeof(unitBuf), "(%s)", unitTag);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString(unitBuf, 234, 35);

  // Plot area in center of screen
  const int16_t gx = 42, gy = 43, gw = 192, gh = 117;
  canvas.fillRoundRect(gx, gy, gw, gh, 4, COLOR_TOPBAR);
  canvas.drawRoundRect(gx, gy, gw, gh, 4, COLOR_HEX_BORDER);

  // Auto-scale Y axis across all three curves (ESP32, BMA423, and AXP2101)
  float minVal = convertTempFromC(currentTempC, tempGraphUnit);
  float maxVal = minVal;
  if (bmaTempValid) {
    float bv = convertTempFromC(currentBmaTempC, tempGraphUnit);
    if (bv < minVal) minVal = bv;
    if (bv > maxVal) maxVal = bv;
  }
  if (axpTempValid) {
    float av = convertTempFromC(currentAxpTempC, tempGraphUnit);
    if (av < minVal) minVal = av;
    if (av > maxVal) maxVal = av;
  }
  for (uint8_t i = 0; i < tempHistoryCount; i++) {
    float v = convertTempFromC(tempHistoryC[i], tempGraphUnit);
    if (v < minVal) minVal = v;
    if (v > maxVal) maxVal = v;
    if (bmaTempHistoryValid[i]) {
      float bv = convertTempFromC(bmaTempHistoryC[i], tempGraphUnit);
      if (bv < minVal) minVal = bv;
      if (bv > maxVal) maxVal = bv;
    }
    if (axpTempHistoryValid[i]) {
      float av = convertTempFromC(axpTempHistoryC[i], tempGraphUnit);
      if (av < minVal) minVal = av;
      if (av > maxVal) maxVal = av;
    }
  }

  float minSpan = (tempGraphUnit == TEMP_UNIT_F) ? 1.8f : 1.0f;
  float span = maxVal - minVal;
  if (span < minSpan) {
    float mid = (maxVal + minVal) * 0.5f;
    minVal = mid - minSpan * 0.5f;
    maxVal = mid + minSpan * 0.5f;
  } else {
    float pad = span * 0.15f;
    minVal -= pad;
    maxVal += pad;
  }
  float midVal = (minVal + maxVal) * 0.5f;

  // Horizontal grid and Y-axis labels on left
  const int16_t plotTop = gy + 8;
  const int16_t plotBot = gy + gh - 8;
  const int16_t plotMid = (plotTop + plotBot) / 2;

  for (int16_t x = gx + 4; x < gx + gw - 4; x += 6) {
    canvas.drawPixel(x, plotTop, COLOR_HEX_BORDER);
    canvas.drawPixel(x, plotMid, COLOR_HEX_BORDER);
    canvas.drawPixel(x, plotBot, COLOR_HEX_BORDER);
  }

  char scaleBuf[12];
  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  snprintf(scaleBuf, sizeof(scaleBuf), "%.1f", maxVal);
  canvas.drawString(scaleBuf, gx - 4, plotTop);
  snprintf(scaleBuf, sizeof(scaleBuf), "%.1f", midVal);
  canvas.drawString(scaleBuf, gx - 4, plotMid);
  snprintf(scaleBuf, sizeof(scaleBuf), "%.1f", minVal);
  canvas.drawString(scaleBuf, gx - 4, plotBot);

  // Temperature trend lines: AXP2101 (yellow), BMA423 (orange), and ESP32 (red)
  if (tempHistoryCount > 0) {
    const int16_t plotLeft  = gx + 5;
    const int16_t plotRight = gx + gw - 5;
    const float denom = (maxVal - minVal);
    uint8_t denomIdx = (tempHistoryCount > 1) ? (uint8_t)(tempHistoryCount - 1) : 1;

    // 1. Third trace: AXP2101 PMU die temperature (yellow)
    bool hasPrevAxp = false;
    int16_t prevAxpPx = plotLeft;
    int16_t prevAxpPy = plotMid;
    for (uint8_t i = 0; i < tempHistoryCount; i++) {
      if (!axpTempHistoryValid[i]) continue;
      float av = convertTempFromC(axpTempHistoryC[i], tempGraphUnit);
      float norm = (denom > 1e-4f) ? ((av - minVal) / denom) : 0.5f;
      if (norm < 0.0f) norm = 0.0f;
      if (norm > 1.0f) norm = 1.0f;

      int16_t px = (tempHistoryCount == 1)
                     ? (int16_t)((plotLeft + plotRight) / 2)
                     : (int16_t)(plotLeft + ((int32_t)i * (plotRight - plotLeft)) / denomIdx);
      int16_t py = (int16_t)(plotBot - (int16_t)(norm * (float)(plotBot - plotTop) + 0.5f));

      if (hasPrevAxp) {
        canvas.drawLine(prevAxpPx, prevAxpPy, px, py, COLOR_YELLOW);
        canvas.drawLine(prevAxpPx, prevAxpPy - 1, px, py - 1, COLOR_YELLOW);
      }
      prevAxpPx = px;
      prevAxpPy = py;
      hasPrevAxp = true;
    }
    if (hasPrevAxp) {
      canvas.fillCircle(prevAxpPx, prevAxpPy, 3, COLOR_YELLOW);
    }

    // 2. Secondary trace: BMA423 (orange)
    bool hasPrevBma = false;
    int16_t prevBmaPx = plotLeft;
    int16_t prevBmaPy = plotMid;
    for (uint8_t i = 0; i < tempHistoryCount; i++) {
      if (!bmaTempHistoryValid[i]) continue;
      float bv = convertTempFromC(bmaTempHistoryC[i], tempGraphUnit);
      float norm = (denom > 1e-4f) ? ((bv - minVal) / denom) : 0.5f;
      if (norm < 0.0f) norm = 0.0f;
      if (norm > 1.0f) norm = 1.0f;

      int16_t px = (tempHistoryCount == 1)
                     ? (int16_t)((plotLeft + plotRight) / 2)
                     : (int16_t)(plotLeft + ((int32_t)i * (plotRight - plotLeft)) / denomIdx);
      int16_t py = (int16_t)(plotBot - (int16_t)(norm * (float)(plotBot - plotTop) + 0.5f));

      if (hasPrevBma) {
        canvas.drawLine(prevBmaPx, prevBmaPy, px, py, COLOR_ORANGE);
        canvas.drawLine(prevBmaPx, prevBmaPy - 1, px, py - 1, COLOR_ORANGE);
      }
      prevBmaPx = px;
      prevBmaPy = py;
      hasPrevBma = true;
    }
    if (hasPrevBma) {
      canvas.fillCircle(prevBmaPx, prevBmaPy, 3, COLOR_ORANGE);
    }

    // 3. Primary trace: ESP32 (red)
    int16_t prevPx = plotLeft;
    int16_t prevPy = plotMid;
    for (uint8_t i = 0; i < tempHistoryCount; i++) {
      float v = convertTempFromC(tempHistoryC[i], tempGraphUnit);
      float norm = (denom > 1e-4f) ? ((v - minVal) / denom) : 0.5f;
      if (norm < 0.0f) norm = 0.0f;
      if (norm > 1.0f) norm = 1.0f;

      int16_t px = (tempHistoryCount == 1)
                     ? (int16_t)((plotLeft + plotRight) / 2)
                     : (int16_t)(plotLeft + ((int32_t)i * (plotRight - plotLeft)) / denomIdx);
      int16_t py = (int16_t)(plotBot - (int16_t)(norm * (float)(plotBot - plotTop) + 0.5f));

      if (i > 0) {
        canvas.drawLine(prevPx, prevPy, px, py, COLOR_RED);
        canvas.drawLine(prevPx, prevPy - 1, px, py - 1, COLOR_RED);
      }
      prevPx = px;
      prevPy = py;
    }
    canvas.fillCircle(prevPx, prevPy, 3, COLOR_RED);
  }

  // Bottom 3 numeric boxes (C, K, F): three temperatures in each (ESP32, BMA423, AXP2101)
  float espVals[3] = {
    currentTempC,
    convertTempFromC(currentTempC, TEMP_UNIT_K),
    convertTempFromC(currentTempC, TEMP_UNIT_F)
  };
  float bmaVals[3] = {
    currentBmaTempC,
    convertTempFromC(currentBmaTempC, TEMP_UNIT_K),
    convertTempFromC(currentBmaTempC, TEMP_UNIT_F)
  };
  float axpVals[3] = {
    currentAxpTempC,
    convertTempFromC(currentAxpTempC, TEMP_UNIT_K),
    convertTempFromC(currentAxpTempC, TEMP_UNIT_F)
  };
  const char* labels[3] = {"C", "K", "F"};

  for (uint8_t u = 0; u < 3; u++) {
    int16_t bx = (int16_t)(6 + u * 77);
    int16_t by = 164;
    int16_t bw = 74;
    int16_t bh = 72;
    bool active = ((uint8_t)tempGraphUnit == u);
    uint16_t fillCol = active ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t bordCol = active ? COLOR_ACCENT : COLOR_HEX_BORDER;

    canvas.fillRoundRect(bx, by, bw, bh, 6, fillCol);
    canvas.drawRoundRect(bx, by, bw, bh, 6, bordCol);

    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(active ? COLOR_ACCENT : COLOR_SUBTEXT, fillCol);
    canvas.drawString(labels[u], bx + bw / 2, by + 3);
    if (u != 1) {
      canvas.drawCircle(bx + bw / 2 - 7, by + 5, 1, active ? COLOR_ACCENT : COLOR_SUBTEXT);
    }

    // Row 1: ESP32 temperature (red marker)
    char espBuf[12];
    snprintf(espBuf, sizeof(espBuf), "%.1f", espVals[u]);
    canvas.fillRect(bx + 6, by + 21, 4, 4, COLOR_RED);
    canvas.setTextDatum(middle_right);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(active ? COLOR_TEXT : COLOR_SUBTEXT, fillCol);
    canvas.drawString(espBuf, bx + bw - 5, by + 23);

    // Row 2: BMA423 temperature (orange marker)
    char bmaBuf[12];
    if (bmaTempValid) {
      snprintf(bmaBuf, sizeof(bmaBuf), "%.1f", bmaVals[u]);
    } else {
      snprintf(bmaBuf, sizeof(bmaBuf), "--.-");
    }
    canvas.fillRect(bx + 6, by + 39, 4, 4, COLOR_ORANGE);
    canvas.setTextDatum(middle_right);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(bmaTempValid ? COLOR_ORANGE : COLOR_SUBTEXT, fillCol);
    canvas.drawString(bmaBuf, bx + bw - 5, by + 41);

    // Row 3: AXP2101 temperature (yellow marker)
    char axpBuf[12];
    if (axpTempValid) {
      snprintf(axpBuf, sizeof(axpBuf), "%.1f", axpVals[u]);
    } else {
      snprintf(axpBuf, sizeof(axpBuf), "--.-");
    }
    canvas.fillRect(bx + 6, by + 57, 4, 4, COLOR_YELLOW);
    canvas.setTextDatum(middle_right);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(axpTempValid ? COLOR_YELLOW : COLOR_SUBTEXT, fillCol);
    canvas.drawString(axpBuf, bx + bw - 5, by + 59);
  }
}

void handleTempSensorScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Tap C, K, or F at bottom to switch chart temperature units
  if (y >= 164) {
    if (x < 82) {
      tempGraphUnit = TEMP_UNIT_C;
    } else if (x < 158) {
      tempGraphUnit = TEMP_UNIT_K;
    } else {
      tempGraphUnit = TEMP_UNIT_F;
    }
    renderCurrentScreen();
    return;
  }
}

#endif // APP_TEMP_SENSOR_H
