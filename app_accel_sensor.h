#ifndef APP_ACCEL_SENSOR_H
#define APP_ACCEL_SENSOR_H

// ============================================================================
// ACCEL. SENSOR MODULE (3-AXIS BMA423 m/s^2 RING BUFFER, GRAPH & TOUCH UI)
// ============================================================================

// Record 3-axis acceleration sample (m/s^2) into Accel. sensor ring buffer
void recordAccelSample(float ax, float ay, float az) {
  currentAccelX = ax;
  currentAccelY = ay;
  currentAccelZ = az;

  if (accelHistoryCount < ACCEL_HISTORY_MAX) {
    accelHistoryX[accelHistoryCount] = ax;
    accelHistoryY[accelHistoryCount] = ay;
    accelHistoryZ[accelHistoryCount] = az;
    accelHistoryCount++;
  } else {
    for (uint8_t i = 1; i < ACCEL_HISTORY_MAX; i++) {
      accelHistoryX[i - 1] = accelHistoryX[i];
      accelHistoryY[i - 1] = accelHistoryY[i];
      accelHistoryZ[i - 1] = accelHistoryZ[i];
    }
    accelHistoryX[ACCEL_HISTORY_MAX - 1] = ax;
    accelHistoryY[ACCEL_HISTORY_MAX - 1] = ay;
    accelHistoryZ[ACCEL_HISTORY_MAX - 1] = az;
  }
}

// Draw Accel. sensor screen (3 colored X/Y/Z curves in m/s^2 and 3 numeric boxes below)
void drawAccelSensorScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // 3-axis legend (X - red, Y - green, Z - cyan) and m/s^2 unit
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.fillCircle(44, 35, 3, COLOR_RED);
  canvas.setTextColor(COLOR_RED, COLOR_BG);
  canvas.drawString("X", 50, 35);

  canvas.fillCircle(72, 35, 3, COLOR_GREEN);
  canvas.setTextColor(COLOR_GREEN, COLOR_BG);
  canvas.drawString("Y", 78, 35);

  canvas.fillCircle(100, 35, 3, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("Z", 106, 35);

  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("ACCEL (m/s2)", 233, 35);

  // Plot area in center of screen
  const int16_t gx = 42, gy = 43, gw = 192, gh = 131;
  canvas.fillRoundRect(gx, gy, gw, gh, 4, COLOR_TOPBAR);
  canvas.drawRoundRect(gx, gy, gw, gh, 4, COLOR_HEX_BORDER);

  // Auto-scale Y axis across all three X, Y, Z curves
  float minVal = currentAccelX;
  float maxVal = currentAccelX;
  if (currentAccelY < minVal) minVal = currentAccelY;
  if (currentAccelY > maxVal) maxVal = currentAccelY;
  if (currentAccelZ < minVal) minVal = currentAccelZ;
  if (currentAccelZ > maxVal) maxVal = currentAccelZ;

  for (uint8_t i = 0; i < accelHistoryCount; i++) {
    float vx = accelHistoryX[i];
    float vy = accelHistoryY[i];
    float vz = accelHistoryZ[i];
    if (vx < minVal) minVal = vx;
    if (vx > maxVal) maxVal = vx;
    if (vy < minVal) minVal = vy;
    if (vy > maxVal) maxVal = vy;
    if (vz < minVal) minVal = vz;
    if (vz > maxVal) maxVal = vz;
  }

  float minSpan = 2.0f;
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

  // Draw 3 curves: X (red), Y (green), Z (cyan)
  if (accelHistoryCount > 0) {
    const int16_t plotLeft  = gx + 5;
    const int16_t plotRight = gx + gw - 5;
    const float denom = (maxVal - minVal);
    uint8_t denomIdx = (accelHistoryCount > 1) ? (uint8_t)(accelHistoryCount - 1) : 1;

    const float* series[3] = { accelHistoryX, accelHistoryY, accelHistoryZ };
    const uint16_t colors[3] = { COLOR_RED, COLOR_GREEN, COLOR_ACCENT };

    for (uint8_t axis = 0; axis < 3; axis++) {
      int16_t prevPx = plotLeft;
      int16_t prevPy = plotMid;
      for (uint8_t i = 0; i < accelHistoryCount; i++) {
        float v = series[axis][i];
        float norm = (denom > 1e-4f) ? ((v - minVal) / denom) : 0.5f;
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;

        int16_t px = (accelHistoryCount == 1)
                       ? (int16_t)((plotLeft + plotRight) / 2)
                       : (int16_t)(plotLeft + ((int32_t)i * (plotRight - plotLeft)) / denomIdx);
        int16_t py = (int16_t)(plotBot - (int16_t)(norm * (float)(plotBot - plotTop) + 0.5f));

        if (i > 0) {
          canvas.drawLine(prevPx, prevPy, px, py, colors[axis]);
          canvas.drawLine(prevPx, prevPy - 1, px, py - 1, colors[axis]);
        }
        prevPx = px;
        prevPy = py;
      }
      canvas.fillCircle(prevPx, prevPy, 3, colors[axis]);
    }
  }

  // Bottom 3 numeric boxes for X, Y, Z axes in m/s^2
  const char* axisNames[3] = { "X", "Y", "Z" };
  const uint16_t axisCols[3] = { COLOR_RED, COLOR_GREEN, COLOR_ACCENT };
  float vals[3] = { currentAccelX, currentAccelY, currentAccelZ };

  char valBuf[16];
  for (uint8_t u = 0; u < 3; u++) {
    int16_t bx = (int16_t)(6 + u * 77);
    int16_t by = 179;
    int16_t bw = 74;
    int16_t bh = 56;

    canvas.fillRoundRect(bx, by, bw, bh, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(bx, by, bw, bh, 6, axisCols[u]);

    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(axisCols[u], COLOR_HEX_FILL);
    canvas.drawString(axisNames[u], bx + bw / 2, by + 5);

    snprintf(valBuf, sizeof(valBuf), "%+.2f", vals[u]);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(valBuf, bx + bw / 2, by + 29);

    canvas.setTextDatum(bottom_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("m/s2", bx + bw / 2, by + bh - 4);
  }
}

void handleAccelSensorScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_ACCEL_SENSOR_H
