#ifndef APP_INCLINOMETER_H
#define APP_INCLINOMETER_H

// ============================================================================
// INCLINOMETER MODULE (SCREEN_INCLINOMETER)
// Extracted from VRXFILE-FW-TWatch-S3.ino:
//   - Low-pass gravity filter & X/Y tilt angle calculation
//   - Bubble level renderer (drawInclinometerScreen)
//   - Periodic refresh helper (updateInclinometerScreen)
//   - Touch handler (handleInclinometerScreenTap)
// ============================================================================

// Smooth gravity vector and compute tilt angles for Inclinometer (X and Y swapped, X inverted)
void updateInclinometerTilt(float gx, float gy, float gz) {
  inclFiltGx = inclFiltGx * 0.78f + gx * 0.22f;
  inclFiltGy = inclFiltGy * 0.78f + gy * 0.22f;
  inclFiltGz = inclFiltGz * 0.78f + gz * 0.22f;
  inclAngleX = -atan2f(inclFiltGy, sqrtf(inclFiltGx * inclFiltGx + inclFiltGz * inclFiltGz)) * RAD_TO_DEG;
  inclAngleY = atan2f(inclFiltGx, sqrtf(inclFiltGy * inclFiltGy + inclFiltGz * inclFiltGz)) * RAD_TO_DEG;
}

// Draw bubble Inclinometer screen (SCREEN_INCLINOMETER)
void drawInclinometerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  const int16_t cx = 120;
  const int16_t cy = 109;
  const int16_t outerR = 65;
  const int16_t innerR = 61;
  const int16_t bubbleR = 10;
  const int16_t maxTravel = innerR - bubbleR - 3;

  bool isLevel = bma423Ready && (fabsf(inclAngleX) <= 1.5f) && (fabsf(inclAngleY) <= 1.5f);

  // Header / level indicator below top status bar
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  if (!bma423Ready) {
    canvas.setTextColor(COLOR_RED, COLOR_BG);
    canvas.drawString("BMA423 ERROR", 120, 32);
  } else if (isLevel) {
    canvas.setTextColor(COLOR_GREEN, COLOR_BG);
    canvas.drawString("LEVEL", 120, 32);
  } else {
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("INCLINOMETER", 120, 32);
  }

  // Outer housing and fluid disc of bubble level
  uint16_t bezelCol = isLevel ? COLOR_GREEN : COLOR_ACCENT;
  canvas.fillCircle(cx, cy, outerR, COLOR_HEX_FILL);
  canvas.drawCircle(cx, cy, outerR, COLOR_HEX_BORDER);
  canvas.drawCircle(cx, cy, outerR - 1, bezelCol);
  canvas.fillCircle(cx, cy, innerR, 0x09C4);
  canvas.fillCircle(cx, cy, 44, 0x0AC5);

  // Concentric angle rings (15, 30, 45 deg) and crosshair
  canvas.drawCircle(cx, cy, 48, 0x1D48);
  canvas.drawCircle(cx, cy, 32, 0x1D48);
  canvas.drawCircle(cx, cy, 16, 0x2E8A);

  canvas.drawLine(cx - innerR + 3, cy, cx + innerR - 3, cy, 0x1D48);
  canvas.drawLine(cx, cy - innerR + 3, cx, cy + innerR - 3, 0x1D48);

  // Axis tick marks every 15 degrees
  for (int16_t step = 16; step <= 48; step += 16) {
    canvas.drawLine(cx - step, cy - 3, cx - step, cy + 3, 0x2E8A);
    canvas.drawLine(cx + step, cy - 3, cx + step, cy + 3, 0x2E8A);
    canvas.drawLine(cx - 3, cy - step, cx + 3, cy - step, 0x2E8A);
    canvas.drawLine(cx - 3, cy + step, cx + 3, cy + step, 0x2E8A);
  }

  // Air bubble position (bubble floats toward the raised side on tilt)
  float normX = -inclAngleX / 45.0f;
  float normY = -inclAngleY / 45.0f;
  float normDist = sqrtf(normX * normX + normY * normY);
  if (normDist > 1.0f) {
    normX /= normDist;
    normY /= normDist;
  }

  int16_t bx = cx + (int16_t)roundf(normX * (float)maxTravel);
  int16_t by = cy + (int16_t)roundf(normY * (float)maxTravel);

  // Draw bubble with drop shadow and specular highlight
  if (bma423Ready) {
    uint16_t bubbleFill = isLevel ? 0x67E8 : ((fabsf(inclAngleX) > 25.0f || fabsf(inclAngleY) > 25.0f) ? COLOR_WARN : 0x47FE);
    uint16_t bubbleCore = isLevel ? 0xAFE9 : ((fabsf(inclAngleX) > 25.0f || fabsf(inclAngleY) > 25.0f) ? 0xFE60 : 0x9FFF);

    canvas.fillCircle(bx + 2, by + 2, bubbleR, 0x0102);
    canvas.fillCircle(bx, by, bubbleR, bubbleFill);
    canvas.fillCircle(bx - 1, by - 1, bubbleR - 3, bubbleCore);
    canvas.drawCircle(bx, by, bubbleR, COLOR_TEXT);
    canvas.fillCircle(bx - 3, by - 3, 2, COLOR_TEXT);
    canvas.drawPixel(bx - 5, by - 5, COLOR_TEXT);
  }

  // Center bullseye reference ring over fluid and bubble
  uint16_t targetCol = isLevel ? COLOR_GREEN : COLOR_TEXT;
  canvas.drawCircle(cx, cy, bubbleR + 3, targetCol);
  canvas.drawLine(cx - 4, cy, cx + 4, cy, targetCol);
  canvas.drawLine(cx, cy - 4, cx, cy + 4, targetCol);

  // Bottom numeric readout panel for X and Y tilt angles
  int16_t boxY = 182;
  int16_t boxW = 108;
  int16_t boxH = 50;
  int16_t leftBoxX  = 8;
  int16_t rightBoxX = 124;

  bool xLevel = bma423Ready && (fabsf(inclAngleX) <= 1.5f);
  bool yLevel = bma423Ready && (fabsf(inclAngleY) <= 1.5f);

  canvas.fillRoundRect(leftBoxX, boxY, boxW, boxH, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(leftBoxX, boxY, boxW, boxH, 6, xLevel ? COLOR_GREEN : COLOR_ACCENT);

  canvas.fillRoundRect(rightBoxX, boxY, boxW, boxH, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(rightBoxX, boxY, boxW, boxH, 6, yLevel ? COLOR_GREEN : COLOR_ACCENT);

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("X ANGLE", leftBoxX + boxW / 2, boxY + 5);
  canvas.drawString("Y ANGLE", rightBoxX + boxW / 2, boxY + 5);

  char bufX[16];
  char bufY[16];
  if (bma423Ready) {
    float dispX = (fabsf(inclAngleX) < 0.05f) ? 0.0f : inclAngleX;
    float dispY = (fabsf(inclAngleY) < 0.05f) ? 0.0f : inclAngleY;
    snprintf(bufX, sizeof(bufX), "%+.1f", dispX);
    snprintf(bufY, sizeof(bufY), "%+.1f", dispY);
  } else {
    snprintf(bufX, sizeof(bufX), "--.-");
    snprintf(bufY, sizeof(bufY), "--.-");
  }

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);

  uint16_t colX = bma423Ready ? (xLevel ? COLOR_GREEN : COLOR_TEXT) : COLOR_RED;
  int16_t xCenter = leftBoxX + boxW / 2 - 4;
  canvas.setTextColor(colX, COLOR_HEX_FILL);
  canvas.drawString(bufX, xCenter, boxY + 32);
  int16_t degX1 = xCenter + canvas.textWidth(bufX) / 2 + 5;
  canvas.drawCircle(degX1, boxY + 23, 2, colX);

  uint16_t colY = bma423Ready ? (yLevel ? COLOR_GREEN : COLOR_TEXT) : COLOR_RED;
  int16_t yCenter = rightBoxX + boxW / 2 - 4;
  canvas.setTextColor(colY, COLOR_HEX_FILL);
  canvas.drawString(bufY, yCenter, boxY + 32);
  int16_t degX2 = yCenter + canvas.textWidth(bufY) / 2 + 5;
  canvas.drawCircle(degX2, boxY + 23, 2, colY);
}

// Smooth bubble Inclinometer refresh (~20 Hz) while screen is open
void updateInclinometerScreen(uint32_t now) {
  if (now - lastInclDrawMs >= 50UL) {
    lastInclDrawMs = now;
    renderCurrentScreen();
  }
}

// Handle taps on SCREEN_INCLINOMETER
void handleInclinometerScreenTap(int16_t x, int16_t y) {
  // Exit to main menu on top-left X tap
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_INCLINOMETER_H
