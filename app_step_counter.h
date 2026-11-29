#ifndef APP_STEP_COUNTER_H
#define APP_STEP_COUNTER_H

// ============================================================================
// STEP COUNTER MODULE (SCREEN_STEPS)
// Extracted from VRXFILE-FW-TWatch-S3.ino: BMA423 hardware pedometer sync/reset,
// periodic Flash persistence, background step update, UI, and touch handler.
// ============================================================================

// Periodic save of step counter to Flash (every 10 minutes or on reset)
void saveStepCountToFlash(bool force) {
  lastStepSaveMs = millis();
  if (!force && stepCount == lastSavedStepCount) return;
  if (!settingsPrefs.begin("watch_cfg", false)) return;
  settingsPrefs.putULong("step_cnt", stepCount);
  settingsPrefs.end();
  lastSavedStepCount = stepCount;
}

// Read 32-bit hardware step counter directly from BMA423 STEP_COUNTER_0..3 (0x1E..0x21)
uint32_t readBma423HardwareSteps() {
  if (!bma423Ready) return bma423LastHwSteps;
  Wire.beginTransmission(bma423Addr);
  Wire.write(BMA423_REG_STEP_COUNTER_0);
  if (Wire.endTransmission(false) != 0) return bma423LastHwSteps;
  if (Wire.requestFrom(bma423Addr, (uint8_t)4) != 4) return bma423LastHwSteps;
  uint32_t b0 = Wire.read();
  uint32_t b1 = Wire.read();
  uint32_t b2 = Wire.read();
  uint32_t b3 = Wire.read();
  return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

// Synchronize global stepCount from BMA423 built-in hardware pedometer
void syncBma423HardwareSteps() {
  if (!bma423Ready || !bma423HwPedometerReady) return;
  uint32_t rawHwSteps = readBma423HardwareSteps();
  if (rawHwSteps < bma423HwStepZeroOffset) {
    bma423HwStepZeroOffset = 0;
  }
  bma423LastHwSteps = rawHwSteps - bma423HwStepZeroOffset;
  stepCount = stepCountBase + bma423LastHwSteps;
}

// Reset BMA423 built-in hardware step counter and persisted base offset
void resetBma423HardwareSteps() {
  stepCount = 0;
  stepCountBase = 0;
  bma423LastHwSteps = 0;
  bma423HwStepZeroOffset = 0;
#if HAS_SENSORLIB_BMA423
  if (bma423Ready && bma423HwPedometerReady) {
    bma423Sensor.resetPedometer();
  }
#endif
  if (bma423Ready && bma423HwPedometerReady) {
    bma423HwStepZeroOffset = readBma423HardwareSteps();
  }
}

// Background BMA423 step counter (hardware pedometer when active, low-power fallback otherwise)
void updateStepCounter() {
  if (!bma423Ready || currentScreen == SCREEN_ACCEL_SPEC) return;

  uint32_t now = millis();

  // When BMA423 built-in hardware pedometer is active, sync steps at 1 Hz without 50 Hz CPU polling
  if (bma423HwPedometerReady) {
    if (now - lastHwStepSyncMs >= 1000UL) {
      lastHwStepSyncMs = now;
      syncBma423HardwareSteps();
      if (now - lastStepSaveMs >= STEP_SAVE_INTERVAL_MS) {
        saveStepCountToFlash(false);
      }
    }
    // Only poll raw XYZ registers at high rate when Accel/Inclinometer screens require live vectors
    bool needLiveXyz = (currentScreen == SCREEN_ACCEL || currentScreen == SCREEN_INCLINOMETER);
    uint32_t xyzPollPeriod = needLiveXyz ? 25UL : 1000UL;
    if (now - lastStepPollMs < xyzPollPeriod) return;
    lastStepPollMs = now;
  } else {
    if (now - lastStepPollMs < 20UL) return;
    lastStepPollMs = now;
  }

  Wire.beginTransmission(bma423Addr);
  Wire.write(0x12);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom(bma423Addr, (uint8_t)6) != 6) return;

  uint8_t xl = Wire.read();
  uint8_t xh = Wire.read();
  uint8_t yl = Wire.read();
  uint8_t yh = Wire.read();
  uint8_t zl = Wire.read();
  uint8_t zh = Wire.read();

  int16_t rawX = (int16_t)(((uint16_t)xh << 8) | xl) >> 4;
  int16_t rawY = (int16_t)(((uint16_t)yh << 8) | yl) >> 4;
  int16_t rawZ = (int16_t)(((uint16_t)zh << 8) | zl) >> 4;

  float gx = (float)rawX / 512.0f;
  float gy = (float)rawY / 512.0f;
  float gz = (float)rawZ / 512.0f;

  // Convert acceleration to m/s^2 and record history for Accel. sensor screen
  currentAccelX = gx * GRAVITY_MPS2;
  currentAccelY = gy * GRAVITY_MPS2;
  currentAccelZ = gz * GRAVITY_MPS2;
  uint32_t accelSamplePeriod = (currentScreen == SCREEN_ACCEL) ? 200UL : 1000UL;
  if (now - lastAccelSampleMs >= accelSamplePeriod) {
    lastAccelSampleMs = now;
    recordAccelSample(currentAccelX, currentAccelY, currentAccelZ);
  }

  // Smooth gravity vector and compute tilt angles for Inclinometer (X and Y swapped, X inverted)
  inclFiltGx = inclFiltGx * 0.78f + gx * 0.22f;
  inclFiltGy = inclFiltGy * 0.78f + gy * 0.22f;
  inclFiltGz = inclFiltGz * 0.78f + gz * 0.22f;
  inclAngleX = -atan2f(inclFiltGy, sqrtf(inclFiltGx * inclFiltGx + inclFiltGz * inclFiltGz)) * RAD_TO_DEG;
  inclAngleY = atan2f(inclFiltGx, sqrtf(inclFiltGy * inclFiltGy + inclFiltGz * inclFiltGz)) * RAD_TO_DEG;

  if (!bma423HwPedometerReady) {
    float mag = sqrtf(gx * gx + gy * gy + gz * gz);

    stepBaselineMag = stepBaselineMag * 0.96f + mag * 0.04f;
    stepFilteredMag = stepFilteredMag * 0.65f + mag * 0.35f;
    float dynAcc = stepFilteredMag - stepBaselineMag;

    if (!stepPeakActive && dynAcc > 0.18f && (now - lastStepDetectMs >= 280UL)) {
      stepCount++;
      stepPeakActive = true;
      lastStepDetectMs = now;
    } else if (stepPeakActive && dynAcc < 0.06f) {
      stepPeakActive = false;
    }

    // Automatically save step count to Flash every 10 minutes
    if (now - lastStepSaveMs >= STEP_SAVE_INTERVAL_MS) {
      saveStepCountToFlash(false);
    }
  }
}

// Digit 0 icon in top-right corner to reset step counter
void drawTopRightZeroIcon() {
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, COLOR_WARN);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString("0", 220, 14);
}

// Draw Step counter screen (SCREEN_STEPS)
void drawStepsScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightZeroIcon();

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("STEP COUNTER", 120, 42);

  canvas.drawCircle(120, 134, 62, COLOR_HEX_BORDER);
  canvas.drawCircle(120, 134, 58, COLOR_ACCENT);

  char stepBuf[16];
  snprintf(stepBuf, sizeof(stepBuf), "%" PRIu32, stepCount);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font6);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString(stepBuf, 120, 128);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_BG);
  canvas.drawString("steps", 120, 166);

  canvas.setTextDatum(bottom_center);
  canvas.setFont(&fonts::Font0);
  if (bma423Ready) {
    canvas.setTextColor(bma423HwPedometerReady ? COLOR_GREEN : COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(bma423HwPedometerReady ? "BMA423 HW Pedometer" : "BMA423 Active", 120, 228);
  } else {
    canvas.setTextColor(COLOR_RED, COLOR_BG);
    canvas.drawString("BMA423 Error", 120, 228);
  }
}

// Handle touch tap on Step counter screen (SCREEN_STEPS)
void handleStepsScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (x >= 196 && y <= 34) {
    resetBma423HardwareSteps();
    saveStepCountToFlash(true);
    renderCurrentScreen();
    return;
  }
}

#endif // APP_STEP_COUNTER_H
