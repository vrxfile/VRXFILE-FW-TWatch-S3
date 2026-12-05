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

// Stationary-safe step detector runtime state (prevents phantom steps on table in sleep)
static bool     stepFilterSeeded      = false;
static float    stepValleyDynAcc      = 0.0f;
static uint8_t  stepPendingCount      = 0;
static bool     stepWalkingConfirmed  = false;
static uint32_t stepLastCandidateMs   = 0;

static const uint8_t  STEP_CONFIRM_MIN_STEPS   = 3;
static const uint32_t STEP_CADENCE_MIN_MS      = 280UL;
static const uint32_t STEP_CADENCE_MAX_MS      = 1600UL;
static const float    STEP_PEAK_THRESHOLD_G    = 0.20f;
static const float    STEP_VALLEY_THRESHOLD_G  = 0.05f;
static const float    STEP_SWING_MIN_G         = 0.24f;
static const float    STEP_BATCH_STILL_RANGE_G = 0.22f;
static const uint16_t BMA423_FIFO_MAX_FRAMES   = 170; // 1020 bytes / 6 bytes per XYZ frame

static void resetStepDetectorRuntimeState() {
  stepFilterSeeded     = false;
  stepPeakActive       = false;
  stepValleyDynAcc     = 0.0f;
  stepPendingCount     = 0;
  stepWalkingConfirmed = false;
}

// Validate a 6-byte BMA423 XYZ frame and reject 0x8000 over-read sentinels, all-zero, or 0xFF bus glitches
static bool decodeValidBma423Frame(uint8_t xl, uint8_t xh, uint8_t yl, uint8_t yh, uint8_t zl, uint8_t zh,
                                   int16_t &rawX, int16_t &rawY, int16_t &rawZ, float &outMag) {
  if (xl == 0x00 && xh == 0x00 && yl == 0x00 && yh == 0x00 && zl == 0x00 && zh == 0x00) return false;
  if (xl == 0xFF && xh == 0xFF && yl == 0xFF && yh == 0xFF && zl == 0xFF && zh == 0xFF) return false;
  // BMA423 headerless FIFO over-read dummy marker is 0x8000 (-2048 after >> 4) on any axis
  rawX = (int16_t)(((uint16_t)xh << 8) | xl) >> 4;
  rawY = (int16_t)(((uint16_t)yh << 8) | yl) >> 4;
  rawZ = (int16_t)(((uint16_t)zh << 8) | zl) >> 4;
  if (rawX == -2048 || rawY == -2048 || rawZ == -2048) return false;
  if (rawX == 2047 && rawY == 2047 && rawZ == 2047) return false;

  float gx = (float)rawX / 512.0f;
  float gy = (float)rawY / 512.0f;
  float gz = (float)rawZ / 512.0f;
  outMag = sqrtf(gx * gx + gy * gy + gz * gz);
  if (outMag < 0.35f || outMag > 4.50f) return false;
  return true;
}

// Read 32-bit hardware step counter from BMA423 (SensorLib API or direct 0x1E..0x21 burst)
uint32_t readBma423HardwareSteps() {
  if (!bma423Ready) return bma423LastHwSteps + bma423HwStepZeroOffset;
#if HAS_SENSORLIB_BMA423
  if (bma423HwPedometerReady) {
    uint32_t hwVal = bma423Sensor.getPedometerCounter();
    if (hwVal == 0xFFFFFFFFUL) return bma423LastHwSteps + bma423HwStepZeroOffset;
    return hwVal;
  }
#endif
  // Verify BMA423 responds cleanly on I2C before reading counter burst
  if (readRegI2C(Wire, bma423Addr, 0x00) != 0x13) {
    return bma423LastHwSteps + bma423HwStepZeroOffset;
  }
  Wire.beginTransmission(bma423Addr);
  Wire.write(BMA423_REG_STEP_COUNTER_0);
  if (Wire.endTransmission(false) != 0) return bma423LastHwSteps + bma423HwStepZeroOffset;
  if (Wire.requestFrom(bma423Addr, (uint8_t)4) != 4) return bma423LastHwSteps + bma423HwStepZeroOffset;
  uint32_t b0 = Wire.read();
  uint32_t b1 = Wire.read();
  uint32_t b2 = Wire.read();
  uint32_t b3 = Wire.read();
  uint32_t val = b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
  if (val == 0xFFFFFFFFUL) return bma423LastHwSteps + bma423HwStepZeroOffset;
  return val;
}

// Stationary-safe, cadence-validated step detector used in both active mode and Light Sleep FIFO drain
void processStepDetectorSample(float gx, float gy, float gz, uint32_t sampleMs) {
  float mag = sqrtf(gx * gx + gy * gy + gz * gz);
  if (mag < 0.35f || mag > 4.50f) return;

  if (!stepFilterSeeded) {
    stepBaselineMag      = mag;
    stepFilteredMag      = mag;
    stepFilterSeeded     = true;
    stepPeakActive       = false;
    stepValleyDynAcc     = 0.0f;
    stepLastCandidateMs  = sampleMs;
    return;
  }

  stepBaselineMag = stepBaselineMag * 0.96f + mag * 0.04f;
  stepFilteredMag = stepFilteredMag * 0.65f + mag * 0.35f;
  float dynAcc = stepFilteredMag - stepBaselineMag;

  // Expire unconfirmed candidate steps after walking cadence timeout
  if ((stepPendingCount > 0 || stepWalkingConfirmed) &&
      (uint32_t)(sampleMs - stepLastCandidateMs) > STEP_CADENCE_MAX_MS) {
    stepPendingCount     = 0;
    stepWalkingConfirmed = false;
  }

  if (!stepPeakActive && dynAcc < stepValleyDynAcc) {
    stepValleyDynAcc = dynAcc;
  }

  if (!stepPeakActive &&
      dynAcc > STEP_PEAK_THRESHOLD_G &&
      (dynAcc - stepValleyDynAcc) >= STEP_SWING_MIN_G &&
      (uint32_t)(sampleMs - lastStepDetectMs) >= STEP_CADENCE_MIN_MS) {
    stepPeakActive   = true;
    lastStepDetectMs = sampleMs;

    if (stepWalkingConfirmed) {
      stepCount++;
    } else {
      if (stepPendingCount > 0 && (uint32_t)(sampleMs - stepLastCandidateMs) > STEP_CADENCE_MAX_MS) {
        stepPendingCount = 0;
      }
      stepPendingCount++;
      if (stepPendingCount >= STEP_CONFIRM_MIN_STEPS) {
        stepCount += stepPendingCount;
        stepPendingCount     = 0;
        stepWalkingConfirmed = true;
      }
    }
    stepLastCandidateMs = sampleMs;
  } else if (stepPeakActive && dynAcc < STEP_VALLEY_THRESHOLD_G) {
    stepPeakActive   = false;
    stepValleyDynAcc = dynAcc;
  }
}

// Read 14-bit byte count currently stored in BMA423 hardware FIFO (0x24..0x25)
uint16_t bma423ReadFifoLength() {
  if (!bma423Ready) return 0;
  Wire.beginTransmission(bma423Addr);
  Wire.write(BMA423_REG_FIFO_LENGTH_0);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(bma423Addr, (uint8_t)2) != 2) return 0;
  uint16_t l0 = Wire.read();
  uint16_t l1 = Wire.read() & 0x3F;
  return l0 | (l1 << 8);
}

// Configure BMA423 hardware 1024-byte FIFO (headerless XYZ stream at 25 Hz) before ESP32 Light Sleep
// Used when SensorLib ASIC microcode is not active so steps keep counting while CPU sleeps.
void bma423EnterSleepStepMode() {
  if (!bma423Ready) return;
  resetStepDetectorRuntimeState();
  if (bma423HwPedometerReady) {
    // ASIC pedometer runs autonomously inside BMA423 during sleep; keep duty-cycled 50 Hz + adv_power_save
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);
    bma423SleepFifoActive = false;
    return;
  }
  // Exit advanced power save while configuring FIFO registers
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
  delay(2);
  // 25 Hz ODR, duty-cycled normal averaging (0x26), +/-4g range (0x01), acc_en (0x04)
  writeRegI2C(Wire, bma423Addr, 0x40, 0x26);
  writeRegI2C(Wire, bma423Addr, 0x41, 0x01);
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CTRL, 0x04);
  // FIFO_CONFIG_0 (0x48): stream mode (stop_on_full = 0)
  writeRegI2C(Wire, bma423Addr, BMA423_REG_FIFO_CONFIG_0, 0x00);
  // FIFO_CONFIG_1 (0x49): fifo_acc_en = 1 (bit 6), headerless (bit 4 = 0) -> 0x40 (6 bytes/sample)
  writeRegI2C(Wire, bma423Addr, BMA423_REG_FIFO_CONFIG_1, 0x40);
  // Flush stale FIFO frames via CMD (0x7E) = 0xB0
  writeRegI2C(Wire, bma423Addr, BMA423_REG_CMD, 0xB0);
  delay(2);
  // Enable adv_power_save (bit 0) + fifo_self_wake_up (bit 1)
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);
  sleepStepSampleMs    = millis();
  lastStepDetectMs     = sleepStepSampleMs;
  stepLastCandidateMs  = sleepStepSampleMs;
  bma423SleepFifoActive = true;
}

// Drain buffered 25 Hz (40 ms/frame) XYZ samples from BMA423 hardware FIFO and count real walking steps.
// Temporarily exits adv_power_save for datasheet-safe I2C FIFO burst reads, rejects 0x8000/0x0000/0xFFFF
// frames, and suppresses stationary table noise before running cadence-validated step detection.
uint16_t drainBma423SleepFifoAndCountSteps() {
  if (!bma423Ready || !bma423SleepFifoActive) return 0;

  // Disable adv_power_save and wait >= 500 us per Bosch BMA423 datasheet before reading FIFO registers
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
  delayMicroseconds(600);

  if (readRegI2C(Wire, bma423Addr, 0x00) != 0x13) {
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);
    return 0;
  }

  uint16_t fifoBytes = bma423ReadFifoLength();
  if (fifoBytes < 6) {
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);
    return 0;
  }
  if (fifoBytes > 1024) fifoBytes = 1024;

  static int16_t batchX[BMA423_FIFO_MAX_FRAMES];
  static int16_t batchY[BMA423_FIFO_MAX_FRAMES];
  static int16_t batchZ[BMA423_FIFO_MAX_FRAMES];

  uint16_t validCount = 0;
  float minMag = 99.0f;
  float maxMag = 0.0f;
  float sumMag = 0.0f;

  uint16_t remaining = (uint16_t)(fifoBytes - (fifoBytes % 6));
  while (remaining >= 6 && validCount < BMA423_FIFO_MAX_FRAMES) {
    uint8_t chunk = (remaining >= 24) ? 24 : (uint8_t)remaining;
    Wire.beginTransmission(bma423Addr);
    Wire.write(BMA423_REG_FIFO_DATA);
    if (Wire.endTransmission(false) != 0) break;
    uint8_t got = Wire.requestFrom(bma423Addr, chunk);
    if (got < 6) break;
    uint8_t usable = (uint8_t)(got - (got % 6));
    for (uint8_t i = 0; i < usable; i += 6) {
      uint8_t xl = Wire.read();
      uint8_t xh = Wire.read();
      uint8_t yl = Wire.read();
      uint8_t yh = Wire.read();
      uint8_t zl = Wire.read();
      uint8_t zh = Wire.read();

      int16_t rx = 0, ry = 0, rz = 0;
      float mag = 0.0f;
      if (!decodeValidBma423Frame(xl, xh, yl, yh, zl, zh, rx, ry, rz, mag)) {
        continue;
      }
      if (validCount < BMA423_FIFO_MAX_FRAMES) {
        batchX[validCount] = rx;
        batchY[validCount] = ry;
        batchZ[validCount] = rz;
        validCount++;
        if (mag < minMag) minMag = mag;
        if (mag > maxMag) maxMag = mag;
        sumMag += mag;
      }
    }
    for (uint8_t r = usable; r < got; r++) (void)Wire.read();
    remaining = (remaining >= got) ? (uint16_t)(remaining - got) : 0;
  }

  // Restore low-power sleep duty-cycling right after FIFO burst completes
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);

  if (validCount == 0) return 0;

  // Stationary batch gate: a watch resting on a table has < 0.04g peak-to-peak noise.
  // Reject any batch with peak-to-peak magnitude span < STEP_BATCH_STILL_RANGE_G (0.22g).
  if (validCount < 4 || (maxMag - minMag) < STEP_BATCH_STILL_RANGE_G) {
    float meanMag = sumMag / (float)validCount;
    sleepStepSampleMs   += (uint32_t)validCount * 40UL;
    stepBaselineMag      = meanMag;
    stepFilteredMag      = meanMag;
    stepFilterSeeded     = true;
    stepPeakActive       = false;
    stepValleyDynAcc     = 0.0f;
    stepPendingCount     = 0;
    stepWalkingConfirmed = false;
    return validCount;
  }

  for (uint16_t i = 0; i < validCount; i++) {
    float gx = (float)batchX[i] / 512.0f;
    float gy = (float)batchY[i] / 512.0f;
    float gz = (float)batchZ[i] / 512.0f;
    sleepStepSampleMs += 40UL; // 25 Hz ODR = 40 ms per FIFO frame
    processStepDetectorSample(gx, gy, gz, sleepStepSampleMs);
  }
  return validCount;
}

// Restore BMA423 active-mode 50 Hz accelerometer operation after waking from Light Sleep
void bma423ExitSleepStepMode() {
  if (!bma423Ready) return;
  if (bma423SleepFifoActive) {
    drainBma423SleepFifoAndCountSteps();
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
    delay(2);
    writeRegI2C(Wire, bma423Addr, BMA423_REG_FIFO_CONFIG_1, 0x00);
    writeRegI2C(Wire, bma423Addr, BMA423_REG_CMD, 0xB0);
    writeRegI2C(Wire, bma423Addr, 0x40, 0xA7);
    writeRegI2C(Wire, bma423Addr, 0x41, 0x01);
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CTRL, 0x04);
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x01);
    bma423SleepFifoActive = false;
    resetStepDetectorRuntimeState();
    lastStepDetectMs = millis();
  } else if (bma423HwPedometerReady) {
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
    delay(2);
    syncBma423HardwareSteps();
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);
  }
}

// Synchronize global stepCount from BMA423 built-in hardware pedometer
void syncBma423HardwareSteps() {
  if (!bma423Ready || !bma423HwPedometerReady) return;
  uint32_t rawHwSteps = readBma423HardwareSteps();
  if (rawHwSteps == 0xFFFFFFFFUL) return;
  if (rawHwSteps < bma423HwStepZeroOffset) {
    // Reject single-frame zero glitch if ASIC still holds prior steps
    if (rawHwSteps == 0 && bma423HwStepZeroOffset > 0) return;
    bma423HwStepZeroOffset = 0;
  }
  uint32_t nextHwSteps = rawHwSteps - bma423HwStepZeroOffset;
  if (nextHwSteps > bma423LastHwSteps && (nextHwSteps - bma423LastHwSteps) > 10000UL) {
    return; // Reject corrupted I2C burst jump
  }
  bma423LastHwSteps = nextHwSteps;
  stepCount = stepCountBase + bma423LastHwSteps;
}

// Reset BMA423 built-in hardware step counter and persisted base offset
void resetBma423HardwareSteps() {
  stepCount = 0;
  stepCountBase = 0;
  bma423LastHwSteps = 0;
  bma423HwStepZeroOffset = 0;
  resetStepDetectorRuntimeState();
#if HAS_SENSORLIB_BMA423
  if (bma423Ready && bma423HwPedometerReady) {
    bma423Sensor.resetPedometer();
  }
#endif
  if (bma423Ready && bma423HwPedometerReady) {
    bma423HwStepZeroOffset = readBma423HardwareSteps();
  }
}

// Background BMA423 step counter (hardware pedometer when active, low-power FIFO/polling fallback otherwise)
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

  // Smooth gravity vector and compute tilt angles for Inclinometer (app_inclinometer.h)
  updateInclinometerTilt(gx, gy, gz);

  if (!bma423HwPedometerReady) {
    processStepDetectorSample(gx, gy, gz, now);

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
    canvas.setTextColor(COLOR_GREEN, COLOR_BG);
    canvas.drawString(bma423HwPedometerReady ? "BMA423 HW Pedometer" : "BMA423 FIFO Sleep+Active", 120, 228);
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
