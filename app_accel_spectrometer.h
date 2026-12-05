#ifndef APP_ACCEL_SPECTROMETER_H
#define APP_ACCEL_SPECTROMETER_H

// ============================================================================
// ACCEL. SPECTROMETER MODULE (BMA423 200 HZ VIBRATION FFT & WATERFALL UI)
// ============================================================================

void startAccelSpectrometer() {
  memset(accelSpecRing, 0, sizeof(accelSpecRing));
  memset(accelSpecLevel, 0, sizeof(accelSpecLevel));
  memset(accelSpecPeak, 0, sizeof(accelSpecPeak));
  memset(accelSpecWaterfall, 0, sizeof(accelSpecWaterfall));
  accelSpecRingPos = 0;
  accelSpecSampleCount = 0;
  accelSpecWfHead = 0;
  accelSpecPeakFreqHz = 0.0f;
  accelSpecPeakG = 0.0f;
  accelSpecPeakDb = -80.0f;
  lastAccelSpecSampleUs = micros();
  lastAccelSpecDrawMs = millis();
  accelSpecActive = true;

  // Switch BMA423 ACC_CONF (0x40) to 200 Hz ODR (perf=1, avg4, ODR=0x09 -> 0xA9, Nyquist=100 Hz)
  if (bma423Ready) {
    writeRegI2C(Wire, bma423Addr, 0x40, 0xA9);
  }
}

void stopAccelSpectrometer() {
  accelSpecActive = false;
  // Restore BMA423 ACC_CONF (0x40) to default 50 Hz ODR (0xA7) for normal low-power operation
  if (bma423Ready) {
    writeRegI2C(Wire, bma423Addr, 0x40, 0xA7);
  }
}

// Poll one BMA423 sample at 200 Hz (5000 us period) into circular ring buffer
void sampleAccelSpectrometerOnce() {
  if (!accelSpecActive || !bma423Ready) return;
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastAccelSpecSampleUs) < ACC_SPEC_SAMPLE_PERIOD_US) return;
  lastAccelSpecSampleUs = nowUs;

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

  float sampleG = 0.0f;
  if (accelSpecAxis == 1) {
    sampleG = gx;
  } else if (accelSpecAxis == 2) {
    sampleG = gy;
  } else if (accelSpecAxis == 3) {
    sampleG = gz;
  } else {
    sampleG = sqrtf(gx * gx + gy * gy + gz * gz);
  }

  accelSpecRing[accelSpecRingPos] = sampleG;
  accelSpecRingPos = (uint16_t)((accelSpecRingPos + 1U) % ACC_SPEC_FFT_N);
  if (accelSpecSampleCount < ACC_SPEC_FFT_N) {
    accelSpecSampleCount++;
  }
}

// Compute Hann-windowed 128-pt Radix-2 FFT of BMA423 vibrations and push Spectroid waterfall row
void updateAccelSpectrometer() {
  if (!accelSpecActive || !bma423Ready) return;
  if (accelSpecSampleCount < 16) return;

  // Read chronological 128-sample window and compute DC mean (removes static 1g gravity)
  float mean = 0.0f;
  for (uint16_t i = 0; i < ACC_SPEC_FFT_N; i++) {
    uint16_t idx = (uint16_t)((accelSpecRingPos + i) % ACC_SPEC_FFT_N);
    accelSpecRe[i] = accelSpecRing[idx];
    mean += accelSpecRe[i];
  }
  mean /= (float)ACC_SPEC_FFT_N;

  // Apply Hann window
  for (uint16_t i = 0; i < ACC_SPEC_FFT_N; i++) {
    float win = 0.5f * (1.0f - cosf(6.283185307f * (float)i / (float)(ACC_SPEC_FFT_N - 1)));
    accelSpecRe[i] = (accelSpecRe[i] - mean) * win;
    accelSpecIm[i] = 0.0f;
  }

  computeRadix2Fft(accelSpecRe, accelSpecIm, ACC_SPEC_FFT_N);

  const uint16_t halfN = ACC_SPEC_FFT_N / 2;
  float binDb[ACC_SPEC_FFT_N / 2];
  float bestMag = 0.0f;
  uint16_t bestBin = 1;

  for (uint16_t b = 1; b < halfN; b++) {
    float mag = sqrtf(accelSpecRe[b] * accelSpecRe[b] + accelSpecIm[b] * accelSpecIm[b]) / ((float)halfN * 0.5f);
    if (mag > bestMag) {
      bestMag = mag;
      bestBin = b;
    }
    float db = 20.0f * log10f(mag + 1e-4f);
    if (db < -80.0f) db = -80.0f;
    if (db > 0.0f)   db = 0.0f;
    binDb[b] = db;
  }
  binDb[0] = -80.0f;

  // Parabolic interpolation for sub-bin vibration peak frequency
  float peakBinF = (float)bestBin;
  if (bestBin > 1 && bestBin + 1 < halfN) {
    float a = binDb[bestBin - 1];
    float b = binDb[bestBin];
    float c = binDb[bestBin + 1];
    float denom = (a - 2.0f * b + c);
    if (fabsf(denom) > 1e-4f) {
      float delta = 0.5f * (a - c) / denom;
      if (delta > -0.5f && delta < 0.5f) peakBinF += delta;
    }
  }

  const float binHz = (float)ACC_SPEC_SAMPLE_RATE / (float)ACC_SPEC_FFT_N;
  accelSpecPeakFreqHz = peakBinF * binHz;
  accelSpecPeakG      = bestMag;
  accelSpecPeakDb     = binDb[bestBin];

  // Logarithmic mapping of 1.56 Hz .. 100 Hz onto 112 Spectroid bands
  const float fMin = binHz;
  const float fMax = (float)ACC_SPEC_SAMPLE_RATE * 0.5f;
  const float logRatio = logf(fMax / fMin);

  accelSpecWfHead = (uint8_t)((accelSpecWfHead + ACC_SPEC_WATERFALL_H - 1) % ACC_SPEC_WATERFALL_H);

  for (uint16_t col = 0; col < ACC_SPEC_BANDS; col++) {
    float f0 = fMin * expf(logRatio * (float)col / (float)ACC_SPEC_BANDS);
    float f1 = fMin * expf(logRatio * (float)(col + 1) / (float)ACC_SPEC_BANDS);
    int16_t b0 = (int16_t)floorf(f0 / binHz);
    int16_t b1 = (int16_t)ceilf(f1 / binHz);
    if (b0 < 1) b0 = 1;
    if (b1 < b0) b1 = b0;
    if (b1 >= (int16_t)halfN) b1 = (int16_t)(halfN - 1);

    float maxDb = -80.0f;
    for (int16_t b = b0; b <= b1; b++) {
      if (binDb[b] > maxDb) maxDb = binDb[b];
    }

    // Normalize -70..0 dBg range to 0..100
    float norm = (maxDb + 70.0f) / 70.0f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    uint8_t targetLvl = (uint8_t)(norm * 100.0f + 0.5f);

    uint8_t prevLvl = accelSpecLevel[col];
    uint8_t smoothLvl = (targetLvl >= prevLvl)
                          ? (uint8_t)((prevLvl + targetLvl * 3U) / 4U)
                          : (uint8_t)((prevLvl * 3U + targetLvl) / 4U);
    accelSpecLevel[col] = smoothLvl;

    if (smoothLvl >= accelSpecPeak[col]) {
      accelSpecPeak[col] = smoothLvl;
    } else if (accelSpecPeak[col] > 1) {
      accelSpecPeak[col] = (uint8_t)(accelSpecPeak[col] - 1);
    } else {
      accelSpecPeak[col] = 0;
    }

    uint8_t lutIdx = (uint8_t)(((uint16_t)smoothLvl * 31U) / 100U);
    if (lutIdx > 31) lutIdx = 31;
    accelSpecWaterfall[accelSpecWfHead][col] = lutIdx;
  }
}

// Draw Accel. spectrometer screen (identical Spectroid style to Sound spectrometer, 1.56..100 Hz)
void drawAccelSpectrometerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right axis selector badge (MAG / X / Y / Z, x=198..236, y=4..26)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(ACC_SPEC_AXIS_LABELS[accelSpecAxis % 4], 217, 15);

  // Header row: title + live peak vibration Hz / g
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("Accel. Spec", 8, 31);

  char peakBuf[28];
  uint16_t peakCol = COLOR_WARN;
  if (!bma423Ready) {
    snprintf(peakBuf, sizeof(peakBuf), "BMA423 ERR");
    peakCol = COLOR_RED;
  } else if (accelSpecPeakG >= 0.005f) {
    snprintf(peakBuf, sizeof(peakBuf), "%.1fHz %.2fg", accelSpecPeakFreqHz, accelSpecPeakG);
  } else {
    snprintf(peakBuf, sizeof(peakBuf), "BMA423 200Hz");
  }
  canvas.setTextDatum(top_right);
  canvas.setTextColor(peakCol, COLOR_BG);
  canvas.drawString(peakBuf, 232, 31);

  // Upper spectrum plot area (x = 8..232, y = 43..111, w = 224 = 112 bands * 2 px, h = 68)
  const int16_t plotX = 8;
  const int16_t plotY = 43;
  const int16_t plotW = ACC_SPEC_BANDS * 2;
  const int16_t plotH = 68;
  canvas.fillRect(plotX, plotY, plotW, plotH, 0x0002);
  canvas.drawRect(plotX - 1, plotY - 1, plotW + 2, plotH + 2, COLOR_HEX_BORDER);

  // Horizontal dBg grid lines
  for (uint8_t g = 1; g <= 3; g++) {
    int16_t gy = (int16_t)(plotY + (plotH * g) / 4);
    canvas.drawFastHLine(plotX, gy, plotW, 0x18E4);
  }

  // Vertical grid lines and labels for log vibration frequency axis (2, 5, 15, 40, 100 Hz)
  const float fMin = (float)ACC_SPEC_SAMPLE_RATE / (float)ACC_SPEC_FFT_N;
  const float fMax = (float)ACC_SPEC_SAMPLE_RATE * 0.5f;
  const float logRatio = logf(fMax / fMin);
  const float markFreqs[5] = { 2.0f, 5.0f, 15.0f, 40.0f, 100.0f };
  const char* markLabels[5] = { "2Hz", "5", "15", "40", "100" };

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  for (uint8_t m = 0; m < 5; m++) {
    float frac = logf(markFreqs[m] / fMin) / logRatio;
    int16_t mx = (int16_t)(plotX + (int16_t)(frac * (float)(plotW - 1)));
    canvas.drawFastVLine(mx, plotY, plotH, 0x18E4);
    canvas.setTextDatum(m == 0 ? top_left : (m == 4 ? top_right : top_center));
    canvas.drawString(markLabels[m], mx, 114);
  }

  // Draw spectral bars and Peak Hold polyline
  int16_t prevPeakY = (int16_t)(plotY + plotH - 1);
  for (uint16_t col = 0; col < ACC_SPEC_BANDS; col++) {
    int16_t bx = (int16_t)(plotX + col * 2);
    int16_t barH = (int16_t)(((uint16_t)accelSpecLevel[col] * (uint16_t)(plotH - 2)) / 100U);
    if (barH > 0) {
      uint8_t lutIdx = (uint8_t)(((uint16_t)accelSpecLevel[col] * 31U) / 100U);
      if (lutIdx > 31) lutIdx = 31;
      int16_t barY = (int16_t)(plotY + plotH - barH);
      canvas.fillRect(bx, barY, 2, barH, SPEC_COLOR_LUT[lutIdx]);
      canvas.drawFastHLine(bx, barY, 2, COLOR_ACCENT);
    }

    int16_t peakH = (int16_t)(((uint16_t)accelSpecPeak[col] * (uint16_t)(plotH - 2)) / 100U);
    int16_t peakY = (int16_t)(plotY + plotH - 1 - peakH);
    if (col > 0) {
      canvas.drawLine(bx - 2, prevPeakY, bx, peakY, COLOR_WARN);
    }
    prevPeakY = peakY;
  }

  // Lower scrolling Spectrogram Waterfall (x = 8..232, y = 125..235, 55 rows * 2 px)
  const int16_t wfY = 125;
  const int16_t wfH = ACC_SPEC_WATERFALL_H * 2;
  canvas.drawRect(plotX - 1, wfY - 1, plotW + 2, wfH + 2, COLOR_HEX_BORDER);
  for (uint8_t row = 0; row < ACC_SPEC_WATERFALL_H; row++) {
    uint8_t ringIdx = (uint8_t)((accelSpecWfHead + row) % ACC_SPEC_WATERFALL_H);
    int16_t ry = (int16_t)(wfY + row * 2);
    for (uint16_t col = 0; col < ACC_SPEC_BANDS; col++) {
      uint8_t cIdx = accelSpecWaterfall[ringIdx][col];
      if (cIdx > 31) cIdx = 31;
      canvas.fillRect(plotX + col * 2, ry, 2, 2, SPEC_COLOR_LUT[cIdx]);
    }
  }
}

void handleAccelSpectrometerScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop 200 Hz capture (restore 50 Hz BMA423) and return to main menu
  if (x <= 44 && y <= 34) {
    stopAccelSpectrometer();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right axis badge -> cycle MAG / X / Y / Z and clear Peak Hold
  if (x >= 194 && y <= 34) {
    accelSpecAxis = (uint8_t)((accelSpecAxis + 1U) % 4U);
    memset(accelSpecPeak, 0, sizeof(accelSpecPeak));
    memset(accelSpecRing, 0, sizeof(accelSpecRing));
    accelSpecRingPos = 0;
    accelSpecSampleCount = 0;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_ACCEL_SPECTROMETER_H
