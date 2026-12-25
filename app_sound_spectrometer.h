#ifndef APP_SOUND_SPECTROMETER_H
#define APP_SOUND_SPECTROMETER_H

// ============================================================================
// SOUND SPECTROMETER MODULE (PDM MIC SPM1423HM4H-B, FFT & WATERFALL UI)
// ============================================================================

// Start PDM microphone SPM1423HM4H-B (GPIO44 CLK, GPIO47 DATA) for Sound spectrometer
void startSoundSpectrometer() {
  stopSoundGenerator();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopMorseDecoder();
  stopVoiceRecorderAll();
  if (sndSpecActive) return;

  memset(sndSpecLevel, 0, sizeof(sndSpecLevel));
  memset(sndSpecPeak, 0, sizeof(sndSpecPeak));
  memset(sndSpecWaterfall, 0, sizeof(sndSpecWaterfall));
  sndSpecWfHead     = 0;
  sndSpecPeakFreqHz = 0.0f;
  sndSpecPeakDb     = -90.0f;

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = SND_SPEC_FFT_N;
  if (i2s_new_channel(&chanCfg, NULL, &sndSpecRxChan) != ESP_OK) {
    sndSpecRxChan = NULL;
    return;
  }

  i2s_pdm_rx_config_t pdmCfg;
  memset(&pdmCfg, 0, sizeof(pdmCfg));
  pdmCfg.clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(SND_SPEC_SAMPLE_RATE);
  pdmCfg.slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  pdmCfg.gpio_cfg.clk = (gpio_num_t)MIC_PDM_CLK_PIN;
  pdmCfg.gpio_cfg.din = (gpio_num_t)MIC_PDM_DATA_PIN;
  pdmCfg.gpio_cfg.invert_flags.clk_inv = false;

  if (i2s_channel_init_pdm_rx_mode(sndSpecRxChan, &pdmCfg) != ESP_OK ||
      i2s_channel_enable(sndSpecRxChan) != ESP_OK) {
    i2s_del_channel(sndSpecRxChan);
    sndSpecRxChan = NULL;
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  i2sCfg.sample_rate          = SND_SPEC_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 4;
  i2sCfg.dma_buf_len          = SND_SPEC_FFT_N;
  i2sCfg.use_apll             = false;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.mck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.bck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.ws_io_pin    = MIC_PDM_CLK_PIN;
  pinCfg.data_out_num = I2S_PIN_NO_CHANGE;
  pinCfg.data_in_num  = MIC_PDM_DATA_PIN;

  if (i2s_driver_install(I2S_NUM_0, &i2sCfg, 0, NULL) != ESP_OK) {
    return;
  }
  i2s_set_pin(I2S_NUM_0, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_0);
#endif

  sndSpecActive     = true;
  lastSndSpecDrawMs = 0;
}

// Stop PDM microphone and release I2S_NUM_0
void stopSoundSpectrometer() {
  if (!sndSpecActive) return;
  sndSpecActive = false;

#if ESP_IDF_VERSION_MAJOR >= 5
  if (sndSpecRxChan != NULL) {
    i2s_channel_disable(sndSpecRxChan);
    i2s_del_channel(sndSpecRxChan);
    sndSpecRxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_0);
#endif
}

// Read PDM mic frame, Hann-windowed FFT, log frequency binning, and waterfall shift
void updateSoundSpectrometer() {
  if (!sndSpecActive) return;

  size_t bytesRead = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (sndSpecRxChan == NULL) return;
  if (i2s_channel_read(sndSpecRxChan, sndSpecRawSamples, sizeof(sndSpecRawSamples), &bytesRead, 40) != ESP_OK) {
    return;
  }
#else
  if (i2s_read(I2S_NUM_0, sndSpecRawSamples, sizeof(sndSpecRawSamples), &bytesRead, pdMS_TO_TICKS(40)) != ESP_OK) {
    return;
  }
#endif
  if (bytesRead < sizeof(sndSpecRawSamples)) return;

  // Remove DC offset
  float mean = 0.0f;
  for (uint16_t i = 0; i < SND_SPEC_FFT_N; i++) {
    mean += (float)sndSpecRawSamples[i];
  }
  mean /= (float)SND_SPEC_FFT_N;

  // Apply Hann window and normalize to [-1..1]
  for (uint16_t i = 0; i < SND_SPEC_FFT_N; i++) {
    float win = 0.5f * (1.0f - cosf(6.283185307f * (float)i / (float)(SND_SPEC_FFT_N - 1)));
    sndSpecRe[i] = (((float)sndSpecRawSamples[i] - mean) / 32768.0f) * win;
    sndSpecIm[i] = 0.0f;
  }

  computeRadix2Fft(sndSpecRe, sndSpecIm, SND_SPEC_FFT_N);

  const uint16_t halfN = SND_SPEC_FFT_N / 2;
  float binDb[SND_SPEC_FFT_N / 2];
  float bestMag = 0.0f;
  uint16_t bestBin = 1;

  for (uint16_t b = 1; b < halfN; b++) {
    float mag = sqrtf(sndSpecRe[b] * sndSpecRe[b] + sndSpecIm[b] * sndSpecIm[b]) / ((float)halfN * 0.5f);
    if (mag > bestMag) {
      bestMag = mag;
      bestBin = b;
    }
    float db = 20.0f * log10f(mag + 1e-5f);
    if (db < -90.0f) db = -90.0f;
    if (db > 0.0f)   db = 0.0f;
    binDb[b] = db;
  }
  binDb[0] = -90.0f;

  // Refine peak frequency using parabolic interpolation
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
  sndSpecPeakFreqHz = peakBinF * ((float)SND_SPEC_SAMPLE_RATE / (float)SND_SPEC_FFT_N);
  sndSpecPeakDb     = binDb[bestBin];

  // Logarithmic mapping of 62.5 Hz .. 8000 Hz onto 112 columns (Spectroid style)
  const float fMin = 62.5f;
  const float fMax = (float)SND_SPEC_SAMPLE_RATE * 0.5f;
  const float logRatio = logf(fMax / fMin);
  const float binHz = (float)SND_SPEC_SAMPLE_RATE / (float)SND_SPEC_FFT_N;

  sndSpecWfHead = (uint8_t)((sndSpecWfHead + SND_SPEC_WATERFALL_H - 1) % SND_SPEC_WATERFALL_H);

  for (uint16_t col = 0; col < SND_SPEC_BANDS; col++) {
    float f0 = fMin * expf(logRatio * (float)col / (float)SND_SPEC_BANDS);
    float f1 = fMin * expf(logRatio * (float)(col + 1) / (float)SND_SPEC_BANDS);
    int16_t b0 = (int16_t)floorf(f0 / binHz);
    int16_t b1 = (int16_t)ceilf(f1 / binHz);
    if (b0 < 1) b0 = 1;
    if (b1 < b0) b1 = b0;
    if (b1 >= (int16_t)halfN) b1 = (int16_t)(halfN - 1);

    float maxDb = -90.0f;
    for (int16_t b = b0; b <= b1; b++) {
      if (binDb[b] > maxDb) maxDb = binDb[b];
    }

    // Normalize -82..0 dB range to 0..100
    float norm = (maxDb + 82.0f) / 82.0f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    uint8_t targetLvl = (uint8_t)(norm * 100.0f + 0.5f);

    // Smooth spectrum envelope (fast attack, gentle decay)
    uint8_t prevLvl = sndSpecLevel[col];
    uint8_t smoothLvl = (targetLvl >= prevLvl)
                          ? (uint8_t)((prevLvl + targetLvl * 3U) / 4U)
                          : (uint8_t)((prevLvl * 3U + targetLvl) / 4U);
    sndSpecLevel[col] = smoothLvl;

    // Peak Hold decay curve (Spectroid style)
    if (smoothLvl >= sndSpecPeak[col]) {
      sndSpecPeak[col] = smoothLvl;
    } else if (sndSpecPeak[col] > 1) {
      sndSpecPeak[col] = (uint8_t)(sndSpecPeak[col] - 1);
    } else {
      sndSpecPeak[col] = 0;
    }

    uint8_t lutIdx = (uint8_t)(((uint16_t)smoothLvl * 31U) / 100U);
    if (lutIdx > 31) lutIdx = 31;
    sndSpecWaterfall[sndSpecWfHead][col] = lutIdx;
  }
}

// Draw Sound spectrometer screen (top: spectrum + Peak Hold, freq axis, bottom: Spectroid waterfall)
void drawSoundSpectrometerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Title and peak frequency readout line
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("Spectrometer", 8, 31);

  char peakBuf[28];
  if (sndSpecPeakDb > -80.0f) {
    snprintf(peakBuf, sizeof(peakBuf), "%uHz %ddB",
             (unsigned)(sndSpecPeakFreqHz + 0.5f), (int)roundf(sndSpecPeakDb));
  } else {
    snprintf(peakBuf, sizeof(peakBuf), "Mic PDM 16k");
  }
  canvas.setTextDatum(top_right);
  canvas.setTextColor(COLOR_WARN, COLOR_BG);
  canvas.drawString(peakBuf, 232, 31);

  // Top spectrum plot area (x = 8..232, y = 43..111, width 224 px = 112 bands * 2 px)
  const int16_t plotX = 8;
  const int16_t plotY = 43;
  const int16_t plotW = SND_SPEC_BANDS * 2;
  const int16_t plotH = 68;
  canvas.fillRect(plotX, plotY, plotW, plotH, 0x0002);
  canvas.drawRect(plotX - 1, plotY - 1, plotW + 2, plotH + 2, COLOR_HEX_BORDER);

  // Horizontal dB grid lines (-20, -40, -60)
  for (uint8_t g = 1; g <= 3; g++) {
    int16_t gy = (int16_t)(plotY + (plotH * g) / 4);
    canvas.drawFastHLine(plotX, gy, plotW, 0x18E4);
  }

  // Vertical grid lines and labels for log frequency axis (100, 300, 1k, 3k, 8k Hz)
  const float fMin = 62.5f;
  const float fMax = (float)SND_SPEC_SAMPLE_RATE * 0.5f;
  const float logRatio = logf(fMax / fMin);
  const float markFreqs[5] = { 100.0f, 300.0f, 1000.0f, 3000.0f, 8000.0f };
  const char* markLabels[5] = { "100", "300", "1k", "3k", "8k" };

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
  for (uint16_t col = 0; col < SND_SPEC_BANDS; col++) {
    int16_t bx = (int16_t)(plotX + col * 2);
    int16_t barH = (int16_t)(((uint16_t)sndSpecLevel[col] * (uint16_t)(plotH - 2)) / 100U);
    if (barH > 0) {
      uint8_t lutIdx = (uint8_t)(((uint16_t)sndSpecLevel[col] * 31U) / 100U);
      if (lutIdx > 31) lutIdx = 31;
      int16_t barY = (int16_t)(plotY + plotH - barH);
      canvas.fillRect(bx, barY, 2, barH, SPEC_COLOR_LUT[lutIdx]);
      canvas.drawFastHLine(bx, barY, 2, COLOR_ACCENT);
    }

    int16_t peakH = (int16_t)(((uint16_t)sndSpecPeak[col] * (uint16_t)(plotH - 2)) / 100U);
    int16_t peakY = (int16_t)(plotY + plotH - 1 - peakH);
    if (col > 0) {
      canvas.drawLine(bx - 2, prevPeakY, bx, peakY, COLOR_WARN);
    }
    prevPeakY = peakY;
  }

  // Bottom waterfall area (Spectrogram Waterfall, x = 8..232, y = 125..235, 55 rows * 2 px)
  const int16_t wfY = 125;
  const int16_t wfH = SND_SPEC_WATERFALL_H * 2;
  canvas.drawRect(plotX - 1, wfY - 1, plotW + 2, wfH + 2, COLOR_HEX_BORDER);
  for (uint8_t row = 0; row < SND_SPEC_WATERFALL_H; row++) {
    uint8_t ringIdx = (uint8_t)((sndSpecWfHead + row) % SND_SPEC_WATERFALL_H);
    int16_t ry = (int16_t)(wfY + row * 2);
    for (uint16_t col = 0; col < SND_SPEC_BANDS; col++) {
      uint8_t cIdx = sndSpecWaterfall[ringIdx][col];
      if (cIdx > 31) cIdx = 31;
      canvas.fillRect(plotX + col * 2, ry, 2, 2, SPEC_COLOR_LUT[cIdx]);
    }
  }
}

// Handle touch tap on Sound spectrometer screen
void handleSoundSpectrometerScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop PDM microphone and return to main menu
  if (x <= 44 && y <= 34) {
    stopSoundSpectrometer();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_SOUND_SPECTROMETER_H
