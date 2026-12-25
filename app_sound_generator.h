#ifndef APP_SOUND_GENERATOR_H
#define APP_SOUND_GENERATOR_H

// ============================================================================
// SOUND GENERATOR MODULE (MAX98357A I2S SYNTHESIS, 6 WAVEFORMS & UI)
// ============================================================================

// FreeRTOS task (Core 0) for glitch-free continuous audio synthesis via MAX98357A I2S
void soundGeneratorAudioTask(void* arg) {
  (void)arg;
  int16_t stereoBuf[SND_GEN_CHUNK_SAMPLES * 2];
  float phase = 0.0f;
  uint32_t rng = 0x12345678UL;
  // Paul Kellet 7-pole pink noise filter state (-3 dB/octave)
  float b0 = 0.0f, b1 = 0.0f, b2 = 0.0f, b3 = 0.0f, b4 = 0.0f, b5 = 0.0f, b6 = 0.0f;

  while (!sndGenTaskStopReq) {
    uint16_t freq = sndGenFreqHz;
    if (freq < SND_GEN_FREQ_MIN) freq = SND_GEN_FREQ_MIN;
    if (freq > SND_GEN_FREQ_MAX) freq = SND_GEN_FREQ_MAX;
    uint8_t volPct = sndGenVolumePct;
    if (volPct > 100) volPct = 100;
    SoundWaveType wave = sndGenWave;

    // Safe speaker volume scaling (prevents clipping)
    float gain = ((float)volPct / 100.0f);
    gain = gain * gain * 18000.0f;
    float phaseInc = (float)freq / (float)SND_GEN_SAMPLE_RATE;

    for (uint16_t i = 0; i < SND_GEN_CHUNK_SAMPLES; i++) {
      float sampleF = 0.0f;
      switch (wave) {
        case SND_WAVE_SINE:
          sampleF = sinf(phase * 6.283185307f);
          break;
        case SND_WAVE_SQUARE:
          sampleF = (phase < 0.5f) ? 1.0f : -1.0f;
          break;
        case SND_WAVE_TRIANGLE:
          sampleF = 1.0f - 4.0f * fabsf(phase - 0.5f);
          break;
        case SND_WAVE_SAWTOOTH:
          sampleF = 2.0f * phase - 1.0f;
          break;
        case SND_WAVE_WHITE: {
          rng ^= (rng << 13);
          rng ^= (rng >> 17);
          rng ^= (rng << 5);
          sampleF = ((float)(int32_t)rng) * (1.0f / 2147483648.0f);
          break;
        }
        case SND_WAVE_PINK: {
          rng ^= (rng << 13);
          rng ^= (rng >> 17);
          rng ^= (rng << 5);
          float white = ((float)(int32_t)rng) * (1.0f / 2147483648.0f);
          b0 = 0.99886f * b0 + white * 0.0555179f;
          b1 = 0.99332f * b1 + white * 0.0750759f;
          b2 = 0.96900f * b2 + white * 0.1538520f;
          b3 = 0.86650f * b3 + white * 0.3104856f;
          b4 = 0.55000f * b4 + white * 0.5329522f;
          b5 = -0.7616f * b5 - white * 0.0168980f;
          float pink = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + white * 0.5362f) * 0.14f;
          b6 = white * 0.115926f;
          if (pink > 1.0f)  pink = 1.0f;
          if (pink < -1.0f) pink = -1.0f;
          sampleF = pink;
          break;
        }
      }

      phase += phaseInc;
      if (phase >= 1.0f) phase -= 1.0f;

      int32_t s32 = (int32_t)(sampleF * gain);
      if (s32 > 32767)  s32 = 32767;
      if (s32 < -32767) s32 = -32767;
      int16_t s16 = (int16_t)s32;
      stereoBuf[i * 2]     = s16;
      stereoBuf[i * 2 + 1] = s16;
    }

    size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (sndGenTxChan != NULL) {
      i2s_channel_write(sndGenTxChan, stereoBuf, sizeof(stereoBuf), &written, 60);
    }
#else
    i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(60));
#endif
  }

  // Short silence frame before stop to avoid speaker pop
  memset(stereoBuf, 0, sizeof(stereoBuf));
  size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (sndGenTxChan != NULL) {
    i2s_channel_write(sndGenTxChan, stereoBuf, sizeof(stereoBuf), &written, 40);
  }
#else
  i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(40));
#endif

  sndGenTaskHandle = NULL;
  vTaskDelete(NULL);
}

// Start sound generation on MAX98357A I2S amplifier (BCK=48, WS=15, DOUT=46)
void startSoundGenerator() {
  stopAlertRingtone();
  stopCwToneAudio();
  stopGameSfx();
  stopSoundSpectrometer();
  stopVoiceRecorderAll();
  if (sndGenPlaying) return;

  // Power ON MAX98357A speaker amplifier rail (AXP2101 DLDO1) only when audio starts
  setSpeakerAmpPower(true);
  delay(5);

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = SND_GEN_CHUNK_SAMPLES;
  if (i2s_new_channel(&chanCfg, &sndGenTxChan, NULL) != ESP_OK) {
    sndGenTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }

  i2s_std_config_t stdCfg;
  memset(&stdCfg, 0, sizeof(stdCfg));
  stdCfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SND_GEN_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = (gpio_num_t)SPK_I2S_BCK_PIN;
  stdCfg.gpio_cfg.ws   = (gpio_num_t)SPK_I2S_WS_PIN;
  stdCfg.gpio_cfg.dout = (gpio_num_t)SPK_I2S_DOUT_PIN;
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.invert_flags.mclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.bclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.ws_inv   = false;

  if (i2s_channel_init_std_mode(sndGenTxChan, &stdCfg) != ESP_OK ||
      i2s_channel_enable(sndGenTxChan) != ESP_OK) {
    i2s_del_channel(sndGenTxChan);
    sndGenTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  i2sCfg.sample_rate          = SND_GEN_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 4;
  i2sCfg.dma_buf_len          = SND_GEN_CHUNK_SAMPLES;
  i2sCfg.use_apll             = false;
  i2sCfg.tx_desc_auto_clear   = true;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.mck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.bck_io_pin   = SPK_I2S_BCK_PIN;
  pinCfg.ws_io_pin    = SPK_I2S_WS_PIN;
  pinCfg.data_out_num = SPK_I2S_DOUT_PIN;
  pinCfg.data_in_num  = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(I2S_NUM_1, &i2sCfg, 0, NULL) != ESP_OK) {
    updateSpeakerAmpPower();
    return;
  }
  i2s_set_pin(I2S_NUM_1, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif

  sndGenTaskStopReq = false;
  sndGenPlaying     = true;
  if (xTaskCreatePinnedToCore(soundGeneratorAudioTask, "snd_gen", 3072, NULL, 2, &sndGenTaskHandle, 0) != pdPASS) {
    sndGenTaskHandle = NULL;
    sndGenPlaying    = false;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (sndGenTxChan != NULL) {
      i2s_channel_disable(sndGenTxChan);
      i2s_del_channel(sndGenTxChan);
      sndGenTxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_1);
#endif
    updateSpeakerAmpPower();
  }
}

// Stop sound generation, release I2S_NUM_1, and power OFF MAX98357A DLDO1
void stopSoundGenerator() {
  if (!sndGenPlaying && sndGenTaskHandle == NULL) {
    updateSpeakerAmpPower();
    return;
  }
  sndGenTaskStopReq = true;
  sndGenPlaying     = false;

  uint32_t waitStart = millis();
  while (sndGenTaskHandle != NULL && (millis() - waitStart) < 300UL) {
    delay(2);
  }

#if ESP_IDF_VERSION_MAJOR >= 5
  if (sndGenTxChan != NULL) {
    i2s_channel_disable(sndGenTxChan);
    i2s_del_channel(sndGenTxChan);
    sndGenTxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_1);
#endif
  updateSpeakerAmpPower();
}

// Miniature waveform icon on Sound generator buttons
void drawWaveMiniIcon(SoundWaveType wave, int16_t x0, int16_t yMid, uint16_t col) {
  const int16_t w = 22;
  const int16_t amp = 6;
  switch (wave) {
    case SND_WAVE_SINE:
      for (int16_t i = 0; i < w - 1; i++) {
        int16_t y1 = (int16_t)(yMid - (int16_t)(sinf((float)i * 6.2831853f / (float)w) * (float)amp));
        int16_t y2 = (int16_t)(yMid - (int16_t)(sinf((float)(i + 1) * 6.2831853f / (float)w) * (float)amp));
        canvas.drawLine(x0 + i, y1, x0 + i + 1, y2, col);
      }
      break;
    case SND_WAVE_SQUARE:
      canvas.drawLine(x0, yMid, x0, yMid - amp, col);
      canvas.drawLine(x0, yMid - amp, x0 + 11, yMid - amp, col);
      canvas.drawLine(x0 + 11, yMid - amp, x0 + 11, yMid + amp, col);
      canvas.drawLine(x0 + 11, yMid + amp, x0 + w, yMid + amp, col);
      canvas.drawLine(x0 + w, yMid + amp, x0 + w, yMid, col);
      break;
    case SND_WAVE_TRIANGLE:
      canvas.drawLine(x0, yMid, x0 + 5, yMid - amp, col);
      canvas.drawLine(x0 + 5, yMid - amp, x0 + 16, yMid + amp, col);
      canvas.drawLine(x0 + 16, yMid + amp, x0 + w, yMid, col);
      break;
    case SND_WAVE_SAWTOOTH:
      canvas.drawLine(x0, yMid + amp, x0 + 11, yMid - amp, col);
      canvas.drawLine(x0 + 11, yMid - amp, x0 + 11, yMid + amp, col);
      canvas.drawLine(x0 + 11, yMid + amp, x0 + w, yMid - amp, col);
      canvas.drawLine(x0 + w, yMid - amp, x0 + w, yMid + amp, col);
      break;
    case SND_WAVE_WHITE: {
      static const int8_t wn[9] = { 0, -6, 5, -4, 6, -6, 4, -5, 1 };
      for (int16_t i = 0; i < 8; i++) {
        canvas.drawLine(x0 + i * 3, yMid + wn[i], x0 + (i + 1) * 3, yMid + wn[i + 1], col);
      }
      break;
    }
    case SND_WAVE_PINK: {
      static const int8_t pn[9] = { 2, -2, -5, -1, 3, 5, 2, -3, 0 };
      for (int16_t i = 0; i < 8; i++) {
        canvas.drawLine(x0 + i * 3, yMid + pn[i], x0 + (i + 1) * 3, yMid + pn[i + 1], col);
      }
      break;
    }
  }
}

// Draw Sound generator screen (frequency & volume SpinBoxes, 6 waveforms, ON/OFF, X)
void drawSoundGeneratorScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // 1. Frequency SpinBox (y = 32..70): "-" / center value+step / "+" buttons
  canvas.fillRoundRect(8, 33, 40, 36, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 33, 40, 36, 7, COLOR_HEX_BORDER);
  canvas.fillRoundRect(52, 33, 136, 36, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(52, 33, 136, 36, 7, COLOR_ACCENT);
  canvas.fillRoundRect(192, 33, 40, 36, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 33, 40, 36, 7, COLOR_HEX_BORDER);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("-", 28, 51);
  canvas.drawString("+", 212, 51);

  char freqStepBuf[24];
  snprintf(freqStepBuf, sizeof(freqStepBuf), "FREQ  +/-%u", (unsigned)SND_FREQ_STEPS[sndGenFreqStepIdx]);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(freqStepBuf, 120, 41);

  char freqValBuf[20];
  snprintf(freqValBuf, sizeof(freqValBuf), "%u Hz", (unsigned)sndGenFreqHz);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(freqValBuf, 120, 57);

  // 2. Volume SpinBox (y = 74..110): "-" / value + level bar / "+" buttons
  canvas.fillRoundRect(8, 75, 40, 34, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 75, 40, 34, 7, COLOR_HEX_BORDER);
  canvas.fillRoundRect(52, 75, 136, 34, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(52, 75, 136, 34, 7, COLOR_HEX_BORDER);
  canvas.fillRoundRect(192, 75, 40, 34, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 75, 40, 34, 7, COLOR_HEX_BORDER);

  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("-", 28, 92);
  canvas.drawString("+", 212, 92);

  char volBuf[20];
  snprintf(volBuf, sizeof(volBuf), "VOL  %u%%", (unsigned)sndGenVolumePct);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(volBuf, 120, 87);

  // Volume level bar inside SpinBox
  int16_t vTrackX = 62, vTrackY = 99, vTrackW = 116, vTrackH = 5;
  canvas.fillRoundRect(vTrackX, vTrackY, vTrackW, vTrackH, 2, COLOR_BG);
  int16_t vFillW = (int16_t)(((uint16_t)sndGenVolumePct * (uint16_t)vTrackW) / 100U);
  if (vFillW > 0) {
    canvas.fillRoundRect(vTrackX, vTrackY, vFillW, vTrackH, 2, COLOR_GREEN);
  }

  // 3. 6 waveform selection buttons (2 rows * 3 cols: Sine, Square, Tri / Saw, White, Pink)
  for (uint8_t idx = 0; idx < 6; idx++) {
    uint8_t row = (uint8_t)(idx / 3);
    uint8_t col = (uint8_t)(idx % 3);
    int16_t bx = (int16_t)(8 + col * 76);
    int16_t by = (int16_t)(116 + row * 35);
    bool sel = ((uint8_t)sndGenWave == idx);
    uint16_t bgCol   = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t bordCol = sel ? COLOR_ACCENT     : COLOR_HEX_BORDER;
    uint16_t txtCol  = sel ? COLOR_ACCENT     : COLOR_TEXT;

    canvas.fillRoundRect(bx, by, 72, 31, 6, bgCol);
    canvas.drawRoundRect(bx, by, 72, 31, 6, bordCol);

    uint16_t iconCol = (idx == 5 && sel) ? COLOR_RED : (sel ? COLOR_ACCENT : COLOR_SUBTEXT);
    drawWaveMiniIcon((SoundWaveType)idx, (int16_t)(bx + 25), (int16_t)(by + 10), iconCol);

    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(txtCol, bgCol);
    canvas.drawString(SND_WAVE_LABELS[idx], bx + 36, by + 23);
  }

  // 4. Sound ON/OFF toggle button (y = 190..234)
  uint16_t pwrFill = sndGenPlaying ? 0x0B44 : COLOR_HEX_FILL;
  uint16_t pwrBord = sndGenPlaying ? COLOR_GREEN : COLOR_HEX_BORDER;
  uint16_t pwrTxt  = sndGenPlaying ? COLOR_GREEN : COLOR_TEXT;
  canvas.fillRoundRect(8, 190, 224, 44, 10, pwrFill);
  canvas.drawRoundRect(8, 190, 224, 44, 10, pwrBord);

  // Speaker icon on left side of ON/OFF button
  int16_t sx = 46, sy = 212;
  canvas.fillRect(sx - 10, sy - 4, 5, 8, pwrTxt);
  canvas.fillTriangle(sx - 5, sy - 4, sx - 5, sy + 4, sx + 2, sy - 10, pwrTxt);
  canvas.fillTriangle(sx - 5, sy + 4, sx + 2, sy - 10, sx + 2, sy + 10, pwrTxt);
  if (sndGenPlaying) {
    canvas.drawArc(sx + 4, sy, 6, 5, 310, 50, COLOR_GREEN);
    canvas.drawArc(sx + 4, sy, 11, 10, 310, 50, COLOR_ACCENT);
  } else {
    canvas.drawLine(sx + 6, sy - 5, sx + 14, sy + 5, COLOR_RED);
    canvas.drawLine(sx + 14, sy - 5, sx + 6, sy + 5, COLOR_RED);
  }

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(pwrTxt, pwrFill);
  canvas.drawString(sndGenPlaying ? "SOUND: ON" : "SOUND: OFF", 136, 212);
}

// Handle touch tap on Sound generator screen
void handleSoundGeneratorScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop audio output and return to main menu
  if (x <= 44 && y <= 34) {
    stopSoundGenerator();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Frequency SpinBox (y = 32..72)
  if (y >= 32 && y <= 72) {
    uint16_t step = SND_FREQ_STEPS[sndGenFreqStepIdx];
    if (x >= 8 && x <= 50) {
      int32_t nextF = (int32_t)sndGenFreqHz - (int32_t)step;
      if (nextF < SND_GEN_FREQ_MIN) nextF = SND_GEN_FREQ_MIN;
      sndGenFreqHz = (uint16_t)nextF;
      renderCurrentScreen();
      return;
    }
    if (x >= 190 && x <= 232) {
      int32_t nextF = (int32_t)sndGenFreqHz + (int32_t)step;
      if (nextF > SND_GEN_FREQ_MAX) nextF = SND_GEN_FREQ_MAX;
      sndGenFreqHz = (uint16_t)nextF;
      renderCurrentScreen();
      return;
    }
    if (x >= 52 && x <= 188) {
      sndGenFreqStepIdx = (uint8_t)((sndGenFreqStepIdx + 1) % 4);
      renderCurrentScreen();
      return;
    }
  }

  // Volume SpinBox (y = 74..112, step 5%)
  if (y >= 74 && y <= 112) {
    if (x >= 8 && x <= 50) {
      int16_t nextV = (int16_t)sndGenVolumePct - 5;
      if (nextV < 0) nextV = 0;
      sndGenVolumePct = (uint8_t)nextV;
      renderCurrentScreen();
      return;
    }
    if (x >= 190 && x <= 232) {
      int16_t nextV = (int16_t)sndGenVolumePct + 5;
      if (nextV > 100) nextV = 100;
      sndGenVolumePct = (uint8_t)nextV;
      renderCurrentScreen();
      return;
    }
  }

  // 6 waveform selection buttons (2 rows * 3 cols, y = 116..184)
  if (y >= 116 && y <= 184 && x >= 8 && x <= 232) {
    uint8_t row = (y >= 150) ? 1 : 0;
    uint8_t col = 0;
    if (x >= 160) col = 2;
    else if (x >= 84) col = 1;
    sndGenWave = (SoundWaveType)(row * 3 + col);
    renderCurrentScreen();
    return;
  }

  // Sound ON/OFF toggle button (y = 188..236)
  if (x >= 8 && x <= 232 && y >= 188 && y <= 236) {
    if (sndGenPlaying) {
      stopSoundGenerator();
    } else {
      startSoundGenerator();
    }
    renderCurrentScreen();
    return;
  }
}

#endif // APP_SOUND_GENERATOR_H
