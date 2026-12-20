#ifndef APP_DTMF_TABLE_H
#define APP_DTMF_TABLE_H

// ============================================================================
// DTMF TABLE MODULE (ITU-T Q.23 dual-tone table + MAX98357A I2S playback)
// Extracted from VRXFILE-FW-TWatch-S3.ino (analogous to Morse code screen)
// ============================================================================

#define DTMF_TABLE_COUNT         16
#define DTMF_TABLE_VISIBLE_ROWS  7
#define DTMF_TABLE_AD_OFFSET     12
#define DTMF_TABLE_TONE_MS       320UL

struct DtmfTableEntry {
  char symbol;
  uint16_t lowHz;
  uint16_t highHz;
  uint8_t row;
  uint8_t col;
  uint8_t category; // 0 = 0-9, 1 = SYM (*,#), 2 = A-D
};

const DtmfTableEntry DTMF_TABLE[DTMF_TABLE_COUNT] = {
  {'1', 697, 1209, 0, 0, 0},
  {'2', 697, 1336, 0, 1, 0},
  {'3', 697, 1477, 0, 2, 0},
  {'4', 770, 1209, 1, 0, 0},
  {'5', 770, 1336, 1, 1, 0},
  {'6', 770, 1477, 1, 2, 0},
  {'7', 852, 1209, 2, 0, 0},
  {'8', 852, 1336, 2, 1, 0},
  {'9', 852, 1477, 2, 2, 0},
  {'*', 941, 1209, 3, 0, 1},
  {'0', 941, 1336, 3, 1, 0},
  {'#', 941, 1477, 3, 2, 1},
  {'A', 697, 1633, 0, 3, 2},
  {'B', 770, 1633, 1, 3, 2},
  {'C', 852, 1633, 2, 3, 2},
  {'D', 941, 1633, 3, 3, 2}
};

uint8_t dtmfTableScrollOffset        = 0;
int8_t dtmfTablePlayingIdx           = -1;
uint32_t dtmfTableToneEndMs          = 0;
volatile bool dtmfTableStopReq       = false;
volatile float dtmfTableLowHz        = 697.0f;
volatile float dtmfTableHighHz       = 1209.0f;
TaskHandle_t dtmfTableTaskHandle     = NULL;
#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t dtmfTableTxChan    = NULL;
#endif

// FreeRTOS task synthesizing ITU-T Q.23 dual-tone sine wave via MAX98357A I2S
void dtmfTableAudioTask(void* arg) {
  (void)arg;
  int16_t stereoBuf[SND_GEN_CHUNK_SAMPLES * 2];
  float phase1 = 0.0f;
  float phase2 = 0.0f;
  float env    = 0.0f;

  while (!dtmfTableStopReq) {
    float step1 = 6.2831853f * dtmfTableLowHz / (float)SND_GEN_SAMPLE_RATE;
    float step2 = 6.2831853f * dtmfTableHighHz / (float)SND_GEN_SAMPLE_RATE;

    for (uint16_t i = 0; i < SND_GEN_CHUNK_SAMPLES; i++) {
      if (env < 1.0f) {
        env += 0.015f;
        if (env > 1.0f) env = 1.0f;
      }
      float s = 0.38f * (sinf(phase1) + sinf(phase2)) * env;
      phase1 += step1;
      phase2 += step2;
      if (phase1 >= 6.2831853f) phase1 -= 6.2831853f;
      if (phase2 >= 6.2831853f) phase2 -= 6.2831853f;

      int32_t s32 = (int32_t)(s * 28000.0f);
      if (s32 > 32767)  s32 = 32767;
      if (s32 < -32767) s32 = -32767;
      int16_t s16 = (int16_t)s32;
      stereoBuf[i * 2]     = s16;
      stereoBuf[i * 2 + 1] = s16;
    }

    size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (dtmfTableTxChan != NULL) {
      i2s_channel_write(dtmfTableTxChan, stereoBuf, sizeof(stereoBuf), &written, 60);
    }
#else
    i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(60));
#endif
  }

  // Smooth fade-out tail to eliminate speaker click
  memset(stereoBuf, 0, sizeof(stereoBuf));
  size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (dtmfTableTxChan != NULL) {
    i2s_channel_write(dtmfTableTxChan, stereoBuf, sizeof(stereoBuf), &written, 40);
  }
#else
  i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(40));
#endif

  dtmfTableTaskHandle = NULL;
  vTaskDelete(NULL);
}

void stopDtmfTablePlayback() {
  dtmfTablePlayingIdx = -1;
  dtmfTableToneEndMs  = 0;
  if (!dtmfTablePlaying && dtmfTableTaskHandle == NULL) {
    updateSpeakerAmpPower();
    return;
  }

  dtmfTableStopReq = true;
  dtmfTablePlaying = false;

  uint32_t waitStart = millis();
  while (dtmfTableTaskHandle != NULL && (millis() - waitStart) < 300UL) {
    delay(2);
  }

#if ESP_IDF_VERSION_MAJOR >= 5
  if (dtmfTableTxChan != NULL) {
    i2s_channel_disable(dtmfTableTxChan);
    i2s_del_channel(dtmfTableTxChan);
    dtmfTableTxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_1);
#endif
  updateSpeakerAmpPower();
}

void startDtmfTablePlayback(uint8_t idx) {
  if (idx >= DTMF_TABLE_COUNT) return;

  // Release any competing audio or PDM mic engines before driving I2S_NUM_1
  stopSoundGenerator();
  stopSoundSpectrometer();
  stopDtmfDecoder();
  stopMorseDecoder();
  stopAlertRingtone();
  stopNoteChartTone();
  if (sosActive) stopSosSignal();
  stopMorsePlayback();
  stopCwToneAudio();
  stopGameSfx();

  dtmfTablePlayingIdx = (int8_t)idx;
  dtmfTableLowHz      = (float)DTMF_TABLE[idx].lowHz;
  dtmfTableHighHz     = (float)DTMF_TABLE[idx].highHz;
  dtmfTableToneEndMs  = millis() + DTMF_TABLE_TONE_MS;

  if (dtmfTablePlaying && dtmfTableTaskHandle != NULL) {
    setSpeakerAmpPower(true);
    return;
  }

  setSpeakerAmpPower(true);
  delay(5);

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = SND_GEN_CHUNK_SAMPLES;
  if (i2s_new_channel(&chanCfg, &dtmfTableTxChan, NULL) != ESP_OK) {
    dtmfTableTxChan     = NULL;
    dtmfTablePlayingIdx = -1;
    dtmfTableToneEndMs  = 0;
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

  if (i2s_channel_init_std_mode(dtmfTableTxChan, &stdCfg) != ESP_OK ||
      i2s_channel_enable(dtmfTableTxChan) != ESP_OK) {
    i2s_del_channel(dtmfTableTxChan);
    dtmfTableTxChan     = NULL;
    dtmfTablePlayingIdx = -1;
    dtmfTableToneEndMs  = 0;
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
    dtmfTablePlayingIdx = -1;
    dtmfTableToneEndMs  = 0;
    updateSpeakerAmpPower();
    return;
  }
  i2s_set_pin(I2S_NUM_1, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif

  dtmfTableStopReq = false;
  dtmfTablePlaying = true;
  if (xTaskCreatePinnedToCore(dtmfTableAudioTask, "dtmf_snd", 3072, NULL, 2, &dtmfTableTaskHandle, 0) != pdPASS) {
    dtmfTableTaskHandle = NULL;
    dtmfTablePlaying    = false;
    dtmfTablePlayingIdx = -1;
    dtmfTableToneEndMs  = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (dtmfTableTxChan != NULL) {
      i2s_channel_disable(dtmfTableTxChan);
      i2s_del_channel(dtmfTableTxChan);
      dtmfTableTxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_1);
#endif
    updateSpeakerAmpPower();
  }
}

void updateDtmfTablePlayback() {
  if (!dtmfTablePlaying && dtmfTablePlayingIdx < 0) return;
  if (dtmfTableToneEndMs != 0 && (int32_t)(millis() - dtmfTableToneEndMs) >= 0) {
    stopDtmfTablePlayback();
    if (currentScreen == SCREEN_DTMF_TABLE && blState != BL_STATE_OFF) {
      renderCurrentScreen();
    }
  }
}

// Draw DTMF table screen (analogous to Morse code table: 16 keys, tap row to play dual tone)
void drawDtmfTableScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right quick section jump button (0-9 <-> A-D)
  uint8_t maxOff = (uint8_t)(DTMF_TABLE_COUNT - DTMF_TABLE_VISIBLE_ROWS);
  const char* nextSecLbl = (dtmfTableScrollOffset >= maxOff) ? "0-9" : "A-D";
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(nextSecLbl, 217, 15);

  // Table header
  canvas.fillRect(6, 32, 188, 16, COLOR_TOPBAR);
  canvas.drawRect(6, 32, 188, 16, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString("KEY", 12, 40);
  canvas.drawString("CAT", 44, 40);
  canvas.drawString("DTMF Hz (TAP)", 78, 40);

  // Right vertical scroll bar (UP / DOWN triangles + page counter)
  bool canUp   = (dtmfTableScrollOffset > 0);
  bool canDown = ((uint16_t)dtmfTableScrollOffset + DTMF_TABLE_VISIBLE_ROWS < DTMF_TABLE_COUNT);

  canvas.fillRoundRect(199, 34, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 34, 36, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 52, 208, 70, 226, 70, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  canvas.fillRoundRect(199, 182, 36, 56, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(199, 182, 36, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 220, 208, 202, 226, 202, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);

  uint8_t totalPages = (uint8_t)((DTMF_TABLE_COUNT + DTMF_TABLE_VISIBLE_ROWS - 1) / DTMF_TABLE_VISIBLE_ROWS);
  uint8_t curPage    = (uint8_t)(dtmfTableScrollOffset / DTMF_TABLE_VISIBLE_ROWS + 1);
  if (dtmfTableScrollOffset >= maxOff) curPage = totalPages;
  char pageBuf[12];
  snprintf(pageBuf, sizeof(pageBuf), "%u/%u", (unsigned)curPage, (unsigned)totalPages);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(pageBuf, 217, 136);

  // 7 visible table rows (y = 50 + r * 26, height 24 px each)
  for (uint8_t r = 0; r < DTMF_TABLE_VISIBLE_ROWS; r++) {
    uint8_t idx = (uint8_t)(dtmfTableScrollOffset + r);
    if (idx >= DTMF_TABLE_COUNT) break;
    const DtmfTableEntry& entry = DTMF_TABLE[idx];
    bool isPlaying = (dtmfTablePlayingIdx == (int8_t)idx);

    int16_t ry = (int16_t)(50 + r * 26);
    uint16_t rowBg = isPlaying ? COLOR_HEX_ACTIVE : ((r % 2 == 0) ? COLOR_HEX_FILL : COLOR_TOPBAR);
    canvas.fillRect(6, ry, 188, 24, rowBg);
    if (isPlaying) {
      canvas.drawRect(6, ry, 188, 24, COLOR_ACCENT);
    } else {
      canvas.drawFastHLine(6, ry + 24, 188, COLOR_BG);
    }

    // Column 1: DTMF key symbol
    char symBuf[2] = {entry.symbol, '\0'};
    uint16_t symCol = isPlaying ? COLOR_WARN : COLOR_GREEN;
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(symCol, rowBg);
    canvas.drawString(symBuf, 14, ry + 12);

    // Column 2: Category tag (0-9 / SYM / A-D)
    const char* tagStr = "0-9";
    uint16_t tagCol    = COLOR_ACCENT;
    if (entry.category == 1) {
      tagStr = "SYM";
      tagCol = 0xF81F;
    } else if (entry.category == 2) {
      tagStr = "A-D";
      tagCol = COLOR_WARN;
    }
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(tagCol, rowBg);
    canvas.drawString(tagStr, 44, ry + 12);

    // Column 3: Dual-tone frequency pair (LOW + HIGH Hz) + active sound dot
    char freqBuf[22];
    snprintf(freqBuf, sizeof(freqBuf), "%u+%u Hz", (unsigned)entry.lowHz, (unsigned)entry.highHz);
    canvas.setTextColor(isPlaying ? 0xFFE0 : COLOR_TEXT, rowBg);
    canvas.drawString(freqBuf, 78, ry + 12);

    if (isPlaying) {
      canvas.fillCircle(184, ry + 12, 4, COLOR_WARN);
    }
  }
}

void handleDtmfTableScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop audio and exit to main menu
  if (x <= 44 && y <= 34) {
    stopDtmfTablePlayback();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  uint8_t maxOff = (uint8_t)(DTMF_TABLE_COUNT - DTMF_TABLE_VISIBLE_ROWS);
  // Top-right section jump (0-9 <-> A-D)
  if (x >= 194 && y <= 32) {
    if (dtmfTableScrollOffset >= maxOff) {
      dtmfTableScrollOffset = 0;
    } else {
      dtmfTableScrollOffset = maxOff;
    }
    renderCurrentScreen();
    return;
  }
  // Right UP scroll triangle
  if (x >= 196 && y >= 32 && y <= 94) {
    if (dtmfTableScrollOffset >= DTMF_TABLE_VISIBLE_ROWS) {
      dtmfTableScrollOffset = (uint8_t)(dtmfTableScrollOffset - DTMF_TABLE_VISIBLE_ROWS);
    } else {
      dtmfTableScrollOffset = 0;
    }
    renderCurrentScreen();
    return;
  }
  // Right DOWN scroll triangle
  if (x >= 196 && y >= 178 && y <= 239) {
    if ((uint16_t)dtmfTableScrollOffset + DTMF_TABLE_VISIBLE_ROWS <= maxOff) {
      dtmfTableScrollOffset = (uint8_t)(dtmfTableScrollOffset + DTMF_TABLE_VISIBLE_ROWS);
    } else {
      dtmfTableScrollOffset = maxOff;
    }
    renderCurrentScreen();
    return;
  }
  // Tap any visible row -> play dual-tone DTMF audio
  if (x >= 6 && x <= 194 && y >= 50 && y < 50 + DTMF_TABLE_VISIBLE_ROWS * 26) {
    uint8_t row = (uint8_t)((y - 50) / 26);
    uint8_t idx = (uint8_t)(dtmfTableScrollOffset + row);
    if (idx < DTMF_TABLE_COUNT) {
      startDtmfTablePlayback(idx);
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_DTMF_TABLE_H
