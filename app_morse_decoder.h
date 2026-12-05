#ifndef APP_MORSE_DECODER_H
#define APP_MORSE_DECODER_H

// ============================================================================
// MORZE DECODER MODULE (SPM1423HM4H-B PDM mic + adaptive CW tone decoder)
// Decodes Morse code from microphone with EN / RU language switcher button
// ============================================================================

#define MORSE_DEC_SAMPLE_RATE      16000
#define MORSE_DEC_FRAME_N          160   // 10 ms per CW envelope/pitch frame
#define MORSE_DEC_TEXT_MAX         60
#define MORSE_DEC_CODE_MAX         9
#define MORSE_DEC_DRAW_INTERVAL_MS 70UL
#define MORSE_DEC_PITCH_BINS       7

enum MorseDecLang : uint8_t {
  MORSE_DEC_LANG_EN = 0,
  MORSE_DEC_LANG_RU = 1
};

const float MORSE_DEC_PITCH_HZ[MORSE_DEC_PITCH_BINS] = {
  500.0f, 600.0f, 700.0f, 800.0f, 900.0f, 1000.0f, 1100.0f
};

bool morseDecActive                      = false;
bool morseDecPaused                      = false;
uint8_t morseDecLang                     = MORSE_DEC_LANG_EN;
bool morseDecToneOn                      = false;
float morseDecSignalLvl                  = 0.0f;
float morseDecNoiseFloor                 = 0.00018f;
float morseDecPeakEnergy                 = 0.0025f;
uint16_t morseDecToneFreqHz              = 800;
uint16_t morseDecDotMs                   = 85;
uint8_t morseDecWpm                      = 14;
uint32_t morseDecStateStartMs            = 0;
bool morseDecWordSpaceDone               = true;
char morseDecCurrCode[MORSE_DEC_CODE_MAX + 1] = "";
uint8_t morseDecText[MORSE_DEC_TEXT_MAX + 1]  = {0}; // ASCII or CP1251 bytes (0xC0..0xDF, 0xA8)
uint8_t morseDecTextLen                  = 0;
uint16_t morseDecTotalCount              = 0;
uint32_t lastMorseDecDrawMs              = 0;
int16_t morseDecRawSamples[MORSE_DEC_FRAME_N];

#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t morseDecRxChan         = NULL;
#endif

// Evaluate Goertzel band energy at targetHz on 10 ms PDM frame
float morseGoertzelPower(const int16_t* samples, uint16_t n, float mean, float targetHz) {
  float omega = 6.2831853f * targetHz / (float)MORSE_DEC_SAMPLE_RATE;
  float coeff = 2.0f * cosf(omega);
  float s0 = 0.0f;
  float s1 = 0.0f;
  float s2 = 0.0f;

  for (uint16_t i = 0; i < n; i++) {
    float x = ((float)samples[i] - mean) * (1.0f / 32768.0f);
    s0 = x + coeff * s1 - s2;
    s2 = s1;
    s1 = s0;
  }
  float pwr = s1 * s1 + s2 * s2 - coeff * s1 * s2;
  if (pwr < 0.0f) pwr = 0.0f;
  return pwr / ((float)n * (float)n);
}

// Lookup Morse dot/dash string against MORSE_TABLE[] using active EN or RU alphabet
uint8_t decodeMorsePatternToCp1251(const char* pattern, uint8_t lang) {
  if (pattern == NULL || pattern[0] == '\0') return 0;
  uint8_t targetIsRu = (lang == MORSE_DEC_LANG_RU) ? 1 : 0;

  // Pass 1: Active alphabet (EN A-Z or RU CP1251)
  for (uint8_t i = 0; i < MORSE_TOTAL_COUNT; i++) {
    if (MORSE_TABLE[i].isRu == targetIsRu && strcmp(MORSE_TABLE[i].code, pattern) == 0) {
      return MORSE_TABLE[i].cp1251;
    }
  }
  // Pass 2: Digits (0-9) and standard punctuation
  for (uint8_t i = 0; i < MORSE_TOTAL_COUNT; i++) {
    if ((MORSE_TABLE[i].isRu == 2 || MORSE_TABLE[i].isRu == 3) &&
        strcmp(MORSE_TABLE[i].code, pattern) == 0) {
      return MORSE_TABLE[i].cp1251;
    }
  }
  return (uint8_t)'?';
}

void appendMorseDecodedByte(uint8_t b) {
  if (b == 0) return;
  if (morseDecTextLen >= MORSE_DEC_TEXT_MAX) {
    memmove(morseDecText, morseDecText + 1, MORSE_DEC_TEXT_MAX - 1);
    morseDecText[MORSE_DEC_TEXT_MAX - 1] = b;
    morseDecText[MORSE_DEC_TEXT_MAX]     = 0;
    morseDecTextLen = MORSE_DEC_TEXT_MAX;
  } else {
    morseDecText[morseDecTextLen++] = b;
    morseDecText[morseDecTextLen]   = 0;
  }
  if (b != (uint8_t)' ') {
    morseDecTotalCount++;
  }
}

void clearMorseDecoderBuffer() {
  morseDecCurrCode[0]   = '\0';
  morseDecText[0]       = 0;
  morseDecTextLen       = 0;
  morseDecTotalCount    = 0;
  morseDecWordSpaceDone = true;
}

void toggleMorseDecoderLang() {
  morseDecLang = (morseDecLang == MORSE_DEC_LANG_EN) ? MORSE_DEC_LANG_RU : MORSE_DEC_LANG_EN;
  morseDecCurrCode[0] = '\0';
}

// Start PDM microphone on I2S_NUM_0 (GPIO44 CLK, GPIO47 DATA) for Morse decoding
void startMorseDecoder() {
  stopSoundGenerator();
  stopSoundSpectrometer();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopCwToneAudio();

  if (morseDecActive) return;

  morseDecPaused        = false;
  morseDecToneOn        = false;
  morseDecSignalLvl     = 0.0f;
  morseDecNoiseFloor    = 0.00018f;
  morseDecPeakEnergy    = 0.0025f;
  morseDecToneFreqHz    = 800;
  morseDecDotMs         = 85;
  morseDecWpm           = 14;
  morseDecStateStartMs  = millis();
  morseDecWordSpaceDone = true;
  morseDecCurrCode[0]   = '\0';

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = MORSE_DEC_FRAME_N;
  if (i2s_new_channel(&chanCfg, NULL, &morseDecRxChan) != ESP_OK) {
    morseDecRxChan = NULL;
    return;
  }

  i2s_pdm_rx_config_t pdmCfg;
  memset(&pdmCfg, 0, sizeof(pdmCfg));
  pdmCfg.clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(MORSE_DEC_SAMPLE_RATE);
  pdmCfg.slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  pdmCfg.gpio_cfg.clk = (gpio_num_t)MIC_PDM_CLK_PIN;
  pdmCfg.gpio_cfg.din = (gpio_num_t)MIC_PDM_DATA_PIN;
  pdmCfg.gpio_cfg.invert_flags.clk_inv = false;

  if (i2s_channel_init_pdm_rx_mode(morseDecRxChan, &pdmCfg) != ESP_OK ||
      i2s_channel_enable(morseDecRxChan) != ESP_OK) {
    i2s_del_channel(morseDecRxChan);
    morseDecRxChan = NULL;
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  i2sCfg.sample_rate          = MORSE_DEC_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 4;
  i2sCfg.dma_buf_len          = MORSE_DEC_FRAME_N;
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

  morseDecActive     = true;
  lastMorseDecDrawMs = 0;
}

void stopMorseDecoder() {
  if (!morseDecActive) return;
  morseDecActive = false;

#if ESP_IDF_VERSION_MAJOR >= 5
  if (morseDecRxChan != NULL) {
    i2s_channel_disable(morseDecRxChan);
    i2s_del_channel(morseDecRxChan);
    morseDecRxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_0);
#endif
}

// Read 10 ms PDM mic frame, track narrowband CW tone energy, and decode dots/dashes
void updateMorseDecoder() {
  if (!morseDecActive) return;
  if (morseDecPaused) return;

  size_t bytesRead = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (morseDecRxChan == NULL) return;
  if (i2s_channel_read(morseDecRxChan, morseDecRawSamples, sizeof(morseDecRawSamples), &bytesRead, 25) != ESP_OK) {
    return;
  }
#else
  if (i2s_read(I2S_NUM_0, morseDecRawSamples, sizeof(morseDecRawSamples), &bytesRead, pdMS_TO_TICKS(25)) != ESP_OK) {
    return;
  }
#endif
  uint16_t count = (uint16_t)(bytesRead / sizeof(int16_t));
  if (count < 64) return;
  if (count > MORSE_DEC_FRAME_N) count = MORSE_DEC_FRAME_N;

  float mean = 0.0f;
  for (uint16_t i = 0; i < count; i++) {
    mean += (float)morseDecRawSamples[i];
  }
  mean /= (float)count;

  // Find dominant narrowband CW pitch in 500..1100 Hz band
  float bestEnergy  = 0.0f;
  float totalEnergy = 0.0f;
  uint8_t bestBin   = 3; // 800 Hz default
  for (uint8_t b = 0; b < MORSE_DEC_PITCH_BINS; b++) {
    float p = morseGoertzelPower(morseDecRawSamples, count, mean, MORSE_DEC_PITCH_HZ[b]);
    totalEnergy += p;
    if (p > bestEnergy) {
      bestEnergy = p;
      bestBin    = b;
    }
  }

  // Adaptive noise floor & peak tracker with narrowband concentration check
  float otherAvg = (totalEnergy - bestEnergy) / (float)(MORSE_DEC_PITCH_BINS - 1);
  if (otherAvg < 1e-9f) otherAvg = 1e-9f;
  bool narrowTone = (bestEnergy > otherAvg * 2.4f);

  if (!morseDecToneOn) {
    morseDecNoiseFloor = morseDecNoiseFloor * 0.96f + bestEnergy * 0.04f;
    if (morseDecNoiseFloor < 0.00008f) morseDecNoiseFloor = 0.00008f;
  }
  if (bestEnergy > morseDecPeakEnergy) {
    morseDecPeakEnergy = morseDecPeakEnergy * 0.7f + bestEnergy * 0.3f;
  } else {
    morseDecPeakEnergy = morseDecPeakEnergy * 0.992f + 0.0020f * 0.008f;
  }

  float hiThresh = morseDecNoiseFloor * 4.5f;
  if (hiThresh < 0.00045f) hiThresh = 0.00045f;
  float loThresh = hiThresh * 0.55f;

  float normLvl = sqrtf(bestEnergy / (morseDecPeakEnergy > 0.001f ? morseDecPeakEnergy : 0.001f));
  if (normLvl > 1.0f) normLvl = 1.0f;
  morseDecSignalLvl = morseDecSignalLvl * 0.5f + normLvl * 0.5f;

  uint32_t now = millis();
  uint32_t elapsed = (uint32_t)(now - morseDecStateStartMs);
  bool uiChanged = false;

  bool nextTone = morseDecToneOn;
  if (!morseDecToneOn && narrowTone && bestEnergy >= hiThresh) {
    nextTone = true;
    morseDecToneFreqHz = (uint16_t)MORSE_DEC_PITCH_HZ[bestBin];
  } else if (morseDecToneOn && (!narrowTone || bestEnergy < loThresh)) {
    nextTone = false;
  }

  if (nextTone != morseDecToneOn) {
    if (morseDecToneOn && !nextTone) {
      // Tone ended: ignore ultra-short glitches (< 22 ms), classify dot vs dash
      if (elapsed >= 22UL) {
        bool isDash = (elapsed >= (uint32_t)morseDecDotMs * 2UL);
        size_t clen = strlen(morseDecCurrCode);
        if (clen < MORSE_DEC_CODE_MAX) {
          morseDecCurrCode[clen]     = isDash ? '-' : '.';
          morseDecCurrCode[clen + 1] = '\0';
        }
        // Adapt dot timing smoothly (45..220 ms -> 5..26 WPM)
        float estDot = isDash ? ((float)elapsed / 3.0f) : (float)elapsed;
        float updated = (float)morseDecDotMs * 0.80f + estDot * 0.20f;
        if (updated < 45.0f)  updated = 45.0f;
        if (updated > 220.0f) updated = 220.0f;
        morseDecDotMs = (uint16_t)(updated + 0.5f);
        morseDecWpm   = (uint8_t)(1200U / morseDecDotMs);
        morseDecWordSpaceDone = false;
        uiChanged = true;
      }
    }
    morseDecToneOn       = nextTone;
    morseDecStateStartMs = now;
  } else if (!morseDecToneOn) {
    // Character gap (>= 2.2 dot units): decode accumulated dots/dashes
    if (morseDecCurrCode[0] != '\0' && elapsed >= ((uint32_t)morseDecDotMs * 22UL) / 10UL) {
      uint8_t decoded = decodeMorsePatternToCp1251(morseDecCurrCode, morseDecLang);
      appendMorseDecodedByte(decoded);
      morseDecCurrCode[0] = '\0';
      uiChanged = true;
    }
    // Word gap (>= 5.5 dot units): insert space once
    if (!morseDecWordSpaceDone && morseDecCurrCode[0] == '\0' &&
        elapsed >= ((uint32_t)morseDecDotMs * 55UL) / 10UL) {
      if (morseDecTextLen > 0 && morseDecText[morseDecTextLen - 1] != (uint8_t)' ') {
        appendMorseDecodedByte((uint8_t)' ');
        uiChanged = true;
      }
      morseDecWordSpaceDone = true;
    }
  }

  if (blState != BL_STATE_OFF && (uiChanged || (now - lastMorseDecDrawMs >= MORSE_DEC_DRAW_INTERVAL_MS))) {
    lastMorseDecDrawMs = now;
    renderCurrentScreen();
  }
}

void drawMorseDecoderScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right EN / RU Morse alphabet switcher button
  bool isRu = (morseDecLang == MORSE_DEC_LANG_RU);
  uint16_t langCol = isRu ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, langCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(langCol, COLOR_HEX_FILL);
  canvas.drawString(isRu ? "RU" : "EN", 217, 15);

  // Upper CW signal & live dot/dash buffer card
  canvas.fillRoundRect(6, 32, 228, 58, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 32, 228, 58, 7, morseDecToneOn ? COLOR_GREEN : COLOR_HEX_BORDER);

  // CW Key LED + signal bar + pitch/WPM readout
  canvas.fillCircle(19, 44, 5, morseDecToneOn ? COLOR_GREEN : COLOR_TOPBAR);
  canvas.drawCircle(19, 44, 5, morseDecToneOn ? COLOR_GREEN : COLOR_SUBTEXT);

  canvas.fillRect(30, 39, 96, 10, COLOR_TOPBAR);
  int16_t sigW = (int16_t)(morseDecSignalLvl * 94.0f);
  if (sigW > 94) sigW = 94;
  if (sigW > 0) {
    canvas.fillRect(31, 40, sigW, 8, morseDecToneOn ? COLOR_GREEN : COLOR_ACCENT);
  }

  char metaBuf[24];
  snprintf(metaBuf, sizeof(metaBuf), "%uHz %uWPM", (unsigned)morseDecToneFreqHz, (unsigned)morseDecWpm);
  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(metaBuf, 228, 44);

  // Live current dot/dash sequence strip + preview decoded character
  canvas.fillRoundRect(12, 57, 174, 26, 5, COLOR_TOPBAR);
  if (morseDecCurrCode[0] == '\0') {
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString(morseDecPaused ? "PAUSED" : "Listening CW...", 18, 70);
  } else {
    int16_t mx = 18;
    int16_t my = 70;
    for (uint8_t c = 0; morseDecCurrCode[c] != '\0' && mx < 176; c++) {
      if (morseDecCurrCode[c] == '-') {
        canvas.fillRoundRect(mx, my - 3, 14, 6, 2, COLOR_WARN);
        mx += 18;
      } else {
        canvas.fillCircle(mx + 3, my, 3, COLOR_ACCENT);
        mx += 10;
      }
    }
  }

  // Preview character badge on the right of the sequence strip
  canvas.fillRoundRect(192, 57, 36, 26, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(192, 57, 36, 26, 5, langCol);
  if (morseDecCurrCode[0] != '\0') {
    uint8_t prevCh = decodeMorsePatternToCp1251(morseDecCurrCode, morseDecLang);
    if (prevCh >= 0x80) {
      drawCp1251Glyph5x7(prevCh, 205, 63, COLOR_WARN, 2);
    } else if (prevCh >= 0x20) {
      char pBuf[2] = {(char)prevCh, '\0'};
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
      canvas.drawString(pBuf, 210, 70);
    }
  } else {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(langCol, COLOR_TOPBAR);
    canvas.drawString(isRu ? "RU" : "EN", 210, 70);
  }

  // Recognized Morse text output box
  canvas.fillRoundRect(6, 94, 228, 104, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 94, 228, 104, 7, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(langCol, COLOR_TOPBAR);
  canvas.drawString(isRu ? "MORSE DECODER [RU]" : "MORSE DECODER [EN]", 12, 100);

  if (morseDecTextLen == 0) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("Waiting for Morse...", 120, 152);
  } else {
    // Render up to 3 lines x 16 chars (handles both ASCII and CP1251 Cyrillic glyphs)
    const uint8_t perLine = 16;
    const uint8_t maxVis  = 48;
    uint8_t startIdx = (morseDecTextLen > maxVis) ? (uint8_t)(morseDecTextLen - maxVis) : 0;
    for (uint8_t row = 0; row < 3; row++) {
      uint8_t off = (uint8_t)(startIdx + row * perLine);
      if (off >= morseDecTextLen) break;
      int16_t cy = (int16_t)(118 + row * 25);
      for (uint8_t col = 0; col < perLine && (uint8_t)(off + col) < morseDecTextLen; col++) {
        uint8_t b = morseDecText[off + col];
        int16_t cx = (int16_t)(14 + col * 13);
        if (b >= 0x80) {
          drawCp1251Glyph5x7(b, cx, cy, COLOR_TEXT, 2);
        } else if (b >= 0x20) {
          char chBuf[2] = {(char)b, '\0'};
          canvas.setTextDatum(top_left);
          canvas.setFont(&fonts::Font2);
          canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
          canvas.drawString(chBuf, cx, (int16_t)(cy - 1));
        }
      }
    }
  }

  // Bottom 3 controls: HOLD/RUN, EN/RU language toggle, CLEAR
  uint16_t holdBg = morseDecPaused ? COLOR_WARN : COLOR_HEX_FILL;
  uint16_t holdFg = morseDecPaused ? COLOR_BG   : COLOR_TEXT;
  canvas.fillRoundRect(6, 204, 72, 30, 6, holdBg);
  canvas.drawRoundRect(6, 204, 72, 30, 6, morseDecPaused ? COLOR_WARN : COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(holdFg, holdBg);
  canvas.drawString(morseDecPaused ? "RUN" : "HOLD", 42, 219);

  canvas.fillRoundRect(84, 204, 72, 30, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(84, 204, 72, 30, 6, langCol);
  canvas.setTextColor(langCol, COLOR_HEX_FILL);
  canvas.drawString(isRu ? "LANG: RU" : "LANG: EN", 120, 219);

  canvas.fillRoundRect(162, 204, 72, 30, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(162, 204, 72, 30, 6, COLOR_RED);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("CLEAR", 198, 219);
}

void handleMorseDecoderScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop PDM mic and exit to main menu
  if (x <= 44 && y <= 34) {
    stopMorseDecoder();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right EN/RU button or bottom-center LANG button
  if ((x >= 194 && y <= 34) || (x >= 84 && x <= 156 && y >= 200 && y <= 238)) {
    toggleMorseDecoderLang();
    renderCurrentScreen();
    return;
  }
  // Bottom-left HOLD/RUN button
  if (x >= 6 && x <= 78 && y >= 200 && y <= 238) {
    morseDecPaused = !morseDecPaused;
    renderCurrentScreen();
    return;
  }
  // Bottom-right CLEAR button
  if (x >= 162 && x <= 234 && y >= 200 && y <= 238) {
    clearMorseDecoderBuffer();
    renderCurrentScreen();
    return;
  }
}

#endif // APP_MORSE_DECODER_H
