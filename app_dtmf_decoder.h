#ifndef APP_DTMF_DECODER_H
#define APP_DTMF_DECODER_H

// ============================================================================
// DTMF DECODER MODULE (SPM1423HM4H-B PDM mic + 8-tone Goertzel detector)
// Recognizes DTMF digits 0-9, *, # and extended letters A-D in real time
// ============================================================================

#define DTMF_DEC_SAMPLE_RATE      16000
#define DTMF_DEC_FRAME_N          400    // 25 ms per Goertzel analysis block
#define DTMF_DEC_TEXT_MAX         60
#define DTMF_DEC_DRAW_INTERVAL_MS 70UL

const float DTMF_DEC_LOW_HZ[4]  = { 697.0f, 770.0f, 852.0f, 941.0f };
const float DTMF_DEC_HIGH_HZ[4] = { 1209.0f, 1336.0f, 1477.0f, 1633.0f };
const char  DTMF_DEC_KEYS[4][4] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

bool dtmfDecActive                  = false;
bool dtmfDecPaused                  = false;
char dtmfDecText[DTMF_DEC_TEXT_MAX + 1] = "";
uint16_t dtmfDecTotalCount          = 0;
char dtmfDecActiveChar              = '\0';
uint16_t dtmfDecActiveLowHz         = 0;
uint16_t dtmfDecActiveHighHz        = 0;
float dtmfDecSnrDb                  = 0.0f;
float dtmfDecBarLevel[8]            = {0};
char dtmfDecCandChar                = '\0';
uint8_t dtmfDecCandHits             = 0;
uint8_t dtmfDecSilenceFrames        = 0;
bool dtmfDecLatched                 = false;
uint32_t lastDtmfDecDrawMs          = 0;
int16_t dtmfDecRawSamples[DTMF_DEC_FRAME_N];

#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t dtmfDecRxChan     = NULL;
#endif

// Evaluate normalized Goertzel power at an exact frequency (Hz) on zero-mean frame
float dtmfGoertzelPower(const int16_t* samples, uint16_t n, float mean, float targetHz) {
  float omega = 6.2831853f * targetHz / (float)DTMF_DEC_SAMPLE_RATE;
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

void clearDtmfDecoderBuffer() {
  dtmfDecText[0]       = '\0';
  dtmfDecTotalCount    = 0;
  dtmfDecActiveChar    = '\0';
  dtmfDecActiveLowHz   = 0;
  dtmfDecActiveHighHz  = 0;
  dtmfDecSnrDb         = 0.0f;
  dtmfDecCandChar      = '\0';
  dtmfDecCandHits      = 0;
  dtmfDecLatched       = false;
}

void appendDtmfDecodedChar(char c) {
  size_t len = strlen(dtmfDecText);
  if (len >= DTMF_DEC_TEXT_MAX) {
    memmove(dtmfDecText, dtmfDecText + 1, DTMF_DEC_TEXT_MAX - 1);
    dtmfDecText[DTMF_DEC_TEXT_MAX - 1] = c;
    dtmfDecText[DTMF_DEC_TEXT_MAX]     = '\0';
  } else {
    dtmfDecText[len]     = c;
    dtmfDecText[len + 1] = '\0';
  }
  dtmfDecTotalCount++;
}

// Start PDM microphone on I2S_NUM_0 (GPIO44 CLK, GPIO47 DATA) for DTMF decoding
void startDtmfDecoder() {
  stopSoundGenerator();
  stopSoundSpectrometer();
  stopDtmfTablePlayback();
  stopMorseDecoder();
  stopCwToneAudio();

  if (dtmfDecActive) return;

  memset(dtmfDecBarLevel, 0, sizeof(dtmfDecBarLevel));
  dtmfDecPaused        = false;
  dtmfDecActiveChar    = '\0';
  dtmfDecActiveLowHz   = 0;
  dtmfDecActiveHighHz  = 0;
  dtmfDecSnrDb         = 0.0f;
  dtmfDecCandChar      = '\0';
  dtmfDecCandHits      = 0;
  dtmfDecSilenceFrames = 0;
  dtmfDecLatched       = false;

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = DTMF_DEC_FRAME_N;
  if (i2s_new_channel(&chanCfg, NULL, &dtmfDecRxChan) != ESP_OK) {
    dtmfDecRxChan = NULL;
    return;
  }

  i2s_pdm_rx_config_t pdmCfg;
  memset(&pdmCfg, 0, sizeof(pdmCfg));
  pdmCfg.clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(DTMF_DEC_SAMPLE_RATE);
  pdmCfg.slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  pdmCfg.gpio_cfg.clk = (gpio_num_t)MIC_PDM_CLK_PIN;
  pdmCfg.gpio_cfg.din = (gpio_num_t)MIC_PDM_DATA_PIN;
  pdmCfg.gpio_cfg.invert_flags.clk_inv = false;

  if (i2s_channel_init_pdm_rx_mode(dtmfDecRxChan, &pdmCfg) != ESP_OK ||
      i2s_channel_enable(dtmfDecRxChan) != ESP_OK) {
    i2s_del_channel(dtmfDecRxChan);
    dtmfDecRxChan = NULL;
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  i2sCfg.sample_rate          = DTMF_DEC_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 4;
  i2sCfg.dma_buf_len          = DTMF_DEC_FRAME_N;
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

  dtmfDecActive     = true;
  lastDtmfDecDrawMs = 0;
}

void stopDtmfDecoder() {
  if (!dtmfDecActive) return;
  dtmfDecActive = false;

#if ESP_IDF_VERSION_MAJOR >= 5
  if (dtmfDecRxChan != NULL) {
    i2s_channel_disable(dtmfDecRxChan);
    i2s_del_channel(dtmfDecRxChan);
    dtmfDecRxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_0);
#endif
}

// Read one 25 ms PDM microphone frame, run 8-bin Goertzel + harmonic/twist filter
void updateDtmfDecoder() {
  if (!dtmfDecActive) return;
  if (dtmfDecPaused) return;

  size_t bytesRead = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (dtmfDecRxChan == NULL) return;
  if (i2s_channel_read(dtmfDecRxChan, dtmfDecRawSamples, sizeof(dtmfDecRawSamples), &bytesRead, 40) != ESP_OK) {
    return;
  }
#else
  if (i2s_read(I2S_NUM_0, dtmfDecRawSamples, sizeof(dtmfDecRawSamples), &bytesRead, pdMS_TO_TICKS(40)) != ESP_OK) {
    return;
  }
#endif
  uint16_t count = (uint16_t)(bytesRead / sizeof(int16_t));
  if (count < 128) return;
  if (count > DTMF_DEC_FRAME_N) count = DTMF_DEC_FRAME_N;

  // Compute DC mean and RMS energy
  float mean = 0.0f;
  for (uint16_t i = 0; i < count; i++) {
    mean += (float)dtmfDecRawSamples[i];
  }
  mean /= (float)count;

  float rmsAcc = 0.0f;
  for (uint16_t i = 0; i < count; i++) {
    float x = ((float)dtmfDecRawSamples[i] - mean) * (1.0f / 32768.0f);
    rmsAcc += x * x;
  }
  float rms = sqrtf(rmsAcc / (float)count);

  float rowPwr[4];
  float colPwr[4];
  float maxPwr = 0.0f;
  for (uint8_t i = 0; i < 4; i++) {
    rowPwr[i] = dtmfGoertzelPower(dtmfDecRawSamples, count, mean, DTMF_DEC_LOW_HZ[i]);
    colPwr[i] = dtmfGoertzelPower(dtmfDecRawSamples, count, mean, DTMF_DEC_HIGH_HZ[i]);
    if (rowPwr[i] > maxPwr) maxPwr = rowPwr[i];
    if (colPwr[i] > maxPwr) maxPwr = colPwr[i];
  }

  // Smooth 8-bar spectrum display (4 low tones + 4 high tones)
  float normDenom = (maxPwr > 0.002f) ? maxPwr : 0.002f;
  for (uint8_t i = 0; i < 4; i++) {
    float vLow  = sqrtf(rowPwr[i] / normDenom);
    float vHigh = sqrtf(colPwr[i] / normDenom);
    if (vLow > 1.0f)  vLow  = 1.0f;
    if (vHigh > 1.0f) vHigh = 1.0f;
    dtmfDecBarLevel[i]     = dtmfDecBarLevel[i] * 0.45f + vLow * 0.55f;
    dtmfDecBarLevel[i + 4] = dtmfDecBarLevel[i + 4] * 0.45f + vHigh * 0.55f;
  }

  // Identify strongest and second-strongest tones in each DTMF group
  uint8_t bestRow = 0, bestCol = 0;
  float secondRow = 1e-9f, secondCol = 1e-9f;
  for (uint8_t i = 1; i < 4; i++) {
    if (rowPwr[i] > rowPwr[bestRow]) bestRow = i;
    if (colPwr[i] > colPwr[bestCol]) bestCol = i;
  }
  for (uint8_t i = 0; i < 4; i++) {
    if (i != bestRow && rowPwr[i] > secondRow) secondRow = rowPwr[i];
    if (i != bestCol && colPwr[i] > secondCol) secondCol = colPwr[i];
  }

  bool validTone = false;
  char detected  = '\0';
  if (rms >= 0.012f && rowPwr[bestRow] >= 0.00020f && colPwr[bestCol] >= 0.00020f) {
    float rowDom = rowPwr[bestRow] / secondRow;
    float colDom = colPwr[bestCol] / secondCol;
    float twistDb = 10.0f * log10f((colPwr[bestCol] + 1e-9f) / (rowPwr[bestRow] + 1e-9f));
    if (rowDom >= 3.5f && colDom >= 3.5f && twistDb >= -10.0f && twistDb <= 10.0f) {
      // 2nd-harmonic rejection prevents speech/music false triggers
      float hLow  = dtmfGoertzelPower(dtmfDecRawSamples, count, mean, DTMF_DEC_LOW_HZ[bestRow] * 2.0f);
      float hHigh = dtmfGoertzelPower(dtmfDecRawSamples, count, mean, DTMF_DEC_HIGH_HZ[bestCol] * 2.0f);
      if (hLow <= rowPwr[bestRow] * 0.45f && hHigh <= colPwr[bestCol] * 0.45f) {
        validTone = true;
        detected  = DTMF_DEC_KEYS[bestRow][bestCol];
        float noiseFloor = (secondRow + secondCol) * 0.5f;
        if (noiseFloor < 1e-9f) noiseFloor = 1e-9f;
        dtmfDecSnrDb = 10.0f * log10f(((rowPwr[bestRow] + colPwr[bestCol]) * 0.5f) / noiseFloor);
        if (dtmfDecSnrDb > 48.0f) dtmfDecSnrDb = 48.0f;
        if (dtmfDecSnrDb < 0.0f)  dtmfDecSnrDb = 0.0f;
      }
    }
  }

  if (validTone) {
    dtmfDecSilenceFrames = 0;
    if (detected == dtmfDecCandChar) {
      if (dtmfDecCandHits < 20) dtmfDecCandHits++;
    } else {
      dtmfDecCandChar = detected;
      dtmfDecCandHits = 1;
    }

    // Debounce across 2 consecutive 25 ms blocks (50 ms minimum valid DTMF tone)
    if (dtmfDecCandHits >= 2 && !dtmfDecLatched) {
      dtmfDecLatched      = true;
      dtmfDecActiveChar   = detected;
      dtmfDecActiveLowHz  = (uint16_t)DTMF_DEC_LOW_HZ[bestRow];
      dtmfDecActiveHighHz = (uint16_t)DTMF_DEC_HIGH_HZ[bestCol];
      appendDtmfDecodedChar(detected);
      if (blState != BL_STATE_OFF) {
        lastDtmfDecDrawMs = millis();
        renderCurrentScreen();
      }
      return;
    }
  } else {
    if (dtmfDecSilenceFrames < 10) dtmfDecSilenceFrames++;
    if (dtmfDecSilenceFrames >= 2) {
      dtmfDecLatched  = false;
      dtmfDecCandChar = '\0';
      dtmfDecCandHits = 0;
      if (dtmfDecSilenceFrames >= 6) {
        dtmfDecActiveChar   = '\0';
        dtmfDecActiveLowHz  = 0;
        dtmfDecActiveHighHz = 0;
      }
    }
  }

  uint32_t now = millis();
  if (blState != BL_STATE_OFF && (now - lastDtmfDecDrawMs >= DTMF_DEC_DRAW_INTERVAL_MS)) {
    lastDtmfDecDrawMs = now;
    renderCurrentScreen();
  }
}

void drawDtmfDecoderScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right live MIC / HOLD status badge
  uint16_t stCol = dtmfDecPaused ? COLOR_WARN : COLOR_GREEN;
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, stCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(stCol, COLOR_HEX_FILL);
  canvas.drawString(dtmfDecPaused ? "HLD" : "MIC", 217, 15);

  // Upper telemetry card: active DTMF symbol + frequency pair + 8-bar Goertzel spectrum
  canvas.fillRoundRect(6, 32, 228, 58, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 32, 228, 58, 7, dtmfDecActiveChar ? COLOR_ACCENT : COLOR_HEX_BORDER);

  // Large active symbol badge on the left
  uint16_t symBoxBg = dtmfDecActiveChar ? COLOR_HEX_ACTIVE : COLOR_TOPBAR;
  canvas.fillRoundRect(11, 37, 44, 48, 6, symBoxBg);
  canvas.drawRoundRect(11, 37, 44, 48, 6, dtmfDecActiveChar ? COLOR_WARN : COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(dtmfDecActiveChar ? COLOR_WARN : COLOR_SUBTEXT, symBoxBg);
  char symBuf[2] = {dtmfDecActiveChar ? dtmfDecActiveChar : '-', '\0'};
  canvas.drawString(symBuf, 33, 62);

  // Frequency pair & SNR line
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  char infoBuf[32];
  if (dtmfDecActiveChar && dtmfDecActiveLowHz > 0) {
    snprintf(infoBuf, sizeof(infoBuf), "%u+%uHz  SNR:%.0fdB",
             (unsigned)dtmfDecActiveLowHz, (unsigned)dtmfDecActiveHighHz, dtmfDecSnrDb);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
  } else {
    snprintf(infoBuf, sizeof(infoBuf), "DTMF Mic  Cnt:%u", (unsigned)dtmfDecTotalCount);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  }
  canvas.drawString(infoBuf, 62, 42);

  // 8-bar Goertzel tone meter (4 cyan low-group + 4 amber high-group)
  int16_t barBaseY = 83;
  int16_t barMaxH  = 30;
  for (uint8_t b = 0; b < 8; b++) {
    int16_t bx = (int16_t)(62 + b * 20 + (b >= 4 ? 6 : 0));
    float lvl = dtmfDecBarLevel[b];
    if (lvl < 0.0f) lvl = 0.0f;
    if (lvl > 1.0f) lvl = 1.0f;
    int16_t bh = (int16_t)(lvl * (float)barMaxH);
    if (bh < 2) bh = 2;
    canvas.fillRect(bx, barBaseY - barMaxH, 14, barMaxH, COLOR_TOPBAR);
    uint16_t barCol = (b < 4) ? COLOR_ACCENT : COLOR_WARN;
    canvas.fillRect(bx, barBaseY - bh, 14, bh, barCol);
  }

  // Recognized DTMF string box (digits 0-9, *, #, A-D)
  canvas.fillRoundRect(6, 94, 228, 104, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 94, 228, 104, 7, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString("RECOGNIZED DTMF (0-9, *, #, A-D)", 12, 100);

  size_t txtLen = strlen(dtmfDecText);
  if (txtLen == 0) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("Waiting for DTMF...", 120, 152);
  } else {
    // Wrap up to 3 lines x 16 chars (48 chars visible; show latest tail)
    const uint8_t perLine = 16;
    const uint8_t maxVis  = 48;
    size_t startIdx = (txtLen > maxVis) ? (txtLen - maxVis) : 0;
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    for (uint8_t row = 0; row < 3; row++) {
      size_t off = startIdx + (size_t)row * perLine;
      if (off >= txtLen) break;
      char lineBuf[20];
      size_t take = txtLen - off;
      if (take > perLine) take = perLine;
      memcpy(lineBuf, dtmfDecText + off, take);
      lineBuf[take] = '\0';
      canvas.drawString(lineBuf, 14, (int16_t)(116 + row * 25));
    }
  }

  // Bottom controls: HOLD/RUN and CLEAR
  uint16_t holdBg = dtmfDecPaused ? COLOR_WARN : COLOR_HEX_FILL;
  uint16_t holdFg = dtmfDecPaused ? COLOR_BG   : COLOR_TEXT;
  canvas.fillRoundRect(6, 204, 110, 30, 6, holdBg);
  canvas.drawRoundRect(6, 204, 110, 30, 6, dtmfDecPaused ? COLOR_WARN : COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(holdFg, holdBg);
  canvas.drawString(dtmfDecPaused ? "RESUME" : "HOLD", 61, 219);

  canvas.fillRoundRect(124, 204, 110, 30, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(124, 204, 110, 30, 6, COLOR_RED);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("CLEAR", 179, 219);
}

void handleDtmfDecoderScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop PDM mic and exit to main menu
  if (x <= 44 && y <= 34) {
    stopDtmfDecoder();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right badge or bottom-left HOLD/RESUME button
  if ((x >= 194 && y <= 34) || (x >= 6 && x <= 116 && y >= 200 && y <= 238)) {
    dtmfDecPaused = !dtmfDecPaused;
    renderCurrentScreen();
    return;
  }
  // Bottom-right CLEAR button
  if (x >= 124 && x <= 234 && y >= 200 && y <= 238) {
    clearDtmfDecoderBuffer();
    renderCurrentScreen();
    return;
  }
}

#endif // APP_DTMF_DECODER_H
