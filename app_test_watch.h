#ifndef APP_TEST_WATCH_H
#define APP_TEST_WATCH_H

// ============================================================================
// TEST WATCH DIAGNOSTICS MODULE
// Interactive hardware diagnostics for ST7789V display, FT6336U touch sensor,
// DRV2605L ERM vibromotor, MAX98357A I2S speaker, SPM1423HM4H-B PDM microphone,
// BMA423 3-axis accelerometer, u-blox/M10 GPS receiver, and PCF8563 RTC.
// Extracted from VRXFILE-FW-TWatch-S3.ino.
// ============================================================================

enum TestWatchMode {
  TW_MODE_MENU    = 0,
  TW_MODE_DISPLAY = 1,
  TW_MODE_TOUCH   = 2,
  TW_MODE_VIBRO   = 3,
  TW_MODE_SPEAKER = 4,
  TW_MODE_MIC     = 5,
  TW_MODE_BMA423  = 6,
  TW_MODE_GPS     = 7,
  TW_MODE_RTC     = 8
};

enum TestWatchVibPattern {
  TW_VIB_OFF        = 0,
  TW_VIB_SHORT      = 1,
  TW_VIB_DOUBLE     = 2,
  TW_VIB_STRONG     = 3,
  TW_VIB_CONTINUOUS = 4
};

enum TestWatchSpkMode {
  TW_SPK_OFF   = 0,
  TW_SPK_440   = 1,
  TW_SPK_1000  = 2,
  TW_SPK_2000  = 3,
  TW_SPK_SWEEP = 4
};

static const uint8_t  TW_MENU_ITEM_COUNT       = 8;
static const uint8_t  TW_MENU_VISIBLE_ROWS     = 4;
static const uint8_t  TW_DISPLAY_PATTERN_COUNT = 7;
static const uint8_t  TW_TRAIL_MAX             = 40;
static const uint8_t  TW_MIC_WAVE_LEN          = 32;
static const int16_t  TW_GRID_X0               = 8;
static const int16_t  TW_GRID_Y0               = 56;
static const int16_t  TW_GRID_CELL_W           = 56;
static const int16_t  TW_GRID_CELL_H           = 44;

TestWatchMode       testWatchMode           = TW_MODE_MENU;
uint8_t             testWatchMenuScroll     = 0;
uint8_t             testWatchDisplayPattern = 0;

int16_t             testWatchTouchX         = -1;
int16_t             testWatchTouchY         = -1;
uint16_t            testWatchTouchSamples   = 0;
uint16_t            testWatchTouchCellMask  = 0;
int16_t             testWatchTrailX[TW_TRAIL_MAX];
int16_t             testWatchTrailY[TW_TRAIL_MAX];
uint8_t             testWatchTrailCount     = 0;
bool                testWatchTouchActive    = false;

bool                testWatchVibActive      = false;
TestWatchVibPattern testWatchVibPattern     = TW_VIB_OFF;
uint32_t            testWatchVibStartMs     = 0;
uint32_t            testWatchVibPulseCount  = 0;
bool                testWatchVibMotorOn     = false;

TestWatchSpkMode    testWatchSpkMode        = TW_SPK_OFF;
uint16_t            testWatchSpkFreqHz      = 0;
uint32_t            testWatchSpkLastSweepMs = 0;
uint32_t            testWatchLastAnimMs     = 0;
uint8_t             testWatchAnimPhase      = 0;

// PDM Microphone test state
#if ESP_IDF_VERSION_MAJOR >= 5
static i2s_chan_handle_t testWatchMicRxChan = NULL;
#endif
bool                testWatchMicActive      = false;
bool                testWatchMicInitOk      = false;
bool                testWatchMicPaused      = false;
uint8_t             testWatchMicLevelPct    = 0;
uint8_t             testWatchMicPeakHoldPct = 0;
float               testWatchMicDb          = -60.0f;
uint16_t            testWatchMicPeakRaw     = 0;
int8_t              testWatchMicWave[TW_MIC_WAVE_LEN];
uint32_t            testWatchMicLastPollMs  = 0;

// BMA423 diagnostic test state
uint8_t             testWatchBmaChipId      = 0;
float               testWatchBmaTempC       = 0.0f;
bool                testWatchBmaTempOk      = false;
uint32_t            testWatchBmaSamples     = 0;
uint32_t            testWatchBmaLastPollMs  = 0;

// GPS diagnostic test state
uint32_t            testWatchGpsLastChars   = 0;
uint16_t            testWatchGpsByteRate    = 0;
uint32_t            testWatchGpsLastPollMs  = 0;

// RTC diagnostic test state
bool                testWatchRtcAck         = false;
int8_t              testWatchRtcLastSec     = -1;
uint32_t            testWatchRtcTicks       = 0;
uint32_t            testWatchRtcLastPollMs  = 0;

static const char* testWatchDisplayPatternName(uint8_t pat) {
  switch (pat) {
    case 0: return "RED";
    case 1: return "GREEN";
    case 2: return "BLUE";
    case 3: return "WHITE";
    case 4: return "BLACK";
    case 5: return "COLOR BARS";
    case 6: return "CHECKER & GRID";
    default: return "RED";
  }
}

static uint8_t testWatchCountBits16(uint16_t mask) {
  uint8_t count = 0;
  for (uint8_t i = 0; i < 16; i++) {
    if ((mask & (uint16_t)(1U << i)) != 0) {
      count++;
    }
  }
  return count;
}

void testWatchStopVibro() {
  testWatchVibPattern = TW_VIB_OFF;
  testWatchVibActive  = false;
  testWatchVibMotorOn = false;
  if (!sosActive) {
    setMotorVibrate(false);
  }
}

void testWatchStopSpeaker() {
  testWatchSpkMode   = TW_SPK_OFF;
  testWatchSpkFreqHz = 0;
  stopSoundGenerator();
}

void testWatchStopMic() {
  if (testWatchMicActive) {
#if ESP_IDF_VERSION_MAJOR >= 5
    if (testWatchMicRxChan != NULL) {
      i2s_channel_disable(testWatchMicRxChan);
      i2s_del_channel(testWatchMicRxChan);
      testWatchMicRxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_0);
#endif
  }
  testWatchMicActive   = false;
  testWatchMicPaused   = false;
  testWatchMicLevelPct = 0;
  testWatchMicDb       = -60.0f;
}

bool testWatchStartMic() {
  testWatchStopSpeaker();
  stopSoundSpectrometer();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopMorseDecoder();
  testWatchStopMic();

  memset(testWatchMicWave, 0, sizeof(testWatchMicWave));
  testWatchMicLevelPct    = 0;
  testWatchMicPeakHoldPct = 0;
  testWatchMicPeakRaw     = 0;
  testWatchMicDb          = -60.0f;
  testWatchMicPaused      = false;
  testWatchMicLastPollMs  = millis();

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = 256;
  if (i2s_new_channel(&chanCfg, NULL, &testWatchMicRxChan) != ESP_OK) {
    testWatchMicInitOk = false;
    return false;
  }
  i2s_pdm_rx_config_t pdmCfg = {
    .clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(SND_SPEC_SAMPLE_RATE),
    .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
    .gpio_cfg = {
      .clk = (gpio_num_t)MIC_PDM_CLK_PIN,
      .din = (gpio_num_t)MIC_PDM_DATA_PIN,
      .invert_flags = { .clk_inv = false },
    },
  };
  if (i2s_channel_init_pdm_rx_mode(testWatchMicRxChan, &pdmCfg) != ESP_OK ||
      i2s_channel_enable(testWatchMicRxChan) != ESP_OK) {
    i2s_del_channel(testWatchMicRxChan);
    testWatchMicRxChan = NULL;
    testWatchMicInitOk = false;
    return false;
  }
#else
  i2s_config_t i2sCfg = {};
  i2sCfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  i2sCfg.sample_rate = SND_SPEC_SAMPLE_RATE;
  i2sCfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count = 4;
  i2sCfg.dma_buf_len = 256;
  i2sCfg.use_apll = false;
  if (i2s_driver_install(I2S_NUM_0, &i2sCfg, 0, NULL) != ESP_OK) {
    testWatchMicInitOk = false;
    return false;
  }
  i2s_pin_config_t pinCfg = {};
  pinCfg.bck_io_num   = I2S_PIN_NO_CHANGE;
  pinCfg.ws_io_num    = MIC_PDM_CLK_PIN;
  pinCfg.data_out_num = I2S_PIN_NO_CHANGE;
  pinCfg.data_in_num  = MIC_PDM_DATA_PIN;
  if (i2s_set_pin(I2S_NUM_0, &pinCfg) != ESP_OK) {
    i2s_driver_uninstall(I2S_NUM_0);
    testWatchMicInitOk = false;
    return false;
  }
#endif

  testWatchMicActive = true;
  testWatchMicInitOk = true;
  return true;
}

static void testWatchSampleMic() {
  if (!testWatchMicActive || testWatchMicPaused) return;

  static int16_t buf[128];
  size_t bytesRead = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (testWatchMicRxChan == NULL) return;
  if (i2s_channel_read(testWatchMicRxChan, buf, sizeof(buf), &bytesRead, 20) != ESP_OK) {
    return;
  }
#else
  if (i2s_read(I2S_NUM_0, buf, sizeof(buf), &bytesRead, 20 / portTICK_PERIOD_MS) != ESP_OK) {
    return;
  }
#endif

  size_t n = bytesRead / sizeof(int16_t);
  if (n == 0) return;

  int32_t sum = 0;
  for (size_t i = 0; i < n; i++) sum += buf[i];
  int32_t mean = sum / (int32_t)n;

  float sqSum = 0.0f;
  uint16_t peak = 0;
  for (size_t i = 0; i < n; i++) {
    int32_t v = (int32_t)buf[i] - mean;
    uint16_t av = (uint16_t)(v < 0 ? -v : v);
    if (av > peak) peak = av;
    sqSum += (float)v * (float)v;
  }

  float rms = sqrtf(sqSum / (float)n);
  float norm = rms / 32768.0f;
  float db = (norm > 0.0005f) ? (20.0f * log10f(norm)) : -60.0f;
  if (db < -60.0f) db = -60.0f;
  if (db > 0.0f)   db = 0.0f;

  int pct = (int)lroundf((db + 60.0f) * (100.0f / 60.0f));
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;

  testWatchMicDb       = db;
  testWatchMicPeakRaw  = peak;
  testWatchMicLevelPct = (uint8_t)pct;
  if (testWatchMicLevelPct > testWatchMicPeakHoldPct) {
    testWatchMicPeakHoldPct = testWatchMicLevelPct;
  }

  // Downsample AC buffer into 32-point oscilloscope trace (-18..+18 px)
  for (uint8_t k = 0; k < TW_MIC_WAVE_LEN; k++) {
    size_t idx = (size_t)((k * n) / TW_MIC_WAVE_LEN);
    int32_t v = (int32_t)buf[idx] - mean;
    int32_t scaled = v / 220;
    if (scaled > 18)  scaled = 18;
    if (scaled < -18) scaled = -18;
    testWatchMicWave[k] = (int8_t)scaled;
  }
}

static void testWatchRefreshBma423() {
  testWatchBmaChipId = 0;
  testWatchBmaTempOk = false;
  if (bma423Ready && bma423Addr != 0) {
    testWatchBmaChipId = readRegI2C(Wire, bma423Addr, 0x00);
    float tC = 0.0f;
    if (readBma423TempC(tC)) {
      testWatchBmaTempC  = tC;
      testWatchBmaTempOk = true;
    }
    testWatchBmaSamples++;
  }
  testWatchBmaLastPollMs = millis();
}

static void testWatchRefreshGps() {
  uint32_t totalChars = gps.charsProcessed();
  if (totalChars >= testWatchGpsLastChars) {
    uint32_t diff = totalChars - testWatchGpsLastChars;
    testWatchGpsByteRate = (diff > 65535UL) ? 65535U : (uint16_t)diff;
  } else {
    testWatchGpsByteRate = 0;
  }
  testWatchGpsLastChars = totalChars;
  testWatchGpsLastPollMs = millis();
}

static void testWatchRefreshRtc(bool resetTicks) {
  Wire.beginTransmission(PCF8563_ADDR);
  testWatchRtcAck = (Wire.endTransmission() == 0);
  readRTC(rtcTime);
  if (resetTicks) {
    testWatchRtcTicks   = 0;
    testWatchRtcLastSec = (int8_t)rtcTime.second;
  } else if (testWatchRtcLastSec >= 0 && (int8_t)rtcTime.second != testWatchRtcLastSec) {
    testWatchRtcTicks++;
    testWatchRtcLastSec = (int8_t)rtcTime.second;
  }
  testWatchRtcLastPollMs = millis();
}

void testWatchStopAll() {
  testWatchStopVibro();
  testWatchStopSpeaker();
  testWatchStopMic();
  testWatchTouchActive = false;
}

void testWatchResetTouch() {
  testWatchTouchX        = -1;
  testWatchTouchY        = -1;
  testWatchTouchSamples  = 0;
  testWatchTouchCellMask = 0;
  testWatchTrailCount    = 0;
  testWatchTouchActive   = false;
}

void testWatchEnter() {
  testWatchStopAll();
  testWatchMode           = TW_MODE_MENU;
  testWatchMenuScroll     = 0;
  testWatchDisplayPattern = 0;
  testWatchResetTouch();
  testWatchVibPulseCount  = 0;
  testWatchAnimPhase      = 0;
  testWatchBmaSamples     = 0;
  testWatchRtcTicks       = 0;
  testWatchRtcLastSec     = -1;
}

static void testWatchRecordTouchPoint(int16_t x, int16_t y) {
  if (x < 0) x = 0;
  if (x > 239) x = 239;
  if (y < 0) y = 0;
  if (y > 239) y = 239;

  testWatchTouchX = x;
  testWatchTouchY = y;
  if (testWatchTouchSamples < 9999) {
    testWatchTouchSamples++;
  }

  if (x >= TW_GRID_X0 && x < TW_GRID_X0 + TW_GRID_CELL_W * 4 &&
      y >= TW_GRID_Y0 && y < TW_GRID_Y0 + TW_GRID_CELL_H * 4) {
    uint8_t col = (uint8_t)((x - TW_GRID_X0) / TW_GRID_CELL_W);
    uint8_t row = (uint8_t)((y - TW_GRID_Y0) / TW_GRID_CELL_H);
    if (col < 4 && row < 4) {
      uint8_t idx = (uint8_t)(row * 4 + col);
      testWatchTouchCellMask |= (uint16_t)(1U << idx);
    }
  }

  if (testWatchTrailCount < TW_TRAIL_MAX) {
    testWatchTrailX[testWatchTrailCount] = x;
    testWatchTrailY[testWatchTrailCount] = y;
    testWatchTrailCount++;
  } else {
    for (uint8_t i = 1; i < TW_TRAIL_MAX; i++) {
      testWatchTrailX[i - 1] = testWatchTrailX[i];
      testWatchTrailY[i - 1] = testWatchTrailY[i];
    }
    testWatchTrailX[TW_TRAIL_MAX - 1] = x;
    testWatchTrailY[TW_TRAIL_MAX - 1] = y;
  }
}

void testWatchStartVibro(TestWatchVibPattern pat) {
  stopTouchVibrationNow();
  if (pat == TW_VIB_OFF) {
    testWatchStopVibro();
    return;
  }
  testWatchVibPattern = pat;
  testWatchVibStartMs = millis();
  testWatchVibActive  = true;
  testWatchVibMotorOn = true;
  testWatchVibPulseCount++;
  testWatchLastAnimMs = testWatchVibStartMs;
  setMotorVibrate(true);
}

void testWatchStartSpeaker(TestWatchSpkMode mode) {
  if (mode == TW_SPK_OFF) {
    testWatchStopSpeaker();
    return;
  }
  testWatchStopMic();
  uint16_t freq = 440;
  if (mode == TW_SPK_1000) {
    freq = 1000;
  } else if (mode == TW_SPK_2000) {
    freq = 2000;
  } else if (mode == TW_SPK_SWEEP) {
    freq = 200;
  }
  testWatchSpkMode        = mode;
  testWatchSpkFreqHz      = freq;
  testWatchSpkLastSweepMs = millis();
  testWatchLastAnimMs     = testWatchSpkLastSweepMs;
  sndGenWave              = SND_WAVE_SINE;
  sndGenVolumePct         = 65;
  sndGenFreqHz            = freq;
  startSoundGenerator();
}

void updateTestWatch() {
  uint32_t now = millis();
  bool needRedraw = false;

  if (testWatchVibPattern != TW_VIB_OFF) {
    uint32_t elapsed = now - testWatchVibStartMs;
    bool wantMotor = false;
    bool finished  = false;

    if (testWatchVibPattern == TW_VIB_SHORT) {
      if (elapsed < 120UL) {
        wantMotor = true;
      } else {
        finished = true;
      }
    } else if (testWatchVibPattern == TW_VIB_DOUBLE) {
      if (elapsed < 110UL) {
        wantMotor = true;
      } else if (elapsed < 210UL) {
        wantMotor = false;
      } else if (elapsed < 330UL) {
        wantMotor = true;
      } else {
        finished = true;
      }
    } else if (testWatchVibPattern == TW_VIB_STRONG) {
      if (elapsed < 450UL) {
        wantMotor = true;
      } else {
        finished = true;
      }
    } else if (testWatchVibPattern == TW_VIB_CONTINUOUS) {
      wantMotor = true;
    }

    if (finished) {
      testWatchStopVibro();
      needRedraw = true;
    } else {
      if (wantMotor != testWatchVibMotorOn) {
        testWatchVibMotorOn = wantMotor;
        setMotorVibrate(wantMotor);
        needRedraw = true;
      }
      if (now - testWatchLastAnimMs >= 110UL) {
        testWatchLastAnimMs = now;
        testWatchAnimPhase = (uint8_t)((testWatchAnimPhase + 1) & 0x07);
        needRedraw = true;
      }
    }
  }

  if (testWatchSpkMode == TW_SPK_SWEEP) {
    if (now - testWatchSpkLastSweepMs >= 45UL) {
      testWatchSpkLastSweepMs = now;
      uint16_t nextFreq = (uint16_t)(testWatchSpkFreqHz + 80U);
      if (nextFreq > 4000U) {
        nextFreq = 200U;
      }
      testWatchSpkFreqHz = nextFreq;
      sndGenFreqHz       = nextFreq;
    }
    if (now - testWatchLastAnimMs >= 110UL) {
      testWatchLastAnimMs = now;
      testWatchAnimPhase = (uint8_t)((testWatchAnimPhase + 1) & 0x07);
      needRedraw = true;
    }
  } else if (testWatchSpkMode != TW_SPK_OFF) {
    if (now - testWatchLastAnimMs >= 120UL) {
      testWatchLastAnimMs = now;
      testWatchAnimPhase = (uint8_t)((testWatchAnimPhase + 1) & 0x07);
      needRedraw = true;
    }
  }

  if (testWatchMode == TW_MODE_MIC && testWatchMicActive && !testWatchMicPaused) {
    if (now - testWatchMicLastPollMs >= 65UL) {
      testWatchMicLastPollMs = now;
      testWatchSampleMic();
      needRedraw = true;
    }
  } else if (testWatchMode == TW_MODE_BMA423) {
    if (now - testWatchBmaLastPollMs >= 160UL) {
      testWatchRefreshBma423();
      needRedraw = true;
    }
  } else if (testWatchMode == TW_MODE_GPS) {
    if (now - testWatchGpsLastPollMs >= 300UL) {
      testWatchRefreshGps();
      needRedraw = true;
    }
  } else if (testWatchMode == TW_MODE_RTC) {
    if (now - testWatchRtcLastPollMs >= 250UL) {
      testWatchRefreshRtc(false);
      needRedraw = true;
    }
  }

  if (needRedraw && currentScreen == SCREEN_TEST_WATCH) {
    renderCurrentScreen();
  }
}

static void drawTestWatchMenuIcon(uint8_t itemIdx, int16_t ix, int16_t iy, uint16_t accent) {
  if (itemIdx == 0) {
    // RGB display swatch
    canvas.fillRect(ix - 8, iy - 6, 5, 12, TFT_RED);
    canvas.fillRect(ix - 3, iy - 6, 6, 12, TFT_GREEN);
    canvas.fillRect(ix + 3, iy - 6, 5, 12, TFT_BLUE);
    canvas.drawRect(ix - 9, iy - 7, 18, 14, TFT_WHITE);
  } else if (itemIdx == 1) {
    // Touch crosshair
    canvas.drawCircle(ix, iy, 7, accent);
    canvas.drawFastHLine(ix - 9, iy, 19, accent);
    canvas.drawFastVLine(ix, iy - 9, 19, accent);
    canvas.fillCircle(ix, iy, 2, TFT_WHITE);
  } else if (itemIdx == 2) {
    // Vibromotor waves
    canvas.fillRoundRect(ix - 3, iy - 6, 6, 12, 2, accent);
    canvas.drawLine(ix - 7, iy - 4, ix - 7, iy + 4, accent);
    canvas.drawLine(ix + 7, iy - 4, ix + 7, iy + 4, accent);
  } else if (itemIdx == 3) {
    // Speaker cone + waves
    canvas.fillRect(ix - 8, iy - 3, 4, 6, accent);
    canvas.fillTriangle(ix - 4, iy - 3, ix + 2, iy - 8, ix + 2, iy + 8, accent);
    canvas.drawLine(ix + 5, iy - 4, ix + 5, iy + 4, TFT_WHITE);
    canvas.drawLine(ix + 8, iy - 6, ix + 8, iy + 6, TFT_WHITE);
  } else if (itemIdx == 4) {
    // Microphone capsule + stand
    canvas.fillRoundRect(ix - 3, iy - 8, 6, 10, 3, accent);
    canvas.drawCircle(ix, iy - 1, 6, TFT_WHITE);
    canvas.fillRect(ix - 6, iy - 8, 13, 6, COLOR_HEX_FILL);
    canvas.fillRoundRect(ix - 3, iy - 8, 6, 10, 3, accent);
    canvas.drawFastVLine(ix, iy + 5, 4, TFT_WHITE);
    canvas.drawFastHLine(ix - 4, iy + 9, 9, TFT_WHITE);
  } else if (itemIdx == 5) {
    // BMA423 3-axis arrows
    canvas.drawFastHLine(ix - 8, iy + 2, 16, accent);
    canvas.drawFastVLine(ix, iy - 8, 16, COLOR_GREEN);
    canvas.drawLine(ix - 6, iy + 7, ix + 6, iy - 5, COLOR_WARN);
    canvas.fillCircle(ix, iy + 2, 2, TFT_WHITE);
  } else if (itemIdx == 6) {
    // GPS satellite dish / pin
    canvas.drawCircle(ix, iy, 7, accent);
    canvas.fillCircle(ix, iy, 2, COLOR_GREEN);
    canvas.drawLine(ix - 8, iy - 8, ix - 3, iy - 3, TFT_WHITE);
    canvas.drawLine(ix + 3, iy + 3, ix + 8, iy + 8, TFT_WHITE);
  } else {
    // RTC clock dial
    canvas.drawCircle(ix, iy, 8, accent);
    canvas.drawLine(ix, iy, ix, iy - 5, TFT_WHITE);
    canvas.drawLine(ix, iy, ix + 4, iy + 2, COLOR_WARN);
    canvas.fillCircle(ix, iy, 1, TFT_WHITE);
  }
}

static void drawTestWatchMenuScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("Test watch", 120, 34);

  static const char* const labels[TW_MENU_ITEM_COUNT] = {
    "Test display",
    "Test touch sensor",
    "Test vibromotor",
    "Test speaker",
    "Test microphone",
    "Test BMA423",
    "Test GPS",
    "Test RTC"
  };
  static const uint16_t accents[TW_MENU_ITEM_COUNT] = {
    COLOR_ACCENT,
    COLOR_GREEN,
    COLOR_WARN,
    0xF99F,
    0x07FF,
    0xFFE0,
    0x27E9,
    0xFD20
  };

  uint8_t maxScroll = (uint8_t)(TW_MENU_ITEM_COUNT - TW_MENU_VISIBLE_ROWS);
  if (testWatchMenuScroll > maxScroll) testWatchMenuScroll = maxScroll;

  for (uint8_t row = 0; row < TW_MENU_VISIBLE_ROWS; row++) {
    uint8_t idx = (uint8_t)(testWatchMenuScroll + row);
    if (idx >= TW_MENU_ITEM_COUNT) break;
    int16_t by = (int16_t)(50 + row * 46);
    canvas.fillRoundRect(8, by, 186, 38, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(8, by, 186, 38, 8, accents[idx]);

    drawTestWatchMenuIcon(idx, 24, (int16_t)(by + 19), accents[idx]);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(ML_DATUM);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(labels[idx], 40, by + 19);

    canvas.setTextDatum(MR_DATUM);
    canvas.setTextColor(accents[idx], COLOR_HEX_FILL);
    canvas.drawString(">", 188, by + 19);
  }

  // Right vertical scroll rail (UP / counter / DOWN)
  bool canUp   = (testWatchMenuScroll > 0);
  bool canDown = (testWatchMenuScroll < maxScroll);

  canvas.fillRoundRect(200, 50, 34, 48, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 50, 34, 48, 7, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 64, 208, 82, 226, 82, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

  char pgBuf[12];
  snprintf(pgBuf, sizeof(pgBuf), "%u-%u/%u",
           (unsigned)(testWatchMenuScroll + 1),
           (unsigned)(testWatchMenuScroll + TW_MENU_VISIBLE_ROWS),
           (unsigned)TW_MENU_ITEM_COUNT);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(pgBuf, 217, 138);

  canvas.fillRoundRect(200, 178, 34, 48, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 178, 34, 48, 7, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillTriangle(217, 212, 208, 194, 226, 194, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);
}

static void drawTestWatchDisplayScreen() {
  uint8_t pat = testWatchDisplayPattern;
  if (pat == 0) {
    canvas.fillScreen(TFT_RED);
  } else if (pat == 1) {
    canvas.fillScreen(TFT_GREEN);
  } else if (pat == 2) {
    canvas.fillScreen(TFT_BLUE);
  } else if (pat == 3) {
    canvas.fillScreen(TFT_WHITE);
  } else if (pat == 4) {
    canvas.fillScreen(TFT_BLACK);
  } else if (pat == 5) {
    const uint16_t bars[8] = {
      TFT_WHITE, TFT_YELLOW, TFT_CYAN, TFT_GREEN,
      TFT_MAGENTA, TFT_RED, TFT_BLUE, TFT_BLACK
    };
    for (uint8_t i = 0; i < 8; i++) {
      canvas.fillRect(i * 30, 0, 30, 170, bars[i]);
    }
    for (int16_t x = 0; x < 240; x++) {
      uint8_t v = (uint8_t)((x * 255) / 239);
      uint16_t g = canvas.color565(v, v, v);
      canvas.drawFastVLine(x, 170, 70, g);
    }
  } else {
    canvas.fillScreen(TFT_BLACK);
    for (int16_t y = 0; y < 240; y += 20) {
      for (int16_t x = 0; x < 240; x += 20) {
        if (((x / 20) + (y / 20)) % 2 == 0) {
          canvas.fillRect(x, y, 20, 20, 0x3186);
        }
      }
    }
    canvas.drawRect(0, 0, 240, 240, COLOR_ACCENT);
    canvas.drawRect(10, 10, 220, 220, COLOR_GREEN);
    canvas.drawFastHLine(0, 120, 240, TFT_RED);
    canvas.drawFastVLine(120, 0, 240, TFT_RED);
    canvas.drawCircle(120, 120, 90, TFT_YELLOW);
  }

  // High-contrast top-left back badge so X is always readable on any fill
  canvas.fillRoundRect(2, 2, 32, 26, 5, TFT_BLACK);
  canvas.drawRoundRect(2, 2, 32, 26, 5, TFT_WHITE);
  drawTopLeftCloseIcon();

  // Centered compact readout card
  canvas.fillRoundRect(42, 94, 156, 52, 8, 0x0841);
  canvas.drawRoundRect(42, 94, 156, 52, 8, TFT_WHITE);

  char buf[32];
  snprintf(buf, sizeof(buf), "%u/%u  %s",
           (unsigned)(pat + 1), (unsigned)TW_DISPLAY_PATTERN_COUNT,
           testWatchDisplayPatternName(pat));
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_WHITE, 0x0841);
  canvas.drawString(buf, 120, 111);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, 0x0841);
  canvas.drawString("TAP SCREEN: NEXT", 120, 132);
}

static void drawTestWatchTouchScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right CLR button
  canvas.fillRoundRect(194, 4, 42, 20, 4, COLOR_HEX_FILL);
  canvas.drawRoundRect(194, 4, 42, 20, 4, COLOR_WARN);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString("CLR", 215, 14);

  // Telemetry readout bar
  canvas.fillRoundRect(8, 28, 224, 22, 4, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 28, 224, 22, 4, COLOR_HEX_BORDER);
  char info[48];
  uint8_t hitCells = testWatchCountBits16(testWatchTouchCellMask);
  if (testWatchTouchX >= 0 && testWatchTouchY >= 0) {
    snprintf(info, sizeof(info), "X:%3d Y:%3d  P:%u  C:%u/16",
             (int)testWatchTouchX, (int)testWatchTouchY,
             (unsigned)testWatchTouchSamples, (unsigned)hitCells);
  } else {
    snprintf(info, sizeof(info), "TOUCH GRID   P:0  C:0/16");
  }
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(info, 120, 39);

  // 4x4 interactive touch test grid
  for (uint8_t r = 0; r < 4; r++) {
    for (uint8_t c = 0; c < 4; c++) {
      uint8_t idx = (uint8_t)(r * 4 + c);
      int16_t cx = TW_GRID_X0 + c * TW_GRID_CELL_W;
      int16_t cy = TW_GRID_Y0 + r * TW_GRID_CELL_H;
      bool hit = ((testWatchTouchCellMask & (uint16_t)(1U << idx)) != 0);
      uint16_t fillCol   = hit ? 0x03E0 : 0x10A2;
      uint16_t borderCol = hit ? COLOR_GREEN : COLOR_HEX_BORDER;
      canvas.fillRect(cx + 1, cy + 1, TW_GRID_CELL_W - 2, TW_GRID_CELL_H - 2, fillCol);
      canvas.drawRect(cx + 1, cy + 1, TW_GRID_CELL_W - 2, TW_GRID_CELL_H - 2, borderCol);

      char num[4];
      snprintf(num, sizeof(num), "%u", (unsigned)(idx + 1));
      canvas.setFont(&fonts::Font0);
      canvas.setTextDatum(MC_DATUM);
      canvas.setTextColor(hit ? TFT_WHITE : COLOR_SUBTEXT, fillCol);
      canvas.drawString(num, cx + TW_GRID_CELL_W / 2, cy + TW_GRID_CELL_H / 2);
    }
  }

  // Touch drag trail
  for (uint8_t i = 1; i < testWatchTrailCount; i++) {
    canvas.drawLine(testWatchTrailX[i - 1], testWatchTrailY[i - 1],
                    testWatchTrailX[i], testWatchTrailY[i], TFT_YELLOW);
  }
  for (uint8_t i = 0; i < testWatchTrailCount; i++) {
    canvas.fillCircle(testWatchTrailX[i], testWatchTrailY[i], 2, COLOR_ACCENT);
  }

  // Live crosshair at latest touch coordinate
  if (testWatchTouchX >= 0 && testWatchTouchY >= 0) {
    canvas.drawFastHLine(TW_GRID_X0, testWatchTouchY, TW_GRID_CELL_W * 4, COLOR_ACCENT);
    canvas.drawFastVLine(testWatchTouchX, TW_GRID_Y0, TW_GRID_CELL_H * 4, COLOR_ACCENT);
    canvas.drawCircle(testWatchTouchX, testWatchTouchY, 7, TFT_WHITE);
    canvas.fillCircle(testWatchTouchX, testWatchTouchY, 3, TFT_RED);
  }
}

static void drawTestWatchVibroScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_WARN, COLOR_BG);
  canvas.drawString("Test vibromotor", 120, 34);

  // Status card
  uint16_t cardBorder = testWatchVibMotorOn ? COLOR_GREEN : COLOR_HEX_BORDER;
  canvas.fillRoundRect(12, 50, 216, 62, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(12, 50, 216, 62, 8, cardBorder);

  // Motor graphic with animated pulse waves
  int16_t mx = 46;
  int16_t my = 81;
  uint16_t mCol = testWatchVibMotorOn ? COLOR_WARN : COLOR_SUBTEXT;
  canvas.fillRoundRect(mx - 8, my - 13, 16, 26, 4, mCol);
  if (testWatchVibMotorOn) {
    int16_t off = (testWatchAnimPhase % 2 == 0) ? 0 : 2;
    canvas.drawLine(mx - 14 - off, my - 10, mx - 14 - off, my + 10, COLOR_GREEN);
    canvas.drawLine(mx - 19 - off, my - 6,  mx - 19 - off, my + 6,  COLOR_ACCENT);
    canvas.drawLine(mx + 14 + off, my - 10, mx + 14 + off, my + 10, COLOR_GREEN);
    canvas.drawLine(mx + 19 + off, my - 6,  mx + 19 + off, my + 6,  COLOR_ACCENT);
  }

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(ML_DATUM);
  canvas.setTextColor(testWatchVibMotorOn ? COLOR_GREEN : COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(testWatchVibMotorOn ? "MOTOR: ACTIVE" : "MOTOR: IDLE", 76, 68);

  const char* patName = "NONE";
  if (testWatchVibPattern == TW_VIB_SHORT) patName = "SHORT 120ms";
  else if (testWatchVibPattern == TW_VIB_DOUBLE) patName = "DOUBLE PULSE";
  else if (testWatchVibPattern == TW_VIB_STRONG) patName = "STRONG 450ms";
  else if (testWatchVibPattern == TW_VIB_CONTINUOUS) patName = "CONTINUOUS";

  char sub[40];
  snprintf(sub, sizeof(sub), "DRV2605L | %s", patName);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(sub, 76, 86);

  snprintf(sub, sizeof(sub), "PULSES TRIGGERED: %lu", (unsigned long)testWatchVibPulseCount);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(sub, 76, 100);

  // Row 1: SHORT, DOUBLE, STRONG
  const char* row1Lbl[3] = { "SHORT", "DOUBLE", "STRONG" };
  const TestWatchVibPattern row1Pat[3] = { TW_VIB_SHORT, TW_VIB_DOUBLE, TW_VIB_STRONG };
  for (uint8_t i = 0; i < 3; i++) {
    int16_t bx = 12 + i * 74;
    bool act = (testWatchVibPattern == row1Pat[i]);
    uint16_t bg = act ? 0x4200 : COLOR_HEX_FILL;
    uint16_t bd = act ? COLOR_WARN : COLOR_HEX_BORDER;
    canvas.fillRoundRect(bx, 122, 68, 44, 6, bg);
    canvas.drawRoundRect(bx, 122, 68, 44, 6, bd);
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(act ? TFT_WHITE : COLOR_TEXT, bg);
    canvas.drawString(row1Lbl[i], bx + 34, 144);
  }

  // Row 2: CONT ON/OFF + STOP
  bool contOn = (testWatchVibPattern == TW_VIB_CONTINUOUS);
  uint16_t contBg = contOn ? 0x03E0 : COLOR_HEX_FILL;
  uint16_t contBd = contOn ? COLOR_GREEN : COLOR_ACCENT;
  canvas.fillRoundRect(12, 176, 136, 46, 6, contBg);
  canvas.drawRoundRect(12, 176, 136, 46, 6, contBd);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_WHITE, contBg);
  canvas.drawString(contOn ? "CONT: ON" : "CONT: OFF", 80, 199);

  canvas.fillRoundRect(156, 176, 72, 46, 6, 0x5000);
  canvas.drawRoundRect(156, 176, 72, 46, 6, COLOR_RED);
  canvas.setTextColor(TFT_WHITE, 0x5000);
  canvas.drawString("STOP", 192, 199);
}

static void drawTestWatchSpeakerScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(0xF99F, COLOR_BG);
  canvas.drawString("Test speaker", 120, 34);

  bool playing = (testWatchSpkMode != TW_SPK_OFF);
  uint16_t cardBorder = playing ? COLOR_GREEN : COLOR_HEX_BORDER;
  canvas.fillRoundRect(12, 50, 216, 62, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(12, 50, 216, 62, 8, cardBorder);

  // Mini animated bar visualizer
  for (uint8_t b = 0; b < 7; b++) {
    int16_t bx = 22 + b * 7;
    int16_t bh = 4;
    if (playing) {
      uint8_t wave = (uint8_t)((b + testWatchAnimPhase) % 6);
      bh = (wave == 0 || wave == 5) ? 10 : ((wave == 1 || wave == 4) ? 20 : 30);
    }
    uint16_t barCol = playing ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRect(bx, 98 - bh, 4, bh, barCol);
  }

  char freqBuf[28];
  if (playing) {
    snprintf(freqBuf, sizeof(freqBuf), "%u Hz", (unsigned)testWatchSpkFreqHz);
  } else {
    snprintf(freqBuf, sizeof(freqBuf), "SILENT");
  }
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(ML_DATUM);
  canvas.setTextColor(playing ? COLOR_GREEN : COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(freqBuf, 84, 68);

  const char* modeStr = "IDLE";
  if (testWatchSpkMode == TW_SPK_440) modeStr = "SINE 440 Hz (A4)";
  else if (testWatchSpkMode == TW_SPK_1000) modeStr = "SINE 1000 Hz REF";
  else if (testWatchSpkMode == TW_SPK_2000) modeStr = "SINE 2000 Hz HI";
  else if (testWatchSpkMode == TW_SPK_SWEEP) modeStr = "SWEEP 200-4000 Hz";

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("MAX98357A I2S | 65% VOL", 84, 86);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(modeStr, 84, 100);

  // Row 1: 440 Hz, 1 kHz, 2 kHz
  const char* toneLbl[3] = { "440 Hz", "1 kHz", "2 kHz" };
  const TestWatchSpkMode toneMode[3] = { TW_SPK_440, TW_SPK_1000, TW_SPK_2000 };
  for (uint8_t i = 0; i < 3; i++) {
    int16_t bx = 12 + i * 74;
    bool act = (testWatchSpkMode == toneMode[i]);
    uint16_t bg = act ? 0x03E0 : COLOR_HEX_FILL;
    uint16_t bd = act ? COLOR_GREEN : COLOR_HEX_BORDER;
    canvas.fillRoundRect(bx, 122, 68, 44, 6, bg);
    canvas.drawRoundRect(bx, 122, 68, 44, 6, bd);
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(act ? TFT_WHITE : COLOR_TEXT, bg);
    canvas.drawString(toneLbl[i], bx + 34, 144);
  }

  // Row 2: SWEEP + STOP
  bool swpOn = (testWatchSpkMode == TW_SPK_SWEEP);
  uint16_t swpBg = swpOn ? 0x035F : COLOR_HEX_FILL;
  uint16_t swpBd = swpOn ? COLOR_ACCENT : 0xF99F;
  canvas.fillRoundRect(12, 176, 136, 46, 6, swpBg);
  canvas.drawRoundRect(12, 176, 136, 46, 6, swpBd);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_WHITE, swpBg);
  canvas.drawString(swpOn ? "SWEEP: ON" : "SWEEP", 80, 199);

  canvas.fillRoundRect(156, 176, 72, 46, 6, 0x5000);
  canvas.drawRoundRect(156, 176, 72, 46, 6, COLOR_RED);
  canvas.setTextColor(TFT_WHITE, 0x5000);
  canvas.drawString("STOP", 192, 199);
}

static void drawTestWatchMicScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(0x07FF, COLOR_BG);
  canvas.drawString("Test microphone", 120, 34);

  // Status + dBFS card
  uint16_t stCol = testWatchMicInitOk ? COLOR_GREEN : COLOR_RED;
  canvas.fillRoundRect(10, 48, 220, 56, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 48, 220, 56, 8, stCol);

  char line1[36];
  snprintf(line1, sizeof(line1), "SPM1423 PDM: %s",
           testWatchMicInitOk ? (testWatchMicPaused ? "PAUSED" : "LIVE") : "INIT ERR");
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(stCol, COLOR_HEX_FILL);
  canvas.drawString(line1, 18, 55);

  char line2[40];
  snprintf(line2, sizeof(line2), "LVL:%3u%%  PEAK:%3u%%  %.1f dB",
           (unsigned)testWatchMicLevelPct,
           (unsigned)testWatchMicPeakHoldPct,
           testWatchMicDb);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(line2, 18, 69);

  // Segmented VU meter bar (0..100%)
  int16_t barX = 18;
  int16_t barY = 83;
  int16_t barW = 204;
  int16_t barH = 14;
  canvas.fillRoundRect(barX, barY, barW, barH, 3, COLOR_TOPBAR);
  canvas.drawRoundRect(barX, barY, barW, barH, 3, COLOR_HEX_BORDER);

  int16_t fillW = (int16_t)(((int32_t)testWatchMicLevelPct * (barW - 4)) / 100);
  if (fillW > 0) {
    uint16_t vuCol = COLOR_GREEN;
    if (testWatchMicLevelPct >= 80) vuCol = COLOR_RED;
    else if (testWatchMicLevelPct >= 55) vuCol = COLOR_WARN;
    canvas.fillRect(barX + 2, barY + 2, fillW, barH - 4, vuCol);
  }
  int16_t pkX = (int16_t)(barX + 2 + (((int32_t)testWatchMicPeakHoldPct * (barW - 5)) / 100));
  canvas.drawFastVLine(pkX, barY + 1, barH - 2, TFT_WHITE);

  // Waveform oscilloscope panel
  canvas.fillRoundRect(10, 110, 220, 62, 8, COLOR_TOPBAR);
  canvas.drawRoundRect(10, 110, 220, 62, 8, COLOR_HEX_BORDER);
  int16_t midY = 141;
  canvas.drawFastHLine(16, midY, 208, COLOR_HEX_FILL);

  for (uint8_t i = 1; i < TW_MIC_WAVE_LEN; i++) {
    int16_t x0 = (int16_t)(16 + ((int32_t)(i - 1) * 208) / (TW_MIC_WAVE_LEN - 1));
    int16_t x1 = (int16_t)(16 + ((int32_t)i * 208) / (TW_MIC_WAVE_LEN - 1));
    int16_t y0 = (int16_t)(midY - testWatchMicWave[i - 1]);
    int16_t y1 = (int16_t)(midY - testWatchMicWave[i]);
    canvas.drawLine(x0, y0, x1, y1, 0x07FF);
  }

  // Bottom controls: PAUSE/RUN + RESET PEAK
  uint16_t pBg = testWatchMicPaused ? 0x4200 : COLOR_HEX_ACTIVE;
  uint16_t pBd = testWatchMicPaused ? COLOR_WARN : COLOR_GREEN;
  canvas.fillRoundRect(10, 182, 106, 42, 7, pBg);
  canvas.drawRoundRect(10, 182, 106, 42, 7, pBd);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_WHITE, pBg);
  canvas.drawString(testWatchMicPaused ? "RESUME" : "PAUSE", 63, 203);

  canvas.fillRoundRect(124, 182, 106, 42, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(124, 182, 106, 42, 7, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("RST PEAK", 177, 203);
}

static void drawTestWatchBmaBar(const char* axis, float val, int16_t y, uint16_t col) {
  char lbl[24];
  snprintf(lbl, sizeof(lbl), "%s: %+5.2f", axis, val);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(ML_DATUM);
  canvas.setTextColor(col, COLOR_HEX_FILL);
  canvas.drawString(lbl, 16, y + 6);

  int16_t bx = 86;
  int16_t bw = 136;
  int16_t mid = bx + bw / 2;
  canvas.fillRect(bx, y + 1, bw, 10, COLOR_TOPBAR);
  canvas.drawRect(bx, y + 1, bw, 10, COLOR_HEX_BORDER);
  canvas.drawFastVLine(mid, y + 1, 10, COLOR_SUBTEXT);

  float norm = val / 19.6f; // +/-2g full bar scale
  if (norm > 1.0f) norm = 1.0f;
  if (norm < -1.0f) norm = -1.0f;
  int16_t len = (int16_t)lroundf(norm * (float)(bw / 2 - 2));
  if (len > 0) {
    canvas.fillRect(mid + 1, y + 2, len, 8, col);
  } else if (len < 0) {
    canvas.fillRect(mid + len, y + 2, -len, 8, col);
  }
}

static void drawTestWatchBma423Screen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(0xFFE0, COLOR_BG);
  canvas.drawString("Test BMA423", 120, 34);

  // Header I2C status card
  uint16_t stCol = bma423Ready ? COLOR_GREEN : COLOR_RED;
  canvas.fillRoundRect(10, 48, 220, 36, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 48, 220, 36, 7, stCol);

  char hdr1[44];
  if (bma423Ready) {
    snprintf(hdr1, sizeof(hdr1), "BMA423 OK  ADDR:0x%02X  ID:0x%02X",
             (unsigned)bma423Addr, (unsigned)testWatchBmaChipId);
  } else {
    snprintf(hdr1, sizeof(hdr1), "BMA423 NOT DETECTED ON I2C0");
  }
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(stCol, COLOR_HEX_FILL);
  canvas.drawString(hdr1, 18, 54);

  float ax = currentAccelX;
  float ay = currentAccelY;
  float az = currentAccelZ;
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  char hdr2[44];
  if (testWatchBmaTempOk) {
    snprintf(hdr2, sizeof(hdr2), "|a|:%.2f m/s2  T:%.0fC  STEPS:%lu",
             mag, testWatchBmaTempC, (unsigned long)stepCount);
  } else {
    snprintf(hdr2, sizeof(hdr2), "|a|:%.2f m/s2  T:--  STEPS:%lu",
             mag, (unsigned long)stepCount);
  }
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(hdr2, 18, 69);

  // 3-Axis bars card
  canvas.fillRoundRect(10, 90, 220, 82, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 90, 220, 82, 8, COLOR_HEX_BORDER);
  drawTestWatchBmaBar("X", ax, 98, COLOR_RED);
  drawTestWatchBmaBar("Y", ay, 120, COLOR_GREEN);
  drawTestWatchBmaBar("Z", az, 142, COLOR_ACCENT);

  float rollDeg  = atan2f(ay, az) * 57.2957795f;
  float pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;
  char tiltBuf[44];
  snprintf(tiltBuf, sizeof(tiltBuf), "ROLL:%+5.1f deg   PITCH:%+5.1f deg", rollDeg, pitchDeg);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(tiltBuf, 120, 162);

  // Bottom bar: sample counter + REPROBE button
  char smpBuf[28];
  snprintf(smpBuf, sizeof(smpBuf), "POLLS: %lu", (unsigned long)testWatchBmaSamples);
  canvas.fillRoundRect(10, 182, 114, 42, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(10, 182, 114, 42, 7, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(smpBuf, 67, 203);

  canvas.fillRoundRect(130, 182, 100, 42, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(130, 182, 100, 42, 7, 0xFFE0);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(0xFFE0, COLOR_HEX_FILL);
  canvas.drawString("REFRESH", 180, 203);
}

static void drawTestWatchGpsScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(0x27E9, COLOR_BG);
  canvas.drawString("Test GPS", 120, 34);

  bool hasFix = gps.location.isValid();
  uint16_t stCol = !settingPowerGps ? COLOR_RED : (hasFix ? COLOR_GREEN : COLOR_WARN);

  // Power & UART card
  canvas.fillRoundRect(10, 48, 220, 44, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 48, 220, 44, 7, stCol);

  char l1[44];
  snprintf(l1, sizeof(l1), "BLDO1:%s  UART:%s (%lu)",
           settingPowerGps ? "ON" : "OFF",
           gpsUartActive ? "ON" : "OFF",
           (unsigned long)currentGpsBaud);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(stCol, COLOR_HEX_FILL);
  canvas.drawString(l1, 18, 55);

  char l2[44];
  snprintf(l2, sizeof(l2), "RX:%lu B (+%u)  CHK:%lu",
           (unsigned long)gps.charsProcessed(),
           (unsigned)testWatchGpsByteRate,
           (unsigned long)gps.passedChecksum());
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(l2, 18, 72);

  // Fix & Coordinates card
  canvas.fillRoundRect(10, 98, 220, 76, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 98, 220, 76, 8, COLOR_HEX_BORDER);

  char fBuf[44];
  snprintf(fBuf, sizeof(fBuf), "STATUS: %s   SATS:%u/%u",
           !settingPowerGps ? "POWER OFF" : (hasFix ? "FIX OK" : "SEARCHING"),
           (unsigned)gpsFixPrnCount, (unsigned)gpsSatCount);
  canvas.setTextColor(hasFix ? COLOR_GREEN : COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(fBuf, 18, 106);

  char latBuf[40];
  char lonBuf[40];
  char altBuf[40];
  if (hasFix) {
    snprintf(latBuf, sizeof(latBuf), "LAT: %.6f deg", gps.location.lat());
    snprintf(lonBuf, sizeof(lonBuf), "LON: %.6f deg", gps.location.lng());
    snprintf(altBuf, sizeof(altBuf), "ALT: %.1f m   HDOP: %.1f",
             gps.altitude.isValid() ? gps.altitude.meters() : 0.0,
             gps.hdop.isValid() ? gps.hdop.hdop() : 0.0);
  } else {
    snprintf(latBuf, sizeof(latBuf), "LAT: --.------ deg");
    snprintf(lonBuf, sizeof(lonBuf), "LON: --.------ deg");
    snprintf(altBuf, sizeof(altBuf), "ALT: ---.- m   HDOP: --.-");
  }
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(latBuf, 18, 123);
  canvas.drawString(lonBuf, 18, 139);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(altBuf, 18, 155);

  // Bottom bar: status hint + REFRESH button
  canvas.fillRoundRect(10, 182, 114, 42, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(10, 182, 114, 42, 7, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(settingPowerGps ? "NMEA/UBX LIVE" : "ENABLE IN SET", 67, 203);

  canvas.fillRoundRect(130, 182, 100, 42, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(130, 182, 100, 42, 7, 0x27E9);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(0x27E9, COLOR_HEX_FILL);
  canvas.drawString("REFRESH", 180, 203);
}

static void drawTestWatchRtcScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(0xFD20, COLOR_BG);
  canvas.drawString("Test RTC", 120, 34);

  uint16_t stCol = testWatchRtcAck ? COLOR_GREEN : COLOR_RED;
  canvas.fillRoundRect(10, 48, 220, 38, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 48, 220, 38, 7, stCol);

  char l1[44];
  snprintf(l1, sizeof(l1), "PCF8563 @ 0x%02X: %s",
           (unsigned)PCF8563_ADDR, testWatchRtcAck ? "I2C ACK OK" : "NO ACK");
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(stCol, COLOR_HEX_FILL);
  canvas.drawString(l1, 18, 55);

  char l2[44];
  snprintf(l2, sizeof(l2), "OSC 32.768kHz: %s (+%lu s)",
           (testWatchRtcTicks > 0) ? "TICKING" : "WAITING...",
           (unsigned long)testWatchRtcTicks);
  canvas.setTextColor((testWatchRtcTicks > 0) ? COLOR_ACCENT : COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(l2, 18, 70);

  // Live clock readout card
  canvas.fillRoundRect(10, 92, 220, 82, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(10, 92, 220, 82, 8, COLOR_HEX_BORDER);

  char tBuf[16];
  snprintf(tBuf, sizeof(tBuf), "%02u:%02u:%02u",
           (unsigned)rtcTime.hour, (unsigned)rtcTime.minute, (unsigned)rtcTime.second);
  canvas.setFont(&fonts::Font4);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(tBuf, 120, 122);

  char dBuf[32];
  snprintf(dBuf, sizeof(dBuf), "%02u.%02u.%04u  %s  UTC%+d",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7], (int16_t)utcOffset);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
  canvas.drawString(dBuf, 120, 156);

  // Bottom bar: status + RESET TICKS button
  canvas.fillRoundRect(10, 182, 114, 42, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(10, 182, 114, 42, 7, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString((testWatchRtcAck && testWatchRtcTicks > 0) ? "RTC PASS" : "CHECK OSC", 67, 203);

  canvas.fillRoundRect(130, 182, 100, 42, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(130, 182, 100, 42, 7, 0xFD20);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(0xFD20, COLOR_HEX_FILL);
  canvas.drawString("RESET", 180, 203);
}

void drawTestWatchScreen() {
  switch (testWatchMode) {
    case TW_MODE_MENU:
      drawTestWatchMenuScreen();
      break;
    case TW_MODE_DISPLAY:
      drawTestWatchDisplayScreen();
      break;
    case TW_MODE_TOUCH:
      drawTestWatchTouchScreen();
      break;
    case TW_MODE_VIBRO:
      drawTestWatchVibroScreen();
      break;
    case TW_MODE_SPEAKER:
      drawTestWatchSpeakerScreen();
      break;
    case TW_MODE_MIC:
      drawTestWatchMicScreen();
      break;
    case TW_MODE_BMA423:
      drawTestWatchBma423Screen();
      break;
    case TW_MODE_GPS:
      drawTestWatchGpsScreen();
      break;
    case TW_MODE_RTC:
      drawTestWatchRtcScreen();
      break;
  }
}

void handleTestWatchTouchDrag(int16_t x, int16_t y) {
  if (testWatchMode != TW_MODE_TOUCH || !testWatchTouchActive) return;
  if (y < TW_GRID_Y0) return;
  testWatchRecordTouchPoint(x, y);
  renderCurrentScreen();
}

void handleTestWatchTouchRelease() {
  testWatchTouchActive = false;
}

static void testWatchOpenMenuItem(uint8_t itemIdx) {
  if (itemIdx == 0) {
    testWatchDisplayPattern = 0;
    testWatchMode = TW_MODE_DISPLAY;
  } else if (itemIdx == 1) {
    testWatchResetTouch();
    testWatchMode = TW_MODE_TOUCH;
  } else if (itemIdx == 2) {
    testWatchStopVibro();
    testWatchMode = TW_MODE_VIBRO;
  } else if (itemIdx == 3) {
    testWatchStopSpeaker();
    testWatchMode = TW_MODE_SPEAKER;
  } else if (itemIdx == 4) {
    testWatchStartMic();
    testWatchMode = TW_MODE_MIC;
  } else if (itemIdx == 5) {
    testWatchBmaSamples = 0;
    testWatchRefreshBma423();
    testWatchMode = TW_MODE_BMA423;
  } else if (itemIdx == 6) {
    testWatchGpsLastChars = gps.charsProcessed();
    testWatchGpsByteRate  = 0;
    testWatchRefreshGps();
    testWatchMode = TW_MODE_GPS;
  } else if (itemIdx == 7) {
    testWatchRefreshRtc(true);
    testWatchMode = TW_MODE_RTC;
  }
}

void handleTestWatchScreenTap(int16_t x, int16_t y) {
  // Top-left close / back icon
  if (x <= 34 && y <= 30) {
    if (testWatchMode == TW_MODE_MENU) {
      testWatchStopAll();
      currentScreen = SCREEN_MAIN_MENU;
    } else {
      testWatchStopAll();
      testWatchMode = TW_MODE_MENU;
    }
    renderCurrentScreen();
    return;
  }

  if (testWatchMode == TW_MODE_MENU) {
    uint8_t maxScroll = (uint8_t)(TW_MENU_ITEM_COUNT - TW_MENU_VISIBLE_ROWS);
    // Right scroll UP button
    if (x >= 196 && x <= 239 && y >= 46 && y <= 104) {
      if (testWatchMenuScroll > 0) {
        testWatchMenuScroll--;
        renderCurrentScreen();
      }
      return;
    }
    // Right scroll DOWN button
    if (x >= 196 && x <= 239 && y >= 170 && y <= 236) {
      if (testWatchMenuScroll < maxScroll) {
        testWatchMenuScroll++;
        renderCurrentScreen();
      }
      return;
    }
    // Select one of 4 visible menu rows (y = 50 + row * 46)
    if (x >= 8 && x <= 194 && y >= 50 && y < 234) {
      uint8_t row = (uint8_t)((y - 50) / 46);
      uint8_t idx = (uint8_t)(testWatchMenuScroll + row);
      if (idx < TW_MENU_ITEM_COUNT) {
        testWatchOpenMenuItem(idx);
        renderCurrentScreen();
      }
      return;
    }
    return;
  }

  if (testWatchMode == TW_MODE_DISPLAY) {
    testWatchDisplayPattern = (uint8_t)((testWatchDisplayPattern + 1) % TW_DISPLAY_PATTERN_COUNT);
    renderCurrentScreen();
    return;
  }

  if (testWatchMode == TW_MODE_TOUCH) {
    if (x >= 192 && y <= 28) {
      testWatchResetTouch();
      renderCurrentScreen();
      return;
    }
    testWatchTouchActive = true;
    testWatchRecordTouchPoint(x, y);
    renderCurrentScreen();
    return;
  }

  if (testWatchMode == TW_MODE_VIBRO) {
    if (y >= 122 && y <= 166) {
      if (x >= 12 && x <= 80) {
        testWatchStartVibro(TW_VIB_SHORT);
        renderCurrentScreen();
        return;
      }
      if (x >= 86 && x <= 154) {
        testWatchStartVibro(TW_VIB_DOUBLE);
        renderCurrentScreen();
        return;
      }
      if (x >= 160 && x <= 228) {
        testWatchStartVibro(TW_VIB_STRONG);
        renderCurrentScreen();
        return;
      }
    }
    if (y >= 176 && y <= 222) {
      if (x >= 12 && x <= 148) {
        if (testWatchVibPattern == TW_VIB_CONTINUOUS) {
          testWatchStopVibro();
        } else {
          testWatchStartVibro(TW_VIB_CONTINUOUS);
        }
        renderCurrentScreen();
        return;
      }
      if (x >= 156 && x <= 228) {
        testWatchStopVibro();
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  if (testWatchMode == TW_MODE_SPEAKER) {
    if (y >= 122 && y <= 166) {
      if (x >= 12 && x <= 80) {
        testWatchStartSpeaker(TW_SPK_440);
        renderCurrentScreen();
        return;
      }
      if (x >= 86 && x <= 154) {
        testWatchStartSpeaker(TW_SPK_1000);
        renderCurrentScreen();
        return;
      }
      if (x >= 160 && x <= 228) {
        testWatchStartSpeaker(TW_SPK_2000);
        renderCurrentScreen();
        return;
      }
    }
    if (y >= 176 && y <= 222) {
      if (x >= 12 && x <= 148) {
        if (testWatchSpkMode == TW_SPK_SWEEP) {
          testWatchStopSpeaker();
        } else {
          testWatchStartSpeaker(TW_SPK_SWEEP);
        }
        renderCurrentScreen();
        return;
      }
      if (x >= 156 && x <= 228) {
        testWatchStopSpeaker();
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  if (testWatchMode == TW_MODE_MIC) {
    if (y >= 180 && y <= 226) {
      if (x >= 10 && x <= 116) {
        testWatchMicPaused = !testWatchMicPaused;
        renderCurrentScreen();
        return;
      }
      if (x >= 124 && x <= 230) {
        testWatchMicPeakHoldPct = testWatchMicLevelPct;
        testWatchMicPeakRaw = 0;
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  if (testWatchMode == TW_MODE_BMA423) {
    if (x >= 128 && x <= 232 && y >= 180 && y <= 226) {
      testWatchRefreshBma423();
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (testWatchMode == TW_MODE_GPS) {
    if (x >= 128 && x <= 232 && y >= 180 && y <= 226) {
      testWatchRefreshGps();
      renderCurrentScreen();
      return;
    }
    return;
  }

  if (testWatchMode == TW_MODE_RTC) {
    if (x >= 128 && x <= 232 && y >= 180 && y <= 226) {
      testWatchRefreshRtc(true);
      renderCurrentScreen();
      return;
    }
    return;
  }
}

#endif // APP_TEST_WATCH_H
